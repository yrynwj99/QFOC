/*
 * ============================================================
 * File        : as5600.c
 * Description : AS5600 I2C DMA driver
 * Author      : YangQingfeng
 * Copyright   : Copyright (c) 2026 清风嵌入式
 * License     : MIT
 * Version     : 2.0.0
 *
 * MCU         : STM32F405
 * Interface   : I2C1 + DMA
 * Resolution  : 12bit
 * ============================================================
 */

#include "as5600.h"
#include "i2c.h"

#include <stdint.h>
#include <stddef.h>


/* ============================================================
 * 驱动配置
 * ============================================================ */

/* 编码器分辨率 */
#define AS5600_RESOLUTION        4096.0f

/* 数学常量 */
#define AS5600_TWO_PI            6.28318530718f

/* 阻塞通信超时时间 ms */
#define AS5600_IO_TIMEOUT_MS     100U

/* DMA传输超时时间 ms */
#define AS5600_DMA_TIMEOUT_MS    3U


/* ============================================================
 * DMA缓冲区
 * ============================================================ */

static uint8_t as5600_dma_buffer[2];


/* ============================================================
 * 驱动状态
 * ============================================================ */

typedef enum
{
    AS5600_IDLE = 0,
    AS5600_TRANSFER,
    AS5600_FAULT

} AS5600_State_t;

static volatile AS5600_State_t as5600_state = AS5600_IDLE;


/* ============================================================
 * 角度数据
 * ============================================================ */

/* 最新有效原始角度 */
static volatile uint16_t as5600_raw = 0U;

/* 是否收到过有效角度 */
static volatile uint8_t as5600_valid = 0U;

/* 是否存在尚未读取的新角度 */
static volatile uint8_t as5600_updated = 0U;

/* 最近一次有效角度时间 ms */
static volatile uint32_t as5600_valid_time = 0U;

/* 本次DMA启动时间 ms */
static volatile uint32_t as5600_start_time = 0U;


/* ============================================================
 * 初始化
 *
 * 必须在MX_I2C1_Init()之后调用。
 * 初始化时不得存在正在进行的DMA传输。
 * ============================================================ */

void AS5600_Init(void)
{
    as5600_raw = 0U;
    as5600_valid = 0U;
    as5600_updated = 0U;

    as5600_valid_time = 0U;
    as5600_start_time = 0U;

    as5600_state = AS5600_IDLE;
}


/* ============================================================
 * 基础寄存器读写
 *
 * 仅允许在普通任务中调用。
 * 调用前应暂停周期DMA采集。
 * ============================================================ */

uint8_t AS5600_WriteReg(uint8_t reg,
                        uint8_t *data,
                        uint16_t size)
{
    return (uint8_t)HAL_I2C_Mem_Write(
        &hi2c1,
        AS5600_I2C_ADDR << 1,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        size,
        AS5600_IO_TIMEOUT_MS
    );
}


uint8_t AS5600_ReadReg(uint8_t reg,
                       uint8_t *data,
                       uint16_t size)
{
    return (uint8_t)HAL_I2C_Mem_Read(
        &hi2c1,
        AS5600_I2C_ADDR << 1,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        size,
        AS5600_IO_TIMEOUT_MS
    );
}


/* ============================================================
 * 阻塞读取原始机械角度
 *
 * 返回：HAL_OK / HAL_ERROR
 *
 * 原始角度范围：0~4095
 * 不允许与周期DMA读取同时执行。
 * ============================================================ */

uint8_t AS5600_ReadAngle(uint16_t *angle)
{
    uint8_t data[2];

    if (angle == NULL)
    {
        return HAL_ERROR;
    }

    if (AS5600_ReadReg(
            AS5600_REG_RAW_ANGLE_H,
            data,
            2U) != HAL_OK)
    {
        return HAL_ERROR;
    }

    *angle = (
        ((uint16_t)data[0] << 8) |
        ((uint16_t)data[1])
    ) & 0x0FFFU;

    return HAL_OK;
}


/* ============================================================
 * 配置滤波器
 *
 * SF  = 2：4x慢速滤波
 * FTH = 0：仅使用慢速滤波
 * WD  = 0：关闭看门狗
 * HYST = 0：关闭迟滞
 * PM   = 0：正常功耗模式
 *
 * 保留PWMF及OUTS配置。
 * 必须在周期DMA采集启动前调用。
 * ============================================================ */

HAL_StatusTypeDef AS5600_ConfigFilter(void)
{
    uint8_t conf[2];
    uint8_t verify[2];

    /* 读取原有配置 */
    if (AS5600_ReadReg(
            AS5600_REG_CONF_H,
            conf,
            2U) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* 设置滤波器、迟滞及功耗模式 */
    conf[0] = (conf[0] & 0xC0U) | 0x02U;
    conf[1] = conf[1] & 0xF0U;

    /* 写入新配置 */
    if (AS5600_WriteReg(
            AS5600_REG_CONF_H,
            conf,
            2U) != HAL_OK)
    {
        return HAL_ERROR;
    }

    HAL_Delay(2U);

    /* 回读验证 */
    if (AS5600_ReadReg(
            AS5600_REG_CONF_H,
            verify,
            2U) != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (((verify[0] & 0x3FU) !=
         (conf[0] & 0x3FU)) ||

        (verify[1] != conf[1]))
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}


/* ============================================================
 * 启动一次DMA角度读取
 *
 * 读取RAW_ANGLE寄存器。
 *
 * 返回：
 * HAL_OK    ：启动成功
 * HAL_BUSY  ：正在采集或硬件忙
 * HAL_ERROR ：驱动故障
 * ============================================================ */

uint8_t AS5600_StartReadAngleDMA(void)
{
    HAL_StatusTypeDef status;

    if (as5600_state == AS5600_FAULT)
    {
        return HAL_ERROR;
    }

    if (as5600_state != AS5600_IDLE)
    {
        return HAL_BUSY;
    }

    if (HAL_I2C_GetState(&hi2c1) !=
        HAL_I2C_STATE_READY)
    {
        return HAL_BUSY;
    }

    as5600_state = AS5600_TRANSFER;

    as5600_start_time = HAL_GetTick();

    status = HAL_I2C_Mem_Read_DMA(
        &hi2c1,
        AS5600_I2C_ADDR << 1,
        AS5600_REG_RAW_ANGLE_H,
        I2C_MEMADD_SIZE_8BIT,
        as5600_dma_buffer,
        2U
    );

    if (status != HAL_OK)
    {
        /* 确保底层已经退出传输状态 */
        if (HAL_I2C_GetState(&hi2c1) ==
            HAL_I2C_STATE_READY)
        {
            as5600_state = AS5600_IDLE;
        }
        else
        {
            as5600_state = AS5600_FAULT;
        }
    }

    return (uint8_t)status;
}


/* ============================================================
 * 周期采集任务
 *
 * 用于TIM5定时器周期调用。
 *
 * DMA未完成时不重复启动。
 * DMA超时后进入故障状态。
 * ============================================================ */

void AS5600_TimerIRQ(void)
{
    switch (as5600_state)
    {
        case AS5600_IDLE:

            AS5600_StartReadAngleDMA();

            break;


        case AS5600_TRANSFER:

            if ((uint32_t)(
                    HAL_GetTick() -
                    as5600_start_time
                ) >= AS5600_DMA_TIMEOUT_MS)
            {
                as5600_valid = 0U;
                as5600_updated = 0U;

                as5600_state = AS5600_FAULT;
            }

            break;


        case AS5600_FAULT:
        default:

            /* 禁止重复启动DMA */
            break;
    }
}


/* ============================================================
 * I2C DMA接收完成回调
 * ============================================================ */

void HAL_I2C_MemRxCpltCallback(
    I2C_HandleTypeDef *hi2c)
{
    if (hi2c != &hi2c1)
    {
        return;
    }

    if (as5600_state != AS5600_TRANSFER)
    {
        return;
    }

    /* 解析12bit原始机械角度 */
    as5600_raw = (
        ((uint16_t)as5600_dma_buffer[0] << 8) |
        ((uint16_t)as5600_dma_buffer[1])
    ) & 0x0FFFU;

    /* 发布最新有效角度 */
    as5600_valid_time = HAL_GetTick();

    as5600_valid = 1U;
    as5600_updated = 1U;

    /* 最后释放驱动状态 */
    as5600_state = AS5600_IDLE;
}


/* ============================================================
 * I2C错误回调
 *
 * 不在中断中重新初始化I2C。
 * 由普通任务负责后续故障处理。
 * ============================================================ */

void HAL_I2C_ErrorCallback(
    I2C_HandleTypeDef *hi2c)
{
    if (hi2c != &hi2c1)
    {
        return;
    }

    as5600_valid = 0U;
    as5600_updated = 0U;

    as5600_state = AS5600_FAULT;
}


/* ============================================================
 * 角度获取接口
 * ============================================================ */

/**
 * @brief 获取最新原始机械角度
 *
 * @return 0~4095
 */
uint16_t AS5600_GetLatestRawAngle(void)
{
    return as5600_raw;
}


/**
 * @brief 获取最新机械角度
 *
 * @return 0~360 degree
 */
float AS5600_GetLatestDegree(void)
{
    return (float)as5600_raw *
           (360.0f / AS5600_RESOLUTION);
}


/**
 * @brief 获取最新机械角度
 *
 * @return 0~2PI rad
 */
float AS5600_GetLatestRad(void)
{
    return (float)as5600_raw *
           (AS5600_TWO_PI / AS5600_RESOLUTION);
}


/* ============================================================
 * 获取并消费最新机械角度
 *
 * 返回：
 * 1：获取到新的有效角度
 * 0：没有新的角度
 *
 * 单位：rad
 * 范围：[0, 2PI)
 * ============================================================ */

uint8_t AS5600_GetAngleIfUpdated(float *angle_rad)
{
    uint16_t raw;
    uint8_t updated;
    uint32_t primask;

    if (angle_rad == NULL)
    {
        return 0U;
    }

    /* 原子读取角度及更新标志 */
    primask = __get_PRIMASK();

    __disable_irq();

    updated = as5600_valid && as5600_updated;

    raw = as5600_raw;

    as5600_updated = 0U;

    __set_PRIMASK(primask);

    if (!updated)
    {
        return 0U;
    }

    /* 转换为机械角度rad */
    *angle_rad = (float)raw *
                 (AS5600_TWO_PI /
                  AS5600_RESOLUTION);

    return 1U;
}


/* ============================================================
 * 驱动状态获取
 * ============================================================ */

/* 是否具有有效角度 */
uint8_t AS5600_HasValidAngle(void)
{
    return as5600_valid;
}


/* 角度是否在指定有效时间内，单位ms */
uint8_t AS5600_IsFresh(uint32_t max_age_ms)
{
    uint8_t valid;
    uint32_t valid_time;
    uint32_t primask;

    primask = __get_PRIMASK();

    __disable_irq();

    valid = as5600_valid;
    valid_time = as5600_valid_time;

    __set_PRIMASK(primask);

    return valid &&
           ((uint32_t)(
                HAL_GetTick() - valid_time
            ) <= max_age_ms);
}


/* DMA是否正在传输 */
uint8_t AS5600_IsBusy(void)
{
    return (as5600_state == AS5600_TRANSFER);
}


/* 驱动是否处于故障状态 */
uint8_t AS5600_IsFault(void)
{
    return (as5600_state == AS5600_FAULT);
}

