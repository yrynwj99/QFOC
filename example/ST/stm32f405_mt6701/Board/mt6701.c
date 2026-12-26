/*
 * ============================================================
 * File        : mt6701.c
 * Description : MT6701 SSI DMA driver
 * Author      : YangQingfeng
 * Version     : 1.1.0
 *
 * MCU         : STM32F405
 * SPI         : SPI3
 * SPI Mode    : Mode 1
 * Frame       : 24bit
 * DMA         : TX + RX
 *
 * 14bit Angle + 4bit Status + 6bit CRC
 * ============================================================
 */

#include "mt6701.h"

#include <stdint.h>
#include <stddef.h>


/* ============================================================
 * 驱动配置
 * ============================================================ */

/* 编码器分辨率：14bit */
#define MT_RESOLUTION       16384.0f

/* 数学常量 */
#define MT_TWO_PI           6.28318530718f

/* SSI数据帧长度：3字节 */
#define MT_FRAME_SIZE       3U

/* DMA超时周期数：10kHz下对应3ms */
#define MT_TIMEOUT_TICKS    30U


/* ============================================================
 * DMA缓冲区
 * ============================================================ */

static uint8_t mt_tx[MT_FRAME_SIZE] = {0};
static uint8_t mt_rx[MT_FRAME_SIZE];


/* ============================================================
 * 驱动状态
 * ============================================================ */

typedef enum
{
    MT_DRV_IDLE = 0,
    MT_DRV_TRANSFER,
    MT_DRV_FAULT

} MT_DriverState_t;

static volatile MT_DriverState_t mt_state = MT_DRV_IDLE;


/* ============================================================
 * 角度数据
 * ============================================================ */

/* 最新有效原始角度 */
static volatile uint16_t mt_raw = 0U;

/* 是否收到过有效角度 */
static volatile uint8_t mt_valid = 0U;

/* 是否有尚未读取的新角度 */
static volatile uint8_t mt_updated = 0U;


/* ============================================================
 * 时间状态
 * ============================================================ */

/* DMA传输等待周期数 */
static volatile uint32_t mt_transfer_ticks = 0U;

/* 最近一次有效角度的系统时间：ms */
static volatile uint32_t mt_valid_time = 0U;


/* ============================================================
 * CRC6校验
 *
 * Polynomial：x^6 + x + 1
 * 输入：18bit，MSB First
 * ============================================================ */

static uint8_t MT_CRC6(uint32_t data)
{
    uint8_t crc = 0U;
    uint8_t feedback;
    int8_t i;

    for (i = 17; i >= 0; i--)
    {
        feedback = ((crc >> 5) ^ (data >> i)) & 1U;

        crc = (crc << 1) & 0x3FU;

        if (feedback)
        {
            crc ^= 0x03U;
        }
    }

    return crc;
}


/* ============================================================
 * 检查SPI及DMA是否就绪
 * ============================================================ */

static uint8_t MT_HardwareReady(void)
{
    return
        (HAL_SPI_GetState(&hspi3) == HAL_SPI_STATE_READY) &&
        (hspi3.hdmarx != NULL) &&
        (hspi3.hdmatx != NULL) &&
        (HAL_DMA_GetState(hspi3.hdmarx) == HAL_DMA_STATE_READY) &&
        (HAL_DMA_GetState(hspi3.hdmatx) == HAL_DMA_STATE_READY);
}


/* ============================================================
 * 解码SSI数据帧
 *
 * bit23~10：角度14bit
 * bit9 ~6 ：状态4bit
 * bit5 ~0 ：CRC6
 * ============================================================ */

static void MT_DecodeFrame(void)
{
    uint32_t frame;
    uint8_t status;

    /* 合并24bit数据 */
    frame = ((uint32_t)mt_rx[0] << 16) |
            ((uint32_t)mt_rx[1] << 8)  |
            ((uint32_t)mt_rx[2]);

    /* CRC6校验 */
    if (MT_CRC6(frame >> 6) != (frame & 0x3FU))
    {
        return;
    }

    /* 磁场状态检测，忽略Push Button位 */
    status = (frame >> 6) & 0x0FU;

    if (status & 0x0BU)
    {
        return;
    }

    /* 发布最新有效角度 */
    mt_raw = (uint16_t)((frame >> 10) & 0x3FFFU);

    mt_valid_time = HAL_GetTick();

    mt_valid = 1U;
    mt_updated = 1U;
}


/* ============================================================
 * 初始化
 *
 * 必须在SPI及DMA初始化完成后调用
 * 不允许在DMA传输过程中调用
 * ============================================================ */

void MT6701_Init(void)
{
    MT6701_CS_HIGH();

    mt_raw = 0U;
    mt_valid = 0U;
    mt_updated = 0U;

    mt_valid_time = 0U;
    mt_transfer_ticks = 0U;

    mt_state = MT_DRV_IDLE;
}


/* ============================================================
 * 启动SPI DMA
 * ============================================================ */

static void MT_StartDMA(void)
{
    HAL_StatusTypeDef ret;

    if (!MT_HardwareReady())
    {
        return;
    }

    mt_state = MT_DRV_TRANSFER;

    mt_transfer_ticks = 0U;

    MT6701_CS_LOW();

    ret = HAL_SPI_TransmitReceive_DMA(
        &hspi3,
        mt_tx,
        mt_rx,
        MT_FRAME_SIZE
    );

    if (ret != HAL_OK)
    {
        MT6701_CS_HIGH();

        mt_state = MT_HardwareReady() ?
                   MT_DRV_IDLE : MT_DRV_FAULT;
    }
}


/* ============================================================
 * 周期采集任务
 *
 * 调用位置：TIM5中断
 * 调用频率：当前10kHz
 *
 * 不执行阻塞式SPI操作
 * ============================================================ */

void MT6701_TimerIRQ(void)
{
    switch (mt_state)
    {
        case MT_DRV_IDLE:

            MT_StartDMA();

            break;


        case MT_DRV_TRANSFER:

            /* DMA超时检测 */
            if (++mt_transfer_ticks >= MT_TIMEOUT_TICKS)
            {
                MT6701_CS_HIGH();

                /*
                 * 硬件已就绪：允许下周期重新采集
                 * 硬件未就绪：进入故障状态
                 */
                mt_state = MT_HardwareReady() ?
                           MT_DRV_IDLE : MT_DRV_FAULT;
            }

            break;


        case MT_DRV_FAULT:
        default:

            /* 故障状态禁止启动新的DMA */
            break;
    }
}


/* ============================================================
 * SPI DMA完成回调
 * ============================================================ */

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi != &hspi3)
    {
        return;
    }

    MT6701_CS_HIGH();

    if (mt_state != MT_DRV_TRANSFER)
    {
        return;
    }

    /* 先解析数据，再释放驱动状态 */
    MT_DecodeFrame();

    mt_state = MT_DRV_IDLE;
}


/* ============================================================
 * SPI错误回调
 * ============================================================ */

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi != &hspi3)
    {
        return;
    }

    MT6701_CS_HIGH();

    mt_state = MT_HardwareReady() ?
               MT_DRV_IDLE : MT_DRV_FAULT;
}


/* ============================================================
 * SPI Abort完成回调
 *
 * 用于外部安全恢复流程
 * ============================================================ */

void HAL_SPI_AbortCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi != &hspi3)
    {
        return;
    }

    MT6701_CS_HIGH();

    mt_state = MT_HardwareReady() ?
               MT_DRV_IDLE : MT_DRV_FAULT;
}


/* ============================================================
 * 角度获取接口
 * ============================================================ */

/**
 * @brief 获取最新有效原始角度
 * @return 0~16383
 */
uint16_t MT6701_GetLatestRawAngle(void)
{
    return mt_raw;
}


/**
 * @brief 获取最新有效机械角度
 * @return 0~2PI rad
 */
float MT6701_GetLatestRad(void)
{
    return (float)mt_raw *
           (MT_TWO_PI / MT_RESOLUTION);
}


/**
 * @brief 获取尚未读取的最新机械角度
 *
 * @param angle_rad 机械角度输出
 *
 * @return 1：获取到新角度
 *         0：没有新角度
 *
 * @note 非阻塞读取，自动清除更新标志
 */
uint8_t MT6701_GetAngleIfUpdated(float *angle_rad)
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

    updated = mt_updated;
    raw = mt_raw;
    mt_updated = 0U;

    __set_PRIMASK(primask);

    if (!updated)
    {
        return 0U;
    }

    /* 角度转换放在临界区之外 */
    *angle_rad = (float)raw *
                 (MT_TWO_PI / MT_RESOLUTION);

    return 1U;
}


/* ============================================================
 * 驱动状态接口
 * ============================================================ */

/* 是否至少收到过一次有效角度 */
uint8_t MT6701_HasValidAngle(void)
{
    return mt_valid;
}


/* 最新角度是否在指定有效时间内 */
uint8_t MT6701_IsFresh(uint32_t max_age_ms)
{
    uint8_t valid;
    uint32_t valid_time;
    uint32_t primask;

    primask = __get_PRIMASK();

    __disable_irq();

    valid = mt_valid;
    valid_time = mt_valid_time;

    __set_PRIMASK(primask);

    return valid &&
           ((uint32_t)(HAL_GetTick() - valid_time)
            <= max_age_ms);
}


/* DMA是否正在传输 */
uint8_t MT6701_IsBusy(void)
{
    return (mt_state == MT_DRV_TRANSFER);
}


/* 驱动是否处于故障状态 */
uint8_t MT6701_IsFault(void)
{
    return (mt_state == MT_DRV_FAULT);
}

