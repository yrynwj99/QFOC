
/*
 * ============================================================
 * File        : motor_port.c
 * Description : Motor hardware abstraction layer
 * Author      : YangQingfeng
 * Copyright   : Copyright (c) 2026 清风嵌入式
 * License     : MIT
 * Version     : 1.0.0
 *
 * Hardware:
 * MCU         : STM32F405
 * PWM         : TIM3 CH1 / CH2 / CH3
 * ADC Trigger : TIM3 CH4
 * Encoder     : MT6701
 * Current     : CurrentSense
 *
 * ============================================================
 */

#include "motor_port.h"

#include "tim.h"
#include "mt6701.h"
#include "current_sense.h"

#include "stm32f4xx_hal.h"

#include <stdint.h>
#include <stddef.h>

/* 用户需要修改 */
/* 电机底层调用函数 */
/* 此文件为电机底层硬件抽象层 */

/* ============================================================
 * TIM3 PWM硬件映射
 *
 * 当前硬件：STM32F405
 *
 * U = PC8 = TIM3_CH3
 * V = PC7 = TIM3_CH2
 * W = PC6 = TIM3_CH1
 * ============================================================ */
#define MOTOR_PORT_U_CHANNEL TIM_CHANNEL_3
#define MOTOR_PORT_V_CHANNEL TIM_CHANNEL_2
#define MOTOR_PORT_W_CHANNEL TIM_CHANNEL_1

/* ============================================================
 * ADC触发配置
 * ============================================================ */
/* TIM3 CH4 ADC触发比较值 */
#define MOTOR_PORT_ADC_TRIGGER_CCR4 2080U

/* ============================================================
 * 编码器配置
 * ============================================================ */
/* MT6701：14bit */
#define MOTOR_PORT_ENCODER_RESOLUTION 16384.0f
/* 2PI */
#define MOTOR_PORT_TWO_PI 6.28318530718f
/* ============================================================
 * 内部状态
 * ============================================================ */

/*
 * 编码器数据更新标志
 *
 * 0：没有新数据
 * 1：有新数据
 *
 * 由DMA完成通知函数置1
 * 由角度获取函数清0
 */
static volatile uint8_t encoder_updated = 0;

/* ============================================================
 * 内部函数：占空比限制
 * ============================================================ */

static float MotorPort_ClampDuty(float duty)
{
    /* 处理NaN */
    if (!(duty >= 0.0f))
    {
        return 0.0f;
    }

    if (duty > 1.0f)
    {
        return 1.0f;
    }

    return duty;
}

void MotorPort_DelayMs(uint32_t ms)
{
    HAL_Delay(ms);
}

/* ============================================================
 * 设置三相PWM
 *
 * 输入：
 * duty_u / duty_v / duty_w
 *
 * 范围：
 * 0.0 ~ 1.0
 *
 * ============================================================ */

void MotorPort_SetPWM(float duty_u,
                      float duty_v,
                      float duty_w)
{
    uint32_t period;

    uint32_t ccr_u;
    uint32_t ccr_v;
    uint32_t ccr_w;

    /* 获取TIM3 ARR */
    period = __HAL_TIM_GET_AUTORELOAD(&htim3);

    if (period == 0U)
    {
        return;
    }

    /* 占空比限制 */
    duty_u = MotorPort_ClampDuty(duty_u);
    duty_v = MotorPort_ClampDuty(duty_v);
    duty_w = MotorPort_ClampDuty(duty_w);

    /* 计算CCR */
    ccr_u = (uint32_t)(duty_u * (float)period);
    ccr_v = (uint32_t)(duty_v * (float)period);
    ccr_w = (uint32_t)(duty_w * (float)period);

    /* 更新三相PWM */
    __HAL_TIM_SET_COMPARE(
        &htim3,
        MOTOR_PORT_U_CHANNEL,
        ccr_u);

    __HAL_TIM_SET_COMPARE(
        &htim3,
        MOTOR_PORT_V_CHANNEL,
        ccr_v);

    __HAL_TIM_SET_COMPARE(
        &htim3,
        MOTOR_PORT_W_CHANNEL,
        ccr_w);
}

/* ============================================================
 * 启动PWM及ADC触发
 * ============================================================ */

uint8_t MotorPort_Start(void)
{
    /* 初始中性占空比 */
    MotorPort_SetPWM(
        0.5f,
        0.5f,
        0.5f);

    /* 设置ADC触发位置 */
    __HAL_TIM_SET_COMPARE(
        &htim3,
        TIM_CHANNEL_4,
        MOTOR_PORT_ADC_TRIGGER_CCR4);

    /* 启动U相 */
    if (HAL_TIM_PWM_Start(
            &htim3,
            MOTOR_PORT_U_CHANNEL) != HAL_OK)
    {
        goto start_error;
    }

    /* 启动V相 */
    if (HAL_TIM_PWM_Start(
            &htim3,
            MOTOR_PORT_V_CHANNEL) != HAL_OK)
    {
        goto start_error;
    }

    /* 启动W相 */
    if (HAL_TIM_PWM_Start(
            &htim3,
            MOTOR_PORT_W_CHANNEL) != HAL_OK)
    {
        goto start_error;
    }

    /* 启动ADC触发 */
    if (HAL_TIM_PWM_Start(
            &htim3,
            TIM_CHANNEL_4) != HAL_OK)
    {
        goto start_error;
    }
		
		CurrentSense_CalibrateOffset();

    return 1U;

start_error:

    MotorPort_Stop();

    return 0U;
}

/* ============================================================
 * 停止PWM及ADC触发
 * ============================================================ */

void MotorPort_Stop(void)
{
    /* 首先停止ADC触发 */
    HAL_TIM_PWM_Stop(
        &htim3,
        TIM_CHANNEL_4);

    /* 设置中性占空比 */
    MotorPort_SetPWM(
        0.5f,
        0.5f,
        0.5f);

    /* 停止三相PWM */
    HAL_TIM_PWM_Stop(
        &htim3,
        MOTOR_PORT_U_CHANNEL);

    HAL_TIM_PWM_Stop(
        &htim3,
        MOTOR_PORT_V_CHANNEL);

    HAL_TIM_PWM_Stop(
        &htim3,
        MOTOR_PORT_W_CHANNEL);
}

/* ============================================================
 * 编码器数据更新通知
 *
 * 调用位置：
 * MT6701 SPI DMA完成回调
 *
 * 注意：
 * 必须在MT6701原始角度缓存更新之后调用
 * ============================================================ */

void MotorPort_NotifyEncoderUpdated(void)
{
    encoder_updated = 1U;
}

/* ============================================================
 * 获取最新机械角度
 *
 * 返回：
 * 1：成功获取新角度
 * 0：没有新数据
 *
 * 处理：
 * 1. 检查更新标志
 * 2. 原子读取并清除标志
 * 3. 读取MT6701原始角度
 * 4. 转换为0~2PI机械角度
 *
 * ============================================================ */

uint8_t MotorPort_GetMechanicalAngleIfUpdated(float *angle_rad)
{
    uint8_t updated;

    uint16_t raw_angle;

    uint32_t primask;

    /* 检查输出指针 */
    if (angle_rad == NULL)
    {
        return 0U;
    }

    /* ========================================================
     * 原子读取更新标志
     *
     * 防止DMA完成中断恰好发生在：
     * 读取标志与清除标志之间
     * ======================================================== */

    primask = __get_PRIMASK();

    __disable_irq();

    updated = encoder_updated;

    if (updated)
    {
        /* 消费本次更新 */
        encoder_updated = 0U;

        /* 读取最新原始角度缓存 */
        raw_angle =
            MT6701_GetLatestRawAngle() & 0x3FFFU;
    }
    else
    {
        raw_angle = 0U;
    }

    /* 恢复之前的中断状态 */
    if (primask == 0U)
    {
        __enable_irq();
    }

    /* 没有新数据 */
    if (!updated)
    {
        return 0U;
    }

    /* ========================================================
     * 原始角度转换为机械角度
     *
     * raw_angle：
     * 0 ~ 16383
     *
     * angle_rad：
     * 0 ~ 2PI
     * ======================================================== */

    *angle_rad =
        (float)raw_angle *
        (MOTOR_PORT_TWO_PI /
         MOTOR_PORT_ENCODER_RESOLUTION);

    return 1U;
}

/* ============================================================
 * 获取三相电流
 *
 * 单位：A
 *
 * ADC采样、偏置校准、电流换算由CurrentSense负责
 * ============================================================ */

void MotorPort_GetCurrents(float *iu,
                           float *iv,
                           float *iw)
{
    if ((iu == NULL) ||
        (iv == NULL) ||
        (iw == NULL))
    {
        return;
    }

    /* 默认值 */
    *iu = 0.0f;
    *iv = 0.0f;
    *iw = 0.0f;

    /* 获取三相电流 */
    CurrentSense_GetCurrents(
        iu,
        iv,
        iw);
}
