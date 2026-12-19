/*
 * ============================================================
 * File        : qfoc.c
 * Description : QFOC Unified Control Implementation
 * Author      : YangQingfeng
 * Copyright   : Copyright (c) 2026 清风嵌入式
 * License     : MIT
 * Version     : 1.1.0
 * ============================================================
 *
 * Features:
 * 1. Open-loop V/F + SVPWM
 * 2. Speed closed-loop control
 * 3. Position closed-loop control
 * ============================================================
 */

#include "qfoc.h"

#include "motor.h"
#include "motor_openloop.h"
#include "foc_controller.h"
#include "speed_controller.h"
#include "position_controller.h"

#include <math.h>


/* ==================== 基本配置 ==================== */

/*
 * 位置环分频系数
 *
 * 速度环：1000Hz
 * 位置环：1000 / 10 = 100Hz
 */
#define QFOC_POSITION_DIV    10U


/* ==================== 内部状态 ==================== */

/* 当前控制模式 */
static volatile QFOC_Mode_t qfoc_mode =
    QFOC_MODE_OPENLOOP;

/* 目标机械速度：rad/s */
static volatile float qfoc_target_speed = 0.0f;

/* 初始化及运行标志 */
static volatile uint8_t qfoc_initialized = 0U;
static volatile uint8_t qfoc_running = 0U;

/* 位置环分频计数 */
static uint8_t position_count = 0U;

/* 位置控制状态有效标志 */
static uint8_t position_valid = 0U;


/* ==================== 初始化 ==================== */

void QFOC_Init(void)
{
    if (qfoc_running)
    {
        return;
    }

    qfoc_initialized = 0U;

    qfoc_mode = QFOC_MODE_OPENLOOP;
    qfoc_target_speed = 0.0f;

    position_count = 0U;
    position_valid = 0U;

    /* 初始化各控制模块 */
    Motor_Init();

    MotorOpenLoop_Init();

    SpeedController_Init();

    PositionController_Init();

    /* 初始化控制目标 */
    MotorOpenLoop_SetTargetRadS(0.0f);

    SpeedController_SetTargetRadS(0.0f);

    SpeedController_SetPositionMode(0U);

    qfoc_initialized = 1U;
}


/* ==================== 模式管理 ==================== */

/* 仅允许停止状态切换模式 */
uint8_t QFOC_SetMode(QFOC_Mode_t mode)
{
    if (!qfoc_initialized || qfoc_running)
    {
        return 0U;
    }

    switch (mode)
    {
        case QFOC_MODE_OPENLOOP:
        case QFOC_MODE_SPEED:
        case QFOC_MODE_POSITION:

            qfoc_mode = mode;

            return 1U;

        default:

            return 0U;
    }
}


QFOC_Mode_t QFOC_GetMode(void)
{
    return qfoc_mode;
}


/* ==================== 启动及停止 ==================== */

/*
 * 启动电机
 *
 * 必须在普通任务中调用。
 * 速度及位置模式需要执行转子对齐。
 */
uint8_t QFOC_Start(void)
{
    if (!qfoc_initialized)
    {
        return 0U;
    }

    if (qfoc_running)
    {
        return 1U;
    }

    position_count = 0U;
    position_valid = 0U;

    /* 默认使用普通速度环模式 */
    SpeedController_SetPositionMode(0U);

    /* 根据控制模式复位控制状态 */
    switch (qfoc_mode)
    {
        case QFOC_MODE_OPENLOOP:

            MotorOpenLoop_Reset();

            MotorOpenLoop_SetTargetRadS(
                qfoc_target_speed
            );

            break;


        case QFOC_MODE_SPEED:

            SpeedController_Reset();

            SpeedController_SetTargetRadS(
                qfoc_target_speed
            );

            break;


        case QFOC_MODE_POSITION:

            SpeedController_Reset();

            PositionController_Init();

            /* 关闭零速释放，启用位置模式限幅 */
            SpeedController_SetPositionMode(1U);

            SpeedController_SetTargetRadS(0.0f);

            break;


        default:

            return 0U;
    }

    /* 启动PWM及采样触发 */
    Motor_Start();

    if (!Motor_IsRunning())
    {
        goto start_error;
    }

    /* 闭环模式执行转子电角度零点对齐 */
    if (qfoc_mode == QFOC_MODE_SPEED ||
        qfoc_mode == QFOC_MODE_POSITION)
    {
        if (!Motor_Align())
        {
            goto start_error;
        }
    }

    /* 位置模式锁定当前位置 */
    if (qfoc_mode == QFOC_MODE_POSITION)
    {
        if (!PositionController_Reset())
        {
            goto start_error;
        }

        position_valid = 1U;

        /* 启动后第一个速度周期即执行位置环 */
        position_count = QFOC_POSITION_DIV - 1U;
    }

    qfoc_running = 1U;

    return 1U;


start_error:

    Motor_Stop();

    SpeedController_Reset();

    SpeedController_SetPositionMode(0U);

    position_valid = 0U;

    return 0U;
}


/* 停止电机及所有控制环 */
void QFOC_Stop(void)
{
    qfoc_running = 0U;

    if (!qfoc_initialized)
    {
        return;
    }

    Motor_Stop();

    MotorOpenLoop_Reset();

    SpeedController_Reset();

    SpeedController_SetPositionMode(0U);

    PositionController_Init();

    position_count = 0U;
    position_valid = 0U;
}


/* 获取运行状态 */
uint8_t QFOC_IsRunning(void)
{
    return qfoc_running;
}


/* ==================== 速度控制接口 ==================== */

/* 设置目标机械角速度：rad/s */
void QFOC_SetTargetSpeed(float speed_rad_s)
{
    if (!qfoc_initialized ||
        !isfinite(speed_rad_s))
    {
        return;
    }

    switch (qfoc_mode)
    {
        case QFOC_MODE_OPENLOOP:

            MotorOpenLoop_SetTargetRadS(speed_rad_s);

            qfoc_target_speed =
                MotorOpenLoop_GetTargetRadS();

            break;


        case QFOC_MODE_SPEED:

            SpeedController_SetTargetRadS(speed_rad_s);

            qfoc_target_speed =
                SpeedController_GetTargetRadS();

            break;


        case QFOC_MODE_POSITION:

            /* 位置模式由位置环提供目标速度 */
            break;


        default:

            break;
    }
}


/* 获取目标机械速度 */
float QFOC_GetTargetSpeed(void)
{
    if (qfoc_mode == QFOC_MODE_POSITION)
    {
        return SpeedController_GetTargetRadS();
    }

    return qfoc_target_speed;
}


/* ==================== 位置控制接口 ==================== */

/*
 * 设置目标机械位置：rad
 *
 * 仅在位置控制模式运行时有效。
 * 目标位置自动归一化至[0, 2PI)。
 */
uint8_t QFOC_SetTargetPosition(float position_rad)
{
    if (!qfoc_initialized ||
        !qfoc_running ||
        qfoc_mode != QFOC_MODE_POSITION)
    {
        return 0U;
    }

    return PositionController_SetTargetRad(
        position_rad
    );
}


/* 获取目标机械位置：rad */
float QFOC_GetTargetPosition(void)
{
    return PositionController_GetTargetRad();
}


/* 获取实际机械位置：rad */
float QFOC_GetPosition(void)
{
    return PositionController_GetPositionRad();
}


/* 获取位置误差：rad */
float QFOC_GetPositionError(void)
{
    return PositionController_GetError();
}


/* ==================== 电流控制任务 ==================== */

/* 调用频率：20kHz */
void QFOC_Update(void)
{
    if (!qfoc_running)
    {
        return;
    }

    switch (qfoc_mode)
    {
        case QFOC_MODE_OPENLOOP:

            MotorOpenLoop_UpdateSVPWM();

            break;


        case QFOC_MODE_SPEED:
        case QFOC_MODE_POSITION:

            Motor_Update();

            break;


        default:

            break;
    }
}


/* ==================== 编码器反馈任务 ==================== */

/* 对齐期间也必须允许角度更新 */
void QFOC_UpdateFeedback(void)
{
    if (!qfoc_initialized)
    {
        return;
    }

    Motor_UpdateFeedback();
}


/* ==================== 位置控制任务 ==================== */

/*
 * 调用频率：100Hz
 *
 * 由QFOC_UpdateSpeed()内部分频调用。
 * 板级不需要再次调用。
 */
void QFOC_UpdatePosition(void)
{
    if (!qfoc_running ||
        qfoc_mode != QFOC_MODE_POSITION)
    {
        return;
    }

    position_valid = PositionController_Update();

    /* 位置数据或参数异常，复位速度控制输出 */
    if (!position_valid)
    {
        SpeedController_Reset();
    }
}


/* ==================== 速度控制任务 ==================== */

/*
 * 调用频率：1kHz
 *
 * 速度模式：
 *     目标速度 -> 速度PI -> Iq
 *
 * 位置模式：
 *     位置P -> 目标速度 -> 速度PI -> Iq
 */
void QFOC_UpdateSpeed(void)
{
    if (!qfoc_running)
    {
        return;
    }

    switch (qfoc_mode)
    {
        case QFOC_MODE_SPEED:

            SpeedController_Update();

            break;


        case QFOC_MODE_POSITION:

            /* 位置环10分频：100Hz */
            if (++position_count >= QFOC_POSITION_DIV)
            {
                position_count = 0U;

                QFOC_UpdatePosition();
            }

            /* 速度环保持1kHz运行 */
            if (position_valid)
            {
                SpeedController_Update();
            }
            else
            {
                FOC_SetCurrentRef(0.0f, 0.0f);
            }

            break;


        default:

            break;
    }
}
