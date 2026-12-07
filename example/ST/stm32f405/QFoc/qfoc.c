/*
 * ============================================================
 * File        : qfoc.c
 * Description : QFOC unified control implementation
 * Author      : YangQingfeng
 * Copyright   : Copyright (c) 2026 清风嵌入式
 * License     : MIT
 * Version     : 1.0.0
 *
 * Features:
 * 1. Open-loop V/F + SVPWM
 * 2. Speed closed-loop control
 * 3. Position closed-loop control (Reserved)
 * ============================================================
 */

#include "qfoc.h"

#include "motor.h"
#include "motor_openloop.h"
#include "foc_controller.h"
#include "speed_controller.h"

#include <math.h>


/* ============================================================
 * QFOC默认配置
 * ============================================================ */

/* 默认控制模式 */
static volatile QFOC_Mode_t qfoc_mode =
    QFOC_MODE_OPENLOOP;

/* 目标机械角速度：rad/s */
static volatile float qfoc_target_speed = 0.0f;


/* ============================================================
 * QFOC内部状态
 * ============================================================ */

/* 初始化完成标志 */
static volatile uint8_t qfoc_initialized = 0U;

/* QFOC控制运行标志 */
static volatile uint8_t qfoc_running = 0U;


/* ============================================================
 * 初始化
 *
 * 调用条件：
 * 板级PWM、ADC、编码器等外设已初始化
 *
 * 注意：
 * 初始化不会自动启动电机
 * 仅允许在停止状态下调用
 * ============================================================ */

void QFOC_Init(void)
{
    if (qfoc_running)
    {
        return;
    }

    qfoc_initialized = 0U;

    /* 初始化控制状态 */
    qfoc_mode = QFOC_MODE_OPENLOOP;
    qfoc_target_speed = 0.0f;

    /* 初始化电机及FOC电流控制器 */
    Motor_Init();

    /* 初始化开环控制器 */
    MotorOpenLoop_Init();

    /* 初始化速度控制器 */
    SpeedController_Init();

    /* 初始化控制目标 */
    MotorOpenLoop_SetTargetRadS(0.0f);

    SpeedController_SetTargetRadS(0.0f);

    /* 位置控制器暂时预留 */

    qfoc_initialized = 1U;
}


/* ============================================================
 * 设置控制模式
 *
 * 为防止切换时产生电压、电流冲击，
 * 只允许在停止状态下切换控制模式。
 *
 * 返回：
 * 1：设置成功
 * 0：设置失败
 * ============================================================ */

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


/* ============================================================
 * 获取当前控制模式
 * ============================================================ */

QFOC_Mode_t QFOC_GetMode(void)
{
    return qfoc_mode;
}


/* ============================================================
 * 启动电机
 *
 * 开环模式：
 * 启动PWM，由开环控制器完成预定位及加速。
 *
 * 速度模式：
 * 启动PWM、编码器零点对齐、启动速度闭环。
 *
 * 位置模式：
 * 暂时预留，不允许实际启动。
 *
 * 注意：
 * 必须在普通任务中调用，不能在中断中调用。
 * ============================================================ */

uint8_t QFOC_Start(void)
{
    /* 检查初始化状态 */
    if (!qfoc_initialized)
    {
        return 0U;
    }

    /* 已经运行 */
    if (qfoc_running)
    {
        return 1U;
    }

    /* 位置模式暂未实现 */
    if (qfoc_mode == QFOC_MODE_POSITION)
    {
        return 0U;
    }

    /* 根据控制模式初始化运行状态 */
    switch (qfoc_mode)
    {
        /* ====================================================
         * 开环模式
         * ==================================================== */

        case QFOC_MODE_OPENLOOP:

            MotorOpenLoop_Reset();

            MotorOpenLoop_SetTargetRadS(
                qfoc_target_speed
            );

            break;


        /* ====================================================
         * 速度闭环模式
         * ==================================================== */

        case QFOC_MODE_SPEED:

            /* 清除速度环积分及测速状态 */
            SpeedController_Reset();

            SpeedController_SetTargetRadS(
                qfoc_target_speed
            );

            break;


        default:

            return 0U;
    }

    /* 启动底层PWM及采样触发 */
    Motor_Start();

    /* 检查硬件是否启动成功 */
    if (!Motor_IsRunning())
    {
        Motor_Stop();

        return 0U;
    }

    /* 闭环模式需要进行编码器零点对齐 */
    if (qfoc_mode == QFOC_MODE_SPEED)
    {
        if (!Motor_Align())
        {
            Motor_Stop();

            return 0U;
        }
    }

    /* 允许QFOC周期控制任务执行 */
    qfoc_running = 1U;

    return 1U;
}


/* ============================================================
 * 停止电机
 *
 * 停止控制任务、关闭PWM、复位控制器。
 *
 * 保留当前控制模式和目标速度。
 * ============================================================ */

void QFOC_Stop(void)
{
    /* 首先禁止周期控制任务 */
    qfoc_running = 0U;

    if (!qfoc_initialized)
    {
        return;
    }

    /* 停止电机硬件 */
    Motor_Stop();

    /* 复位开环状态 */
    MotorOpenLoop_Reset();

    /* 复位速度控制器 */
    SpeedController_Reset();
}


/* ============================================================
 * 获取QFOC运行状态
 * ============================================================ */

uint8_t QFOC_IsRunning(void)
{
    return qfoc_running;
}


/* ============================================================
 * 设置目标机械角速度
 *
 * 单位：rad/s
 *
 * 根据当前模式转发到对应控制器。
 *
 * 开环模式目前仅支持正转。
 * 速度模式正反转由速度控制器决定。
 * ============================================================ */

void QFOC_SetTargetSpeed(float speed_rad_s)
{
    if (!qfoc_initialized)
    {
        return;
    }

    /* 检查非法数值 */
    if (!isfinite(speed_rad_s))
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

            /* 位置模式暂未实现 */
            break;


        default:

            break;
    }
}


/* ============================================================
 * 获取目标机械角速度
 *
 * 单位：rad/s
 * ============================================================ */

float QFOC_GetTargetSpeed(void)
{
    return qfoc_target_speed;
}


/* ============================================================
 * QFOC主控制任务
 *
 * 调用位置：
 * ADC采样完成中断 / 电流控制任务
 *
 * 调用周期：
 * 必须与FOC_CURRENT_LOOP_DT一致
 *
 * 根据控制模式执行：
 *
 * OPENLOOP：
 *     V/F + SVPWM
 *
 * SPEED：
 *     FOC电流闭环
 *
 * POSITION：
 *     预留FOC电流闭环
 * ============================================================ */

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


/* ============================================================
 * QFOC编码器反馈任务
 *
 * 调用位置：
 * 编码器反馈定时器 / 编码器反馈任务
 *
 * 注意：
 * 即使电机没有进入运行状态，也必须允许角度更新，
 * 否则Motor_Align()无法获取最新编码器反馈。
 * ============================================================ */

void QFOC_UpdateFeedback(void)
{
    if (!qfoc_initialized)
    {
        return;
    }

    Motor_UpdateFeedback();
}


/* ============================================================
 * QFOC速度控制任务
 *
 * 调用位置：
 * 速度控制定时器
 *
 * 调用频率：
 * 必须与速度控制器的周期配置一致
 *
 * 速度模式：
 * 目标速度 -> 速度PI -> Iq目标
 *
 * 位置模式：
 * 后续由位置环提供速度目标
 * ============================================================ */

void QFOC_UpdateSpeed(void)
{
    if (!qfoc_running)
    {
        return;
    }

    switch (qfoc_mode)
    {
        case QFOC_MODE_SPEED:
        case QFOC_MODE_POSITION:

            /* 执行测速及速度闭环 */
            SpeedController_Update();

            

            break;


        default:

            break;
    }
}


/* ============================================================
 * QFOC位置控制任务
 *
 * 暂时预留。
 *
 * 后续控制流程：
 *
 * 目标位置
 *     ↓
 * 位置控制器
 *     ↓
 * 目标速度
 *     ↓
 * 速度控制器
 *     ↓
 * Iq目标
 *     ↓
 * FOC电流控制器
 * ============================================================ */

void QFOC_UpdatePosition(void)
{
    if (!qfoc_running ||
        qfoc_mode != QFOC_MODE_POSITION)
    {
        return;
    }

    /* TODO: PositionController_Update(); */
}

