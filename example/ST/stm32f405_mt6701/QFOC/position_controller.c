/*
 * ============================================================
 * File        : position_controller.c
 * Description : FOC Position Controller
 * Author      : YangQingfeng
 * Copyright   : Copyright (c) 2026 清风嵌入式
 * License     : MIT
 * Version     : 1.0.0
 * ============================================================
 *
 * 功能说明：
 *
 * 1. 100Hz位置闭环控制，采用P控制器。
 * 2. 输入目标机械位置rad，输出目标速度rad/s。
 * 3. 支持单圈位置控制及最短路径选择。
 * 4. 支持正反向定位及角度跨圈处理。
 * 5. 支持最大运动速度限制。
 * 6. 支持Keil在线修改位置Kp及速度限幅。
 * 7. 初始化时允许锁定当前位置，避免启动跳变。
 * 8. 复用速度环分段PI及自适应测速窗口。
 *
 * ============================================================
 */

#include "position_controller.h"
#include "speed_controller.h"
#include "motor.h"
#include "foc_config.h"

#include <math.h>
#include <stdint.h>


/* ==================== 在线调节参数 ==================== */

/* 位置比例系数：s^-1 */
volatile float position_kp = 2.0f;

/* 最大运动速度：rad/s */
volatile float position_speed_limit = 3.0f;


/* ==================== 内部状态 ==================== */

/* 目标机械位置：rad */
static volatile float target_position_rad = 0.0f;

/* 实际机械位置：rad */
static volatile float actual_position_rad = 0.0f;

/* 位置误差：rad */
static volatile float position_error_rad = 0.0f;

/* 位置环输出速度：rad/s */
static volatile float speed_ref_rad_s = 0.0f;


/* ==================== 数学函数 ==================== */

/* 浮点数限幅 */
static float Position_Clamp(float value,
                            float min_value,
                            float max_value)
{
    if (value > max_value)
        return max_value;

    if (value < min_value)
        return min_value;

    return value;
}


/* 角度归一化：[0, 2PI) */
static float Position_WrapAngle(float angle)
{
    angle = fmodf(angle, MOTOR_TWO_PI);

    if (angle < 0.0f)
        angle += MOTOR_TWO_PI;

    if (angle >= MOTOR_TWO_PI)
        angle = 0.0f;

    return angle;
}


/* 最短路径误差：[-PI, PI] */
static float Position_WrapError(float error)
{
    if (error > MOTOR_PI)
    {
        error -= MOTOR_TWO_PI;
    }
    else if (error < -MOTOR_PI)
    {
        error += MOTOR_TWO_PI;
    }

    return error;
}


/* 获取方向校准后的机械位置 */
static uint8_t Position_ReadAngle(float *angle)
{
    float mechanical_angle;

    mechanical_angle = Motor_GetMechanicalAngle();

    if (!isfinite(mechanical_angle) ||
        mechanical_angle < 0.0f ||
        mechanical_angle >= MOTOR_TWO_PI)
    {
        return 0U;
    }

    /*
     * 与速度环保持相同的正方向。
     * 正速度对应位置增加。
     */
    *angle = Position_WrapAngle(
        mechanical_angle * MOTOR_PHASE_DIRECTION
    );

    return 1U;
}


/* ==================== 状态管理 ==================== */

/* 初始化 */
void PositionController_Init(void)
{
    target_position_rad = 0.0f;
    actual_position_rad = 0.0f;
    position_error_rad = 0.0f;
    speed_ref_rad_s = 0.0f;
}


/* 将当前位置设置为目标位置 */
uint8_t PositionController_Reset(void)
{
    float angle;

    if (!Position_ReadAngle(&angle))
    {
        return 0U;
    }

    actual_position_rad = angle;
    target_position_rad = angle;

    position_error_rad = 0.0f;
    speed_ref_rad_s = 0.0f;

    SpeedController_SetTargetRadS(0.0f);

    return 1U;
}


/* ==================== 控制接口 ==================== */

/* 设置目标机械位置：rad */
uint8_t PositionController_SetTargetRad(float position_rad)
{
    if (!isfinite(position_rad))
    {
        return 0U;
    }

    target_position_rad =
        Position_WrapAngle(position_rad);

    return 1U;
}


/* 位置环更新：100Hz */
uint8_t PositionController_Update(void)
{
    float actual_position;
    float target_position;
    float kp;
    float speed_limit;

    /* 电机运行检查 */
    if (!Motor_IsRunning())
    {
        goto update_error;
    }

    /* 获取实际机械位置 */
    if (!Position_ReadAngle(&actual_position))
    {
        goto update_error;
    }

    /* 获取目标及在线参数 */
    target_position = target_position_rad;

    kp = position_kp;
    speed_limit = position_speed_limit;

    /* 参数合法性检查 */
    if (!isfinite(target_position) ||
        !isfinite(kp) ||
        !isfinite(speed_limit) ||
        kp < 0.0f ||
        speed_limit < 0.0f)
    {
        goto update_error;
    }

    /* 更新实际位置 */
    actual_position_rad = actual_position;

    /* 计算单圈最短路径误差 */
    position_error_rad = Position_WrapError(
        target_position - actual_position
    );

    /* 位置P控制 */
    speed_ref_rad_s =
        kp * position_error_rad;

    /* 最大运动速度限制 */
    speed_ref_rad_s = Position_Clamp(
        speed_ref_rad_s,
        -speed_limit,
         speed_limit
    );

    /* 将位置环输出传递给速度环 */
    SpeedController_SetTargetRadS(
        speed_ref_rad_s
    );

    /* 获取速度环实际接受的限幅后目标 */
    speed_ref_rad_s =
        SpeedController_GetTargetRadS();

    return 1U;


update_error:

    position_error_rad = 0.0f;
    speed_ref_rad_s = 0.0f;

    SpeedController_SetTargetRadS(0.0f);

    return 0U;
}


/* ==================== 反馈接口 ==================== */

float PositionController_GetTargetRad(void)
{
    return target_position_rad;
}


float PositionController_GetPositionRad(void)
{
    return actual_position_rad;
}


float PositionController_GetError(void)
{
    return position_error_rad;
}


float PositionController_GetSpeedRef(void)
{
    return speed_ref_rad_s;
}
