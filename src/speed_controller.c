/*
 * ============================================================
 * File        : speed_controller.c
 * Description : FOC Speed Controller
 * Author      : YangQingfeng
 * Copyright   : Copyright (c) 2026 清风嵌入式
 * Version     : 4.0.0
 *
 * 功能：
 * 1. 1kHz速度闭环
 * 2. 多段PI参数线性插值
 * 3. 相邻角度增量累计测速
 * 4. 分段测速窗口
 * 5. 一阶低通滤波
 * 6. 条件积分抗饱和
 * 7. Iq输出限幅
 * 8. Keil在线调参
 * ============================================================
 */

#include "speed_controller.h"
#include "motor.h"
#include "foc_controller.h"
#include "foc_config.h"

#include <stdint.h>
#include <math.h>


/* ============================================================
 * 1. 基本配置
 * ============================================================ */

/* 速度环频率：1kHz */
#define SPEED_LOOP_FREQ             1000.0f
#define SPEED_LOOP_DT               0.001f


/* 数学常量 */
#define SPEED_PI                    3.14159265359f
#define SPEED_TWO_PI                6.28318530718f

/* 最大测速窗口：60ms */
#define SPEED_MAX_WINDOW            60U

/* 速度控制滤波：tau = 10ms */
#define SPEED_FILTER_ALPHA          0.0951626f

/* 显示速度滤波：tau = 500ms */
#define SPEED_DISPLAY_ALPHA         0.001998f

/* 显示滤波开关 */
#define SPEED_DISPLAY_ENABLE        1U

/*
 * 全局Iq安全限幅
 *
 * 参数表中的Iq限幅不能超过该值。
 * 实际允许电流需要根据电机及驱动硬件确认。
 */
#define SPEED_IQ_MAX_LIMIT          0.50f


/* ============================================================
 * 2. 分段速度参数表
 *
 * 非静态全局变量，支持Keil Debug在线修改。
 *
 * speed     目标机械速度 rad/s
 * kp        比例系数
 * ki        积分系数
 * iq_limit  Iq及积分限幅 A
 * window_ms 测速窗口 ms
 *
 * 注意：
 * speed必须严格按照从小到大排列。
 *
 * 0.05rad/s以内沿用已验证参数。
 * 其他速度节点需要进一步实测。
 * ============================================================ */

volatile SpeedParam_t
    speed_param_table[SPEED_PARAM_COUNT] =
{
    /* speed    Kp        Ki       Iq限幅   窗口 */

    /* 超低速：已验证 */
    { 0.02f,    0.015f,   1.00f,   0.08f,   30.0f },
    { 0.04f,    0.015f,   1.00f,   0.08f,   30.0f },
    { 0.05f,    0.015f,   1.00f,   0.08f,   30.0f },

    /* 超低速过渡区：重点调试 */
    { 0.06f,    0.015f,   0.85f,   0.08f,   30.0f },
    { 0.08f,    0.015f,   0.65f,   0.08f,   30.0f },
    { 0.10f,    0.015f,   0.50f,   0.08f,   30.0f },

    /* 低速区 */
    { 0.15f,    0.012f,   0.40f,   0.10f,   30.0f },
    { 0.20f,    0.012f,   0.30f,   0.12f,   30.0f },
    { 0.30f,    0.010f,   0.25f,   0.15f,   25.0f },

    /* 中速区 */
    { 0.50f,    0.010f,   0.20f,   0.20f,   20.0f },
    { 0.80f,    0.008f,   0.15f,   0.30f,   15.0f },

    /* 较高速度区 */
    { 1.50f,    0.006f,   0.10f,   0.40f,   10.0f },
    { 3.00f,    0.0035f,  0.05f,   0.50f,    5.0f }
};


/* ============================================================
 * 3. 速度环内部状态
 * ============================================================ */

/* 当前实际使用的参数 */
static SpeedParam_t speed_param;

/* 速度环积分 */
static float speed_integral = 0.0f;

/* 目标机械速度 */
static volatile float target_speed_rad_s = 0.0f;

/* 原始窗口测速 */
static volatile float speed_raw_rad_s = 0.0f;

/* 滤波后的速度：参与速度PI */
static volatile float actual_speed_rad_s = 0.0f;

/* 显示速度：不参与速度PI */
static volatile float display_speed_rad_s = 0.0f;

/* 速度误差 */
static volatile float speed_error_rad_s = 0.0f;

/* Iq参考值 */
static volatile float iq_ref_output = 0.0f;

/* 当前测速窗口 */
static uint8_t speed_window_count = 30U;

/* 滤波初始化状态 */
static uint8_t filter_initialized = 0U;

/* 电机运行状态记录 */
static uint8_t speed_was_running = 0U;


/* ============================================================
 * 4. 角度历史缓存
 *
 * 保存相邻1ms的机械角度增量。
 * ============================================================ */

static float delta_history[SPEED_MAX_WINDOW];

static uint16_t history_index = 0U;

static uint16_t history_count = 0U;

static float last_mechanical_angle = 0.0f;

static uint8_t angle_initialized = 0U;


/* ============================================================
 * 5. 基础数学函数
 * ============================================================ */

static float Speed_Clamp(float value,
                         float min_value,
                         float max_value)
{
    if (value > max_value)
        return max_value;

    if (value < min_value)
        return min_value;

    return value;
}


static float Speed_Lerp(float a,
                        float b,
                        float ratio)
{
    return a + (b - a) * ratio;
}


/**
 * @brief 处理机械角度跨圈
 */
static float Speed_WrapDelta(float delta)
{
    if (delta > SPEED_PI)
    {
        delta -= SPEED_TWO_PI;
    }
    else if (delta < -SPEED_PI)
    {
        delta += SPEED_TWO_PI;
    }

    return delta;
}


/* ============================================================
 * 6. 根据目标速度获取参数
 *
 * 相邻节点线性插值。
 * 正转和反转共用一套参数。
 *
 * 每次更新重新读取全局参数表，
 * 支持Keil在线修改。
 * ============================================================ */

static uint8_t Speed_UpdateParam(float target_speed)
{
    uint16_t i;

    float speed;
    float ratio;

    SpeedParam_t left;
    SpeedParam_t right;

    speed = fabsf(target_speed);

    /* 默认使用第一个参数节点 */
    speed_param = speed_param_table[0];

    if (speed > speed_param.speed)
    {
        for (i = 0U; i < SPEED_PARAM_COUNT - 1U; i++)
        {
            left = speed_param_table[i];
            right = speed_param_table[i + 1U];

            /* 防止在线修改速度节点时出现除零 */
            if (!(right.speed > left.speed))
            {
                return 0U;
            }

            if (speed <= right.speed)
            {
                ratio =
                    (speed - left.speed) /
                    (right.speed - left.speed);

                ratio = Speed_Clamp(
                    ratio, 0.0f, 1.0f
                );

                speed_param.kp = Speed_Lerp(
                    left.kp,
                    right.kp,
                    ratio
                );

                speed_param.ki = Speed_Lerp(
                    left.ki,
                    right.ki,
                    ratio
                );

                speed_param.iq_limit = Speed_Lerp(
                    left.iq_limit,
                    right.iq_limit,
                    ratio
                );

                speed_param.window_ms = Speed_Lerp(
                    left.window_ms,
                    right.window_ms,
                    ratio
                );

                break;
            }

            /* 超过当前节点时使用右侧参数 */
            speed_param = right;
        }
    }

    speed_param.speed = speed;

    /* 在线调参合法性检查 */
    if (!isfinite(speed_param.kp) ||
        !isfinite(speed_param.ki) ||
        !isfinite(speed_param.iq_limit) ||
        !isfinite(speed_param.window_ms) ||
        speed_param.kp < 0.0f ||
        speed_param.ki < 0.0f)
    {
        return 0U;
    }

    /* Iq限幅保护 */
    speed_param.iq_limit = Speed_Clamp(
        speed_param.iq_limit,
        0.0f,
        SPEED_IQ_MAX_LIMIT
    );

    /* 测速窗口保护 */
    speed_param.window_ms = Speed_Clamp(
        speed_param.window_ms,
        1.0f,
        (float)SPEED_MAX_WINDOW
    );

    /* 转换为实际窗口采样数量 */
    speed_window_count =
        (uint8_t)(speed_param.window_ms + 0.5f);

    return 1U;
}


/* ============================================================
 * 7. 保存机械角度增量
 *
 * 每1ms调用一次。
 * ============================================================ */

static uint8_t Speed_PushAngle(float angle)
{
    float delta;

    /* 首次读取角度 */
    if (!angle_initialized)
    {
        last_mechanical_angle = angle;

        angle_initialized = 1U;

        return 0U;
    }

    /* 计算相邻角度增量 */
    delta = angle - last_mechanical_angle;

    /* 跨圈处理及方向修正 */
    delta = Speed_WrapDelta(delta);

    delta *= MOTOR_PHASE_DIRECTION;

    last_mechanical_angle = angle;

    /* 保存增量 */
    delta_history[history_index] = delta;

    /* 环形缓存 */
    history_index++;

    if (history_index >= SPEED_MAX_WINDOW)
    {
        history_index = 0U;
    }

    /* 有效数据数量 */
    if (history_count < SPEED_MAX_WINDOW)
    {
        history_count++;
    }

    return 1U;
}


/* ============================================================
 * 8. 计算窗口平均速度
 *
 * omega = sum(delta_angle) / (N * dt)
 *
 * 支持动态测速窗口，不受整圈跨越影响。
 * ============================================================ */

static float Speed_CalcWindowSpeed(uint16_t window)
{
    uint16_t i;

    uint16_t index = history_index;

    float delta_sum = 0.0f;

    if (window == 0U ||
        window > history_count)
    {
        return 0.0f;
    }

    /* 从最新数据开始向前累计 */
    for (i = 0U; i < window; i++)
    {
        if (index == 0U)
        {
            index = SPEED_MAX_WINDOW;
        }

        index--;

        delta_sum += delta_history[index];
    }

    return delta_sum /
           ((float)window * SPEED_LOOP_DT);
}


/* ============================================================
 * 9. 速度低通滤波
 *
 * 控制滤波：10ms
 * 显示滤波：500ms
 *
 * 显示速度不参与PI。
 * ============================================================ */

static void Speed_FilterUpdate(float raw_speed)
{
    if (!filter_initialized)
    {
        actual_speed_rad_s = raw_speed;

        display_speed_rad_s = raw_speed;

        filter_initialized = 1U;

        return;
    }

    /* 控制速度低通滤波 */
    actual_speed_rad_s +=
        SPEED_FILTER_ALPHA *
        (raw_speed - actual_speed_rad_s);

#if SPEED_DISPLAY_ENABLE

    /* 显示速度低通滤波 */
    display_speed_rad_s +=
        SPEED_DISPLAY_ALPHA *
        (raw_speed - display_speed_rad_s);

#else

    display_speed_rad_s = actual_speed_rad_s;

#endif
}


/* ============================================================
 * 10. 速度环PI
 *
 * 1. 比例计算
 * 2. 积分计算
 * 3. 积分限幅
 * 4. 条件积分抗饱和
 * 5. Iq输出限幅
 *
 * 保留原版本的积分边界处理思想：
 * 未饱和时允许积分增长到输出边界；
 * 已饱和时只允许解除饱和方向的积分。
 * ============================================================ */

static float Speed_PI_Update(float error)
{
    float p;

    float integral_new;

    float output_old;
    float output_new;

    float limit = speed_param.iq_limit;

    /* 比例项 */
    p = speed_param.kp * error;

    /* 历史积分限幅 */
    speed_integral = Speed_Clamp(
        speed_integral,
        -limit,
         limit
    );

    /* 当前未限幅输出 */
    output_old = p + speed_integral;

    /* 候选积分 */
    integral_new =
        speed_integral +
        speed_param.ki *
        error *
        SPEED_LOOP_DT;

    integral_new = Speed_Clamp(
        integral_new,
        -limit,
         limit
    );

    /* 候选输出 */
    output_new = p + integral_new;

    /* 正向饱和 */
    if (output_old >= limit)
    {
        /* 只允许积分减小 */
        if (integral_new < speed_integral)
        {
            speed_integral = integral_new;
        }
    }
    /* 负向饱和 */
    else if (output_old <= -limit)
    {
        /* 只允许积分增大 */
        if (integral_new > speed_integral)
        {
            speed_integral = integral_new;
        }
    }
    /* 当前未饱和 */
    else
    {
        /* 限制积分到输出边界 */
        if (output_new > limit)
        {
            integral_new = limit - p;
        }
        else if (output_new < -limit)
        {
            integral_new = -limit - p;
        }

        speed_integral = Speed_Clamp(
            integral_new,
            -limit,
             limit
        );
    }

    /* 最终Iq输出 */
    return Speed_Clamp(
        p + speed_integral,
        -limit,
         limit
    );
}


/* ============================================================
 * 11. 清空控制器内部状态
 *
 * 不修改目标速度及全局参数表。
 * ============================================================ */

static void Speed_ClearState(void)
{
    speed_integral = 0.0f;

    speed_raw_rad_s = 0.0f;

    actual_speed_rad_s = 0.0f;

    display_speed_rad_s = 0.0f;

    speed_error_rad_s = 0.0f;

    iq_ref_output = 0.0f;

    history_index = 0U;

    history_count = 0U;

    last_mechanical_angle = 0.0f;

    angle_initialized = 0U;

    filter_initialized = 0U;

    speed_param = speed_param_table[0];

    speed_window_count = 30U;
}


/* ============================================================
 * 12. 初始化
 * ============================================================ */

void SpeedController_Init(void)
{
    target_speed_rad_s = 0.0f;

    speed_was_running = 0U;

    Speed_ClearState();

    FOC_SetCurrentRef(0.0f, 0.0f);
}


/* ============================================================
 * 13. 复位
 *
 * 建议在停止速度环更新后调用。
 * ============================================================ */

void SpeedController_Reset(void)
{
    target_speed_rad_s = 0.0f;

    speed_was_running = 0U;

    Speed_ClearState();

    FOC_SetCurrentRef(0.0f, 0.0f);
}


/* ============================================================
 * 14. 设置目标机械速度
 * ============================================================ */

void SpeedController_SetTargetRadS(float speed_rad_s)
{
    if (!isfinite(speed_rad_s))
    {
        speed_rad_s = 0.0f;
    }

    target_speed_rad_s = speed_rad_s;
}


/* ============================================================
 * 15. 速度环更新
 *
 * 调用频率：1kHz
 *
 * 流程：
 * 1. 检查运行状态
 * 2. 获取机械角度
 * 3. 更新分段参数
 * 4. 保存机械角度增量
 * 5. 窗口测速
 * 6. 速度滤波
 * 7. PI计算
 * 8. 更新FOC电流参考值
 * ============================================================ */

void SpeedController_Update(void)
{
    float target_speed;

    float mechanical_angle;

    /* ========================================================
     * 1. 检查电机运行状态
     * ======================================================== */

    if (!Motor_IsRunning())
    {
        /* 只在运行到停止的切换时清空状态 */
        if (speed_was_running)
        {
            Speed_ClearState();

            speed_was_running = 0U;
        }

        FOC_SetCurrentRef(0.0f, 0.0f);

        return;
    }

    speed_was_running = 1U;

    /* ========================================================
     * 2. 获取目标速度及机械角度
     * ======================================================== */

    target_speed = target_speed_rad_s;

    mechanical_angle = Motor_GetMechanicalAngle();

    /* 角度合法性检查 */
    if (!isfinite(mechanical_angle) ||
        mechanical_angle < 0.0f ||
        mechanical_angle >= SPEED_TWO_PI)
    {
        Speed_ClearState();

        FOC_SetCurrentRef(0.0f, 0.0f);

        return;
    }

    /* ========================================================
     * 3. 更新分段PI参数
     * ======================================================== */

    if (!Speed_UpdateParam(target_speed))
    {
        Speed_ClearState();

        FOC_SetCurrentRef(0.0f, 0.0f);

        return;
    }

    /* ========================================================
     * 4. 保存机械角度增量
     * ======================================================== */

    if (!Speed_PushAngle(mechanical_angle))
    {
        FOC_SetCurrentRef(0.0f, 0.0f);

        return;
    }

    /* ========================================================
     * 5. 等待测速窗口有效
     * ======================================================== */

    if (history_count < speed_window_count)
    {
        speed_integral = 0.0f;

        speed_raw_rad_s = 0.0f;

        actual_speed_rad_s = 0.0f;

        display_speed_rad_s = 0.0f;

        speed_error_rad_s = 0.0f;

        iq_ref_output = 0.0f;

        filter_initialized = 0U;

        FOC_SetCurrentRef(0.0f, 0.0f);

        return;
    }

    /* ========================================================
     * 6. 计算机械速度
     * ======================================================== */

    speed_raw_rad_s =
        Speed_CalcWindowSpeed(
            speed_window_count
        );

    /* ========================================================
     * 7. 速度滤波
     * ======================================================== */

    Speed_FilterUpdate(speed_raw_rad_s);

    /* ========================================================
     * 8. 计算速度误差
     * ======================================================== */

    speed_error_rad_s =
        target_speed - actual_speed_rad_s;

    /* ========================================================
     * 9. 速度PI计算
     * ======================================================== */

    iq_ref_output =
        Speed_PI_Update(speed_error_rad_s);

    /* ========================================================
     * 10. 更新FOC电流参考
     * ======================================================== */

    FOC_SetCurrentRef(
        0.0f,
        iq_ref_output
    );
}


/* ============================================================
 * 16. 基础反馈接口
 * ============================================================ */

float SpeedController_GetTargetRadS(void)
{
    return target_speed_rad_s;
}


float SpeedController_GetSpeedRadS(void)
{
    return actual_speed_rad_s;
}


float SpeedController_GetRawSpeedRadS(void)
{
    return speed_raw_rad_s;
}


float SpeedController_GetDisplaySpeedRadS(void)
{
    return display_speed_rad_s;
}


float SpeedController_GetIqRef(void)
{
    return iq_ref_output;
}


float SpeedController_GetError(void)
{
    return speed_error_rad_s;
}


float SpeedController_GetIntegral(void)
{
    return speed_integral;
}


float SpeedController_GetKp(void)
{
    return speed_param.kp;
}


float SpeedController_GetKi(void)
{
    return speed_param.ki;
}


float SpeedController_GetIqLimit(void)
{
    return speed_param.iq_limit;
}


uint8_t SpeedController_GetWindowMs(void)
{
    return speed_window_count;
}


