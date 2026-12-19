/*
 * ============================================================
 * File        : speed_controller.c
 * Description : FOC Speed Controller
 * Author      : YangQingfeng
 * Copyright   : Copyright (c) 2026 清风嵌入式
 * Version     : 1.2.0
 * ============================================================
 *
 * 功能说明：
 *
 * 1. 速度闭环控制
 *    以1kHz频率执行速度PI控制，输入目标机械速度(rad/s)，
 *    输出Q轴目标电流(Iq)，实现电机转速闭环控制。
 *
 * 2. 多段PI参数调节
 *    设置24个速度参数节点，覆盖极低速至高速运行区间。
 *    根据目标速度对KP、KI、Iq限幅进行线性插值，
 *    使控制参数随目标速度平滑变化。
 *
 * 3. 动态窗口测速
 *    通过相邻机械角度增量累计计算平均速度。
 *    低速采用长窗口，提高测速分辨率；
 *    高速采用短窗口，降低速度反馈延迟。  距离 ?? 时间 = 速度
 *
 * 4. 测速窗口迟滞切换
 *    根据目标速度选择测速窗口，而非实际反馈速度，   30rads   10ms   0.01rads  50ms
 *    避免实际速度波动引起窗口及控制参数频繁变化。
 *    窗口切换时保留历史角度数据。
 *
 * 5. 动态低通滤波
 *    根据实际测速窗口自动调整滤波时间常数，
 *    兼顾低速测速稳定性与高速动态响应能力。
 *
 * 6. 独立显示滤波
 *    控制速度与显示速度分别滤波，
 *    显示滤波不参与速度闭环，避免额外控制延迟。
 *
 * 7. PI抗积分饱和
 *    采用条件积分与积分限幅机制，
 *    输出饱和时仅允许积分向解除饱和的方向变化。
 *
 * 8. 速度及电流限幅
 *    支持最大目标速度限制、分段Iq限幅及全局Iq限幅，
 *    防止速度给定及目标电流超出配置范围。
 *
 * 9. 双向速度控制
 *    支持电机正反转，正负速度共用同一套控制参数，
 *    自动处理机械角度跨圈及反馈方向匹配。
 *
 * 10. 在线参数调节
 *     支持Keil Debug实时修改速度参数表，
 *     无需重新初始化控制器即可更新控制参数。
 *
 * 11. 状态管理
 *     支持初始化、复位、启停状态处理及参数合法性检查。
 *   
 * 12. 当前速度单位是 rad/s，电流单位是 A。   rads  而不是转每秒 rpm   1 rad/s = 9.5493 rpm。
 *  弧度每秒 (rad/s) 转换为 每分钟转数 (rpm)
 * ============================================================
 */
 

#include "speed_controller.h"
#include "motor.h"
#include "foc_controller.h"
#include "foc_config.h"

#include <stdint.h>
#include <math.h>


/* ==================== 基本配置 ==================== */

/* 速度环频率：1kHz */
#define SPEED_LOOP_FREQ             1000.0f
#define SPEED_LOOP_DT               (1.0f / SPEED_LOOP_FREQ)

/* 目标速度及Iq限幅 */
#define SPEED_MAX_RAD_S             150.0f
#define SPEED_IQ_MAX_LIMIT          1.00f

/* 测速窗口：ms，当前速度环周期为1ms */
#define SPEED_MAX_WINDOW            60U
#define SPEED_DEFAULT_WINDOW        30U
#define SPEED_WINDOW_HYSTERESIS     0.75f

/* 控制滤波时间常数范围：ms */
#define SPEED_FILTER_TAU_MIN        2.0f
#define SPEED_FILTER_TAU_MAX        10.0f
#define SPEED_FILTER_TAU_RATIO      3.0f

/* 显示滤波：tau = 500ms */
#define SPEED_DISPLAY_ALPHA         0.001998f


/* ==================== 分段参数表 ==================== */

/*
 * speed     目标机械速度 rad/s
 * kp        比例系数
 * ki        积分系数
 * iq_limit  Iq及积分限幅 A
 * window_ms 测速窗口 ms
 *
 * 速度节点必须严格递增，支持Keil在线调参。
 */

volatile SpeedParam_t speed_param_table[SPEED_PARAM_COUNT] =
{
    /* speed     Kp        Ki        Iq限幅     窗口 */

    /* 极低速 */
    {  0.01f,   0.015f,   1.00f,    0.08f,    30.0f },
    {  0.02f,   0.015f,   1.00f,    0.08f,    30.0f },
    {  0.04f,   0.015f,   1.00f,    0.08f,    30.0f },
    {  0.05f,   0.015f,   1.00f,    0.08f,    30.0f },

    /* 超低速 */
    {  0.06f,   0.015f,   0.85f,    0.08f,    30.0f },
    {  0.08f,   0.015f,   0.65f,    0.08f,    30.0f },
    {  0.10f,   0.015f,   0.50f,    0.08f,    30.0f },
    {  0.15f,   0.012f,   0.40f,    0.10f,    30.0f },
    {  0.20f,   0.012f,   0.30f,    0.12f,    30.0f },

    /* 低速 */
    {  0.30f,   0.010f,   0.25f,    0.15f,    25.0f },
    {  0.50f,   0.010f,   0.20f,    0.20f,    20.0f },
    {  0.80f,   0.008f,   0.15f,    0.30f,    15.0f },
    {  1.00f,   0.00743f, 0.13571f, 0.32857f, 12.0f },

    /* 中低速 */
    {  2.00f,   0.00517f, 0.08333f, 0.43333f, 8.0f },
    {  3.00f,   0.0035f,  0.05f,    0.50f,    5.0f },
    {  5.00f,   0.0035f,  0.05f,    0.50f,    5.0f },
    {  8.00f,   0.0035f,  0.05f,    0.50f,    4.0f },
    { 10.00f,   0.0035f,  0.05f,    0.50f,    4.0f },

    /* 中速 */
    { 15.00f,   0.0035f,  0.05f,    1.50f,    3.0f },
    { 20.00f,   0.0035f,  0.05f,    1.50f,    3.0f },
    { 30.00f,   0.0035f,  0.05f,    1.50f,    3.0f },

    /* 中高速及高速 */
    { 50.00f,   0.0035f,  0.05f,    0.50f,    2.0f },
    {100.00f,   0.0035f,  0.05f,    0.50f,    2.0f },
    {150.00f,   0.0035f,  0.05f,    0.50f,    2.0f }
};


/* ==================== 内部状态 ==================== */

static SpeedParam_t speed_param;

/* 速度及控制状态 */
static volatile float target_speed_rad_s = 0.0f;
static volatile float speed_raw_rad_s = 0.0f;
static volatile float actual_speed_rad_s = 0.0f;
static volatile float display_speed_rad_s = 0.0f;
static volatile float speed_error_rad_s = 0.0f;
static volatile float iq_ref_output = 0.0f;

static float speed_integral = 0.0f;

/* 测速窗口及滤波 */
static uint8_t speed_window_count = SPEED_DEFAULT_WINDOW;
static float speed_filter_alpha = 0.0951626f;

static uint8_t filter_initialized = 0U;
static uint8_t speed_was_running = 0U;

/* 角度增量历史缓存 */
static float delta_history[SPEED_MAX_WINDOW];

static uint16_t history_index = 0U;
static uint16_t history_count = 0U;

static float last_mechanical_angle = 0.0f;
static uint8_t angle_initialized = 0U;


/* ==================== 数学函数 ==================== */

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


static float Speed_Lerp(float a, float b, float ratio)
{
    return a + (b - a) * ratio;
}


/* 机械角度跨圈处理 */
static float Speed_WrapDelta(float delta)
{
    if (delta > MOTOR_PI)
        delta -= MOTOR_TWO_PI;

    else if (delta < -MOTOR_PI)
        delta += MOTOR_TWO_PI;

    return delta;
}


/* ==================== 测速参数 ==================== */

/* 根据实际测速窗口计算控制滤波系数 */
static void Speed_UpdateFilterAlpha(void)
{
    float tau_ms;

    tau_ms = (float)speed_window_count /
             SPEED_FILTER_TAU_RATIO;

    tau_ms = Speed_Clamp(
        tau_ms,
        SPEED_FILTER_TAU_MIN,
        SPEED_FILTER_TAU_MAX
    );

    speed_filter_alpha =
        1.0f - expf(-SPEED_LOOP_DT / (tau_ms * 0.001f));
}


/* 测速窗口迟滞切换 */
static void Speed_UpdateWindow(float window_ms)
{
    uint8_t new_window;

    window_ms = Speed_Clamp(
        window_ms,
        1.0f,
        (float)SPEED_MAX_WINDOW
    );

    if (fabsf(window_ms - (float)speed_window_count)
        < SPEED_WINDOW_HYSTERESIS)
    {
        return;
    }

    new_window = (uint8_t)(window_ms + 0.5f);

    if (new_window != speed_window_count)
    {
        speed_window_count = new_window;

        Speed_UpdateFilterAlpha();
    }
}


/* 根据目标速度插值获取控制参数 */
static uint8_t Speed_UpdateParam(float target_speed)
{
    uint16_t i;
    float speed;
    float ratio;

    SpeedParam_t left;
    SpeedParam_t right;

    speed = fabsf(target_speed);

    left = speed_param_table[0];

    if (!isfinite(left.speed) || left.speed < 0.0f)
        return 0U;

    speed_param = left;

    /* 正反转共用参数，小于首节点时使用首节点 */
    if (speed > left.speed)
    {
        for (i = 1U; i < SPEED_PARAM_COUNT; i++)
        {
            right = speed_param_table[i];

            if (!isfinite(right.speed) ||
                !(right.speed > left.speed))
            {
                return 0U;
            }

            if (speed <= right.speed)
            {
                ratio = (speed - left.speed) /
                        (right.speed - left.speed);

                ratio = Speed_Clamp(ratio, 0.0f, 1.0f);

                speed_param.kp =
                    Speed_Lerp(left.kp, right.kp, ratio);

                speed_param.ki =
                    Speed_Lerp(left.ki, right.ki, ratio);

                speed_param.iq_limit =
                    Speed_Lerp(left.iq_limit,
                               right.iq_limit, ratio);

                speed_param.window_ms =
                    Speed_Lerp(left.window_ms,
                               right.window_ms, ratio);

                break;
            }

            /* 超过末节点时使用末节点 */
            speed_param = right;
            left = right;
        }
    }

    speed_param.speed = speed;

    /* 在线参数检查 */
    if (!isfinite(speed_param.kp) ||
        !isfinite(speed_param.ki) ||
        !isfinite(speed_param.iq_limit) ||
        !isfinite(speed_param.window_ms) ||
        speed_param.kp < 0.0f ||
        speed_param.ki < 0.0f)
    {
        return 0U;
    }

    speed_param.iq_limit = Speed_Clamp(
        speed_param.iq_limit,
        0.0f,
        SPEED_IQ_MAX_LIMIT
    );

    speed_param.window_ms = Speed_Clamp(
        speed_param.window_ms,
        1.0f,
        (float)SPEED_MAX_WINDOW
    );

    Speed_UpdateWindow(speed_param.window_ms);

    return 1U;
}


/* ==================== 速度估算 ==================== */

/* 保存相邻机械角度增量 */
static uint8_t Speed_PushAngle(float angle)
{
    float delta;

    if (!angle_initialized)
    {
        last_mechanical_angle = angle;
        angle_initialized = 1U;

        return 0U;
    }

    delta = Speed_WrapDelta(
        angle - last_mechanical_angle
    );

    delta *= MOTOR_PHASE_DIRECTION;

    last_mechanical_angle = angle;

    delta_history[history_index++] = delta;

    if (history_index >= SPEED_MAX_WINDOW)
        history_index = 0U;

    if (history_count < SPEED_MAX_WINDOW)
        history_count++;

    return 1U;
}


/* 窗口累计角度测速 */
static float Speed_CalcWindowSpeed(uint16_t window)
{
    uint16_t i;
    uint16_t index = history_index;

    float delta_sum = 0.0f;

    if (window == 0U || window > history_count)
        return 0.0f;

    for (i = 0U; i < window; i++)
    {
        if (index == 0U)
            index = SPEED_MAX_WINDOW;

        delta_sum += delta_history[--index];
    }

    return delta_sum /
           ((float)window * SPEED_LOOP_DT);
}


/* 控制滤波及显示滤波 */
static void Speed_FilterUpdate(float raw_speed)
{
    if (!filter_initialized)
    {
        actual_speed_rad_s = raw_speed;
        display_speed_rad_s = raw_speed;

        filter_initialized = 1U;

        return;
    }

    actual_speed_rad_s +=
        speed_filter_alpha *
        (raw_speed - actual_speed_rad_s);

    display_speed_rad_s +=
        SPEED_DISPLAY_ALPHA *
        (raw_speed - display_speed_rad_s);
}


/* ==================== 速度PI ==================== */

/* 条件积分抗饱和 */
static float Speed_PI_Update(float error)
{
    float limit = speed_param.iq_limit;
    float p = speed_param.kp * error;

    float integral_new;
    float output;

    /* 历史积分限幅 */
    speed_integral = Speed_Clamp(
        speed_integral, -limit, limit
    );

    /* 候选积分 */
    integral_new = Speed_Clamp(
        speed_integral +
        speed_param.ki * error * SPEED_LOOP_DT,
        -limit,
        limit
    );

    output = p + speed_integral;

    /* 饱和时只允许积分向解除饱和方向变化 */
    if (output >= limit)
    {
        if (integral_new < speed_integral)
            speed_integral = integral_new;
    }
    else if (output <= -limit)
    {
        if (integral_new > speed_integral)
            speed_integral = integral_new;
    }
    else
    {
        /* 未饱和时允许积分增长到输出边界 */
        speed_integral = Speed_Clamp(
            Speed_Clamp(integral_new,
                        -limit - p,
                         limit - p),
            -limit,
             limit
        );
    }

    return Speed_Clamp(
        p + speed_integral, -limit, limit
    );
}


/* ==================== 状态管理 ==================== */

/* 清空速度控制状态，不清除目标速度及参数表 */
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

    speed_window_count = SPEED_DEFAULT_WINDOW;

    Speed_UpdateFilterAlpha();
}


/* 清空状态及电流给定 */
static void Speed_ClearOutput(void)
{
    Speed_ClearState();

    FOC_SetCurrentRef(0.0f, 0.0f);
}


/* ==================== 控制接口 ==================== */

/* 初始化 */
void SpeedController_Init(void)
{
    SpeedController_Reset();
}


/* 复位 */
void SpeedController_Reset(void)
{
    target_speed_rad_s = 0.0f;
    speed_was_running = 0U;

    Speed_ClearOutput();
}


/* 设置目标机械速度：rad/s */
void SpeedController_SetTargetRadS(float speed_rad_s)
{
    if (!isfinite(speed_rad_s))
        speed_rad_s = 0.0f;

    target_speed_rad_s = Speed_Clamp(
        speed_rad_s,
        -SPEED_MAX_RAD_S,
         SPEED_MAX_RAD_S
    );
}


/* 速度环更新：1kHz */
void SpeedController_Update(void)
{
    float target_speed;
    float mechanical_angle;

    /* 停止状态 */
    if (!Motor_IsRunning())
    {
        if (speed_was_running)
        {
            Speed_ClearState();
            speed_was_running = 0U;
        }

        FOC_SetCurrentRef(0.0f, 0.0f);

        return;
    }

    speed_was_running = 1U;

    target_speed = target_speed_rad_s;
    mechanical_angle = Motor_GetMechanicalAngle();

    /* 目标及角度检查 */
    if (!isfinite(target_speed) ||
        !isfinite(mechanical_angle) ||
        mechanical_angle < 0.0f ||
        mechanical_angle >= MOTOR_TWO_PI)
    {
        Speed_ClearOutput();
        return;
    }

    /* 防止在线修改目标变量时绕过限幅 */
    target_speed = Speed_Clamp(
        target_speed,
        -SPEED_MAX_RAD_S,
         SPEED_MAX_RAD_S
    );

    /* 更新分段参数 */
    if (!Speed_UpdateParam(target_speed))
    {
        Speed_ClearOutput();
        return;
    }

    /* 保存角度增量 */
    if (!Speed_PushAngle(mechanical_angle))
    {
        FOC_SetCurrentRef(0.0f, 0.0f);
        return;
    }

    /* 等待完整测速窗口 */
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

    /* 窗口测速及滤波 */
    speed_raw_rad_s =
        Speed_CalcWindowSpeed(speed_window_count);

    Speed_FilterUpdate(speed_raw_rad_s);

    /* 速度PI */
    speed_error_rad_s =
        target_speed - actual_speed_rad_s;

    iq_ref_output =
        Speed_PI_Update(speed_error_rad_s);

    /* 更新FOC电流给定 */
    FOC_SetCurrentRef(0.0f, iq_ref_output);
}


/* ==================== 反馈接口 ==================== */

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
