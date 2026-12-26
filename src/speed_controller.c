/*
 * ============================================================
 * File        : speed_controller.c
 * Description : FOC Speed Controller
 * Author      : YangQingfeng
 * Copyright   : Copyright (c) 2026 清风嵌入式
 * Version     : 1.4.0
 * ============================================================
 *
 * 功能说明：
 * 1. 1kHz速度PI，目标速度单位rad/s，输出Iq单位A。
 * 2. 按目标速度插值Kp、Ki、Iq限幅及基础测速窗口。
 * 3. 共用60点角度历史，独立10ms快速测速判断运动快慢。
 * 4. 快速运动时立即缩短窗口；运动减慢后延时恢复。
 * 5. 窗口切换保留历史数据、PI积分及滤波状态。
 * 6. 自适应控制低通滤波、独立显示滤波、条件积分抗饱和。
 * 7. 支持正反转、跨圈处理、在线调参及速度/电流限幅。
 * 8. 支持位置模式零速闭环及独立Iq限幅。
 * ============================================================
 */

#include "speed_controller.h"
#include "motor.h"
#include "foc_controller.h"
#include "foc_config.h"

#include <stdint.h>
#include <math.h>
#include "qdebug.h"

/* ==================== 基本配置 ==================== */

/* 速度环频率：1kHz */
#define SPEED_LOOP_FREQ 1000.0f
#define SPEED_LOOP_DT (1.0f / SPEED_LOOP_FREQ)

/* 目标速度及Iq限幅 */
#define SPEED_MAX_RAD_S 150.0f
#define SPEED_IQ_MAX_LIMIT 2.00f

/* 位置模式独立Iq限幅：A */
#define SPEED_POSITION_IQ_LIMIT 0.80f

/* 测速窗口：ms，当前速度环周期为1ms */
#define SPEED_MAX_WINDOW 60U
#define SPEED_DEFAULT_WINDOW 30U
#define SPEED_WINDOW_HYSTERESIS 0.75f

/* 自适应测速：1kHz下每个采样点对应1ms */
#define SPEED_FAST_WINDOW          10U
#define SPEED_WINDOW_RECOVER_TICKS 50U

/* 快速测速的运动幅值阈值（rad/s），与目标方向无关 */
/* ============================================================
 * 自适应测速窗口切换阈值
 *
 * 单位：rad/s，使用10ms快速运动幅值进行判断。
 *
 * >= 6.00：候选窗口为2ms，适用于剧烈运动。
 * >= 0.60：候选窗口为5ms，适用于明显扰动。
 * >= 0.06：候选窗口为10ms，适用于轻微扰动。
 * <  0.06：候选窗口为60ms，不额外缩短基础窗口。
 *
 * 仅当运动幅值达到目标速度绝对值的指定倍率时生效。
 * 窗口越短，反馈越快，但测速量化误差越明显。
 * ============================================================ */
 
#define SPEED_FAST_THRESHOLD_10MS  0.06f
#define SPEED_FAST_THRESHOLD_5MS   0.60f
#define SPEED_FAST_THRESHOLD_2MS   6.00f

/* 明显超出目标速度才缩短，正常匀速沿用已整定的窗口 */
#define SPEED_FAST_OVERSPEED_RATIO 1.50f

/* 控制滤波时间常数范围：ms */
#define SPEED_FILTER_TAU_MIN 2.0f
#define SPEED_FILTER_TAU_MAX 10.0f
#define SPEED_FILTER_TAU_RATIO 3.0f

/* 显示滤波时间常数：ms */
#define SPEED_DISPLAY_TAU_MS 100.0f

/* 显示滤波系数，由 tau 自动计算 */
#define SPEED_DISPLAY_ALPHA \
    (1.0f - expf(-SPEED_LOOP_DT / (SPEED_DISPLAY_TAU_MS * 0.001f)))


/* 零速停止阈值 */
#define SPEED_ZERO_THRESHOLD 0.009f


/* ==================== 分段参数表 ==================== */

//我们现在的新思路  根据当前速度自己选择测速窗口 而不是目标速度固定测速

//极低速不抖

//有文献参考 他想的和我想的一样了。


/*
 * speed     目标机械速度 rad/s
 * kp        比例系数
 * ki        积分系数
 * iq_limit  Iq及积分限幅 A
 * window_ms 基础测速窗口 ms（自适应只能缩短）
 *
 * 速度节点必须严格递增，支持Keil在线调参。
 */

volatile SpeedParam_t speed_param_table[SPEED_PARAM_COUNT] =
    {
        /* speed     Kp        Ki        Iq限幅     窗口 */

         /* 极低速 */
        {0.01f, 0.020f, 0.80f, 1.00f, 60.0f},     // √
        {0.02f, 0.015f, 1.00f, 1.00f, 60.0f},     // √
        {0.04f, 0.012f, 1.20f, 1.00f, 60.0f},     // √
        {0.05f, 0.010f, 1.50f, 1.00f, 60.0f},     // √
                                                
				
        /* 超低速 */
        {0.06f, 0.010f, 1.50f, 0.80f, 40.0f},
        {0.08f, 0.010f, 1.50f, 0.80f, 40.0f},
        {0.10f, 0.010f, 1.50f, 0.80f, 35.0f},
        {0.15f, 0.010f, 1.30f, 0.80f, 30.0f},
        {0.20f, 0.010f, 1.30f, 0.80f, 30.0f},

        /* 低速 */
        {0.30f, 0.010f, 1.20f, 0.80f, 25.0f},
        {0.50f, 0.010f, 1.20f, 0.80f, 20.0f},
        {0.80f, 0.010f, 1.00f, 0.80f, 15.0f},
        {1.00f, 0.020f, 0.85f, 0.80f, 12.0f},

        /* 中低速 */
        {2.00f, 0.020f, 0.60f, 0.80f,  8.0f},   // √
        {3.00f, 0.015f, 0.60f, 0.80f, 6.0f},   // √
        {5.00f, 0.015f, 0.50f, 0.80f, 6.0f},   // √
        {8.00f, 0.010f, 0.50f, 0.80f, 5.0f},   // √
        {10.00f,0.010f, 0.50f, 0.80f, 4.0f},   // √


        /* 中速 */
        {15.00f, 0.0035f, 0.05f, 1.50f, 3.0f},
        {20.00f, 0.0035f, 0.05f, 1.50f, 3.0f},
        {30.00f, 0.0035f, 0.05f, 1.50f, 3.0f},

        /* 中高速及高速 */
        {50.00f, 0.0035f, 0.05f, 0.50f, 2.0f},
        {100.00f, 0.0035f, 0.05f, 0.50f, 2.0f},
        {150.00f, 0.0035f, 0.05f, 0.50f, 2.0f}};

/* ==================== 内部状态 ==================== */

static SpeedParam_t speed_param;

/* 0：速度模式；1：位置模式（零速保持） */
static volatile uint8_t speed_position_mode = 0U;

/* 速度及控制状态 */
static volatile float target_speed_rad_s = 0.0f;
static volatile float speed_raw_rad_s = 0.0f;
static volatile float actual_speed_rad_s = 0.0f;
static volatile float display_speed_rad_s = 0.0f;
static volatile float speed_error_rad_s = 0.0f;
static volatile float iq_ref_output = 0.0f;

static float speed_integral = 0.0f;

/* 测速窗口及滤波 */
static uint8_t speed_base_window_count = SPEED_DEFAULT_WINDOW;
static uint8_t speed_adaptive_window_count = SPEED_MAX_WINDOW;
static uint8_t speed_window_count = SPEED_DEFAULT_WINDOW;
static uint16_t speed_window_recover_count = 0U;

/* 快速运动幅值：仅用于选择窗口，不参与PI */
static volatile float speed_fast_rad_s = 0.0f;

/* Keil在线开关：1自适应，0仅使用原分段表窗口 */
static volatile uint8_t speed_adaptive_enabled = 1U;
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
        SPEED_FILTER_TAU_MAX);

    speed_filter_alpha =
        1.0f - expf(-SPEED_LOOP_DT / (tau_ms * 0.001f));
}

/* 基础窗口迟滞：仅由目标速度决定 */
static void Speed_UpdateBaseWindow(float window_ms)
{
    window_ms = Speed_Clamp(
        window_ms, 1.0f, (float)SPEED_MAX_WINDOW);

    if (fabsf(window_ms - (float)speed_base_window_count) >=
        SPEED_WINDOW_HYSTERESIS)
    {
        speed_base_window_count = (uint8_t)(window_ms + 0.5f);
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
        SPEED_IQ_MAX_LIMIT);

    /* 位置模式额外限幅，普通速度模式保持原参数 */
    if (speed_position_mode)
    {
        speed_param.iq_limit = Speed_Clamp(
            speed_param.iq_limit,
            0.0f,
            SPEED_POSITION_IQ_LIMIT);
    }

    speed_param.window_ms = Speed_Clamp(
        speed_param.window_ms,
        1.0f,
        (float)SPEED_MAX_WINDOW);

    Speed_UpdateBaseWindow(speed_param.window_ms);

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
        angle - last_mechanical_angle);

    delta *= MOTOR_PHASE_DIRECTION;

    last_mechanical_angle = angle;

    delta_history[history_index++] = delta;

    if (history_index >= SPEED_MAX_WINDOW)
        history_index = 0U;

    if (history_count < SPEED_MAX_WINDOW)
        history_count++;

    return 1U;
}

/* 共用角度缓存：绝对值模式用于判断运动幅值 */
static float Speed_CalcWindowAverage(uint16_t window, uint8_t absolute)
{
    uint16_t i;
    uint16_t index = history_index;
    float delta;
    float delta_sum = 0.0f;

    if (window == 0U || window > history_count)
        return 0.0f;

    for (i = 0U; i < window; i++)
    {
        if (index == 0U)
            index = SPEED_MAX_WINDOW;

        delta = delta_history[--index];
        delta_sum += absolute ? fabsf(delta) : delta;
    }

    return delta_sum / ((float)window * SPEED_LOOP_DT);
}

/* 正式测速保留正负方向，供速度PI使用 */
static float Speed_CalcWindowSpeed(uint16_t window)
{
    return Speed_CalcWindowAverage(window, 0U);
}

/* 独立10ms快速测速，仅决定实际使用的窗口 */
static void Speed_UpdateAdaptiveWindow(void)
{
    uint8_t candidate = SPEED_MAX_WINDOW;
    uint8_t new_window;

    if (history_count >= SPEED_FAST_WINDOW)
    {
        /* 累计绝对角度增量，避免正反转时相互抵消 */
        speed_fast_rad_s =
            Speed_CalcWindowAverage(SPEED_FAST_WINDOW, 1U);
    }
    else
    {
        speed_fast_rad_s = 0.0f;
    }

    if (!speed_adaptive_enabled)
    {
        speed_adaptive_window_count = SPEED_MAX_WINDOW;
        speed_window_recover_count = 0U;
    }
    else if (history_count >= SPEED_FAST_WINDOW)
    {
        /* 目标仍决定基础窗口，明显超速时才额外缩短 */
        if (speed_fast_rad_s >=
            speed_param.speed * SPEED_FAST_OVERSPEED_RATIO)
        {
            if (speed_fast_rad_s >= SPEED_FAST_THRESHOLD_2MS)
                candidate = 2U;
            else if (speed_fast_rad_s >= SPEED_FAST_THRESHOLD_5MS)
                candidate = 5U;
            else if (speed_fast_rad_s >= SPEED_FAST_THRESHOLD_10MS)
                candidate = 10U;
        }

        if (candidate < speed_adaptive_window_count)
        {
            /* 运动加快：立即缩短，不等待 */
            speed_adaptive_window_count = candidate;
            speed_window_recover_count = 0U;
        }
        else if (candidate > speed_adaptive_window_count)
        {
            /* 运动减慢：连续50ms后才允许扩大窗口 */
            if (++speed_window_recover_count >=
                SPEED_WINDOW_RECOVER_TICKS)
            {
                speed_adaptive_window_count = candidate;
                speed_window_recover_count = 0U;
            }
        }
        else
        {
            speed_window_recover_count = 0U;
        }
    }

    /* 实际窗口 = min(基础窗口, 自适应窗口上限) */
    new_window = speed_base_window_count;
    if (speed_adaptive_window_count < new_window)
        new_window = speed_adaptive_window_count;

    /*
     * 已运行但较长窗口的历史数据尚未攒满：
     * 继续使用原有效窗口，避免清积分或Iq突然归零。
     */
    if (filter_initialized && new_window > history_count)
        return;

    if (new_window != speed_window_count)
    {
        speed_window_count = new_window;

        /* 只更新滤波系数，不复位滤波和PI积分 */
        Speed_UpdateFilterAlpha();
    }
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

/* 条件积分抗饱和（保持原PI算法） */
static float Speed_PI_Update(float error)
{
    float limit = speed_param.iq_limit;
    float p = speed_param.kp * error;

    float integral_new;
    float output;

    /* 历史积分限幅 */
    speed_integral = Speed_Clamp(
        speed_integral,
        -limit,
        limit
    );


    /* 候选积分 */
    integral_new = Speed_Clamp(
        speed_integral +
        speed_param.ki * error * SPEED_LOOP_DT,
        -limit,
        limit
    );

    output = p + speed_integral;

    /* 正向饱和 */
    if (output >= limit)
    {
        if (integral_new < speed_integral)
            speed_integral = integral_new;
    }
    /* 负向饱和 */
    else if (output <= -limit)
    {
        if (integral_new > speed_integral)
            speed_integral = integral_new;
    }
    /* 正常积分 */
    else
    {
        speed_integral = Speed_Clamp(
            Speed_Clamp(
                integral_new,
                -limit - p,
                limit - p
            ),
            -limit,
            limit
        );
    }

    return Speed_Clamp(
        p + speed_integral,
        -limit,
        limit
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

    speed_base_window_count = SPEED_DEFAULT_WINDOW;
    speed_adaptive_window_count = SPEED_MAX_WINDOW;
    speed_window_count = SPEED_DEFAULT_WINDOW;
    speed_window_recover_count = 0U;
    speed_fast_rad_s = 0.0f;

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
    speed_position_mode = 0U;
    SpeedController_Reset();
}

/* 复位 */
void SpeedController_Reset(void)
{
    target_speed_rad_s = 0.0f;
    speed_was_running = 0U;

    Speed_ClearOutput();
}

/* 设置位置模式，停止状态下调用；Reset不改变模式 */
void SpeedController_SetPositionMode(uint8_t enable)
{
    speed_position_mode = enable ? 1U : 0U;
}

/* 设置目标机械速度：rad/s */
void SpeedController_SetTargetRadS(float speed_rad_s)
{
    if (!isfinite(speed_rad_s))
        speed_rad_s = 0.0f;

    target_speed_rad_s = Speed_Clamp(
        speed_rad_s,
        -SPEED_MAX_RAD_S,
        SPEED_MAX_RAD_S);
}

float gt_iq = 0.0f;
float gt_id = 0.0f;

/* 速度环更新：1kHz */
void SpeedController_Update(void)
{
    float target_speed;
    float mechanical_angle;

    const FOC_State_t *foc;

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
        SPEED_MAX_RAD_S);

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

    /* 更新自适应窗口：必须先保存本周期的角度增量 */
    Speed_UpdateAdaptiveWindow();

    /* 首次启动等待完整测速窗口 */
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

    /* =====================================================
     * 零速停止模式
     * 普通速度模式接近0时清除PI输出；位置模式继续闭环
     * ===================================================== */
    if (!speed_position_mode &&
        fabsf(target_speed) <= SPEED_ZERO_THRESHOLD)
    {
        speed_integral = 0.0f;
        speed_error_rad_s = 0.0f;
        iq_ref_output = 0.0f;
        FOC_SetCurrentRef(0.0f, 0.0f);
    }

    /* 位置模式固定Id为0；普通速度模式保持原调试给定 */
    FOC_SetCurrentRef(
        0,
        iq_ref_output);

    foc = FOC_GetState();


    qdebug_update2(SpeedController_GetTargetRadS(),
                   SpeedController_GetSpeedRadS(),
                   SpeedController_GetDisplaySpeedRadS(),
                   foc->iq_ref,
                   Motor_GetMechanicalAngle(),
                   foc->i_dq.q,

                   foc->v_dq.d,
                   foc->v_dq.q);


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

