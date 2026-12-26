/*
 * ============================================================
 * File        : motor_openloop.c
 * Description : Motor open-loop control implementation
 * Author      : YangQingfeng
 * Copyright   : Copyright (c) 2026 清风嵌入式
 * License     : MIT
 * Version     : 1.1.0
 *
 * Features:
 * 1. Open-loop SPWM
 * 2. Open-loop V/F + SVPWM
 * 3. Runtime parameter adjustment
 * ============================================================
 */

#include "motor_openloop.h"
#include "motor_port.h"
#include "motor.h"
#include "foc_config.h"
#include "foc_math.h"

#include <stdint.h>
#include <math.h>

#include "qdebug.h"
#include "speed_controller.h"
/* ============================================================
 * 开环控制常量
 *
 * 与FOC电流环共用控制周期
 * 以下为算法常量，不需要在线修改
 * ============================================================ */

#define OPENLOOP_DT             FOC_CURRENT_LOOP_DT

/* 32bit相位累加器完整周期 */
#define OPENLOOP_PHASE_SCALE    4294967296.0f

/* 三相相位差：120度 */
#define OPENLOOP_PHASE_120      (MOTOR_TWO_PI / 3.0f)


/* ============================================================
 * 开环公共可调参数
 *
 * 支持函数接口修改及Keil Debug调试
 * ============================================================ */

/* 目标机械角速度：rad/s */
static volatile float target_speed_rad_s = 20.0f;

/* 最大允许电频率：Hz */
static volatile float openloop_max_freq = 200.0f;


/* ============================================================
 * SPWM可调参数
 * ============================================================ */

/*
 * 正弦占空比幅值
 *
 * 范围：0.0 ~ 0.5
 * 0.35对应占空比范围15% ~ 85%
 */
static volatile float spwm_amplitude = 0.35f;

/* 电频率加减速斜率：Hz/s */
static volatile float spwm_accel = 10.0f;


/* ============================================================
 * V/F + SVPWM可调参数
 *
 * 所有电压参数均为归一化调制度
 * 并非实际电压V
 * ============================================================ */

/* 最大调制幅值 */
static volatile float vf_max_voltage = 0.25f;

/* 最小调制幅值 */
static volatile float vf_min_voltage = 0.005f;

/* V/F基础斜率：归一化调制度/Hz */
static volatile float vf_gain = 0.008f;

/* 基础电压补偿 */
static volatile float vf_boost = 0.030f;

/* 零频附近的低速电压补偿 */
static volatile float vf_low_boost = 0.100f;

/* 额外低频补偿退出频率：Hz */
static volatile float vf_boost_end_freq = 10.0f;

/* 电频率加减速斜率：Hz/s */
static volatile float vf_accel = 4.0f;

/* 开环预定位电压 */
static volatile float vf_align_voltage = 0.030f;

/* 开环预定位时间：ms */
static volatile uint32_t vf_align_time_ms = 300U;


/* ============================================================
 * 开环内部运行状态
 * ============================================================ */

/* 当前输出电频率：Hz */
static volatile float electrical_frequency = 0.0f;

/* 32bit电角度相位累加器 */
static uint32_t phase_accumulator = 0U;

/* 预定位计数 */
static uint32_t align_count = 0U;

/* 本次启动需要的预定位周期数 */
static uint32_t align_ticks = 0U;


/* ============================================================
 * 内部辅助函数
 * ============================================================ */

/**
 * @brief 浮点数限幅
 */
static float OpenLoop_Clamp(float value,
                            float min_value,
                            float max_value)
{
    if (value < min_value)
    {
        return min_value;
    }

    if (value > max_value)
    {
        return max_value;
    }

    return value;
}


/**
 * @brief 获取目标电频率
 *
 * fe = wm * pole_pairs / 2PI
 *
 * 当前仅支持正转
 *
 * @return 电频率 Hz
 */
static float OpenLoop_GetTargetFreq(void)
{
    float frequency;

    frequency = target_speed_rad_s *
                ((float)MOTOR_POLE_PAIRS / MOTOR_TWO_PI);

    return OpenLoop_Clamp(
        frequency,
        0.0f,
        openloop_max_freq
    );
}


/**
 * @brief 更新电频率加减速斜坡
 *
 * @param target 目标电频率 Hz
 * @param accel  电频率加减速斜率 Hz/s
 */
static void OpenLoop_UpdateFrequency(float target,
                                     float accel)
{
    float step;
    float error;

    /* 根据实际控制周期计算步进 */
    step = accel * OPENLOOP_DT;

    error = target - electrical_frequency;

    electrical_frequency += OpenLoop_Clamp(
        error,
        -step,
        step
    );
}


/**
 * @brief 更新32bit相位累加器
 *
 * 利用uint32_t自然溢出实现角度循环
 *
 * @return 当前电角度 rad
 */
static float OpenLoop_UpdateAngle(void)
{
    uint32_t phase_step;

    phase_step = (uint32_t)(
        electrical_frequency *
        OPENLOOP_PHASE_SCALE *
        OPENLOOP_DT
    );

    phase_accumulator += phase_step;

    return (float)phase_accumulator *
           (MOTOR_TWO_PI / OPENLOOP_PHASE_SCALE);
}


/**
 * @brief 计算V/F归一化电压
 *
 * @param frequency 电频率 Hz
 *
 * @return 归一化调制度
 */
static float OpenLoop_CalcVFVoltage(float frequency)
{
    float ratio;
    float boost;
    float voltage;

    /* 低频补偿比例 */
    ratio = OpenLoop_Clamp(
        1.0f - frequency / vf_boost_end_freq,
        0.0f,
        1.0f
    );

    /* 低频电压补偿 */
    boost = vf_boost +
            (vf_low_boost - vf_boost) * ratio;

    /* V/F基础电压 + 低频补偿 */
    voltage = vf_gain * frequency + boost;

    return OpenLoop_Clamp(
        voltage,
        vf_min_voltage,
        vf_max_voltage
    );
}


/* ============================================================
 * 开环控制管理
 * ============================================================ */

/**
 * @brief 复位开环运行状态
 *
 * @note 不修改任何用户配置参数
 *       重新启动或切换控制方式前调用
 *       调用时必须停止开环更新任务
 */
void MotorOpenLoop_Reset(void)
{
    electrical_frequency = 0.0f;
    phase_accumulator = 0U;
    align_count = 0U;

    /* 根据预定位时间计算控制周期数 */
    align_ticks = (uint32_t)ceilf(
        (float)vf_align_time_ms *
        FOC_CURRENT_LOOP_FREQ /
        1000.0f
    );
}


/**
 * @brief 初始化开环控制模块
 *
 * @note 参数默认值由顶部静态变量提供
 *       初始化仅复位运行状态，不覆盖用户配置
 */
void MotorOpenLoop_Init(void)
{
    MotorOpenLoop_Reset();
}


/* ============================================================
 * 公共参数设置接口
 * ============================================================ */

/**
 * @brief 设置目标机械角速度
 *
 * @param speed_rad_s 机械角速度 rad/s
 *
 * @note 当前仅支持正转
 *       支持运行时修改
 */
void MotorOpenLoop_SetTargetRadS(float speed_rad_s)
{
    float max_speed;

    if (!isfinite(speed_rad_s) ||
        speed_rad_s < 0.0f)
    {
        speed_rad_s = 0.0f;
    }

    max_speed = openloop_max_freq *
                MOTOR_TWO_PI /
                (float)MOTOR_POLE_PAIRS;

    target_speed_rad_s = OpenLoop_Clamp(
        speed_rad_s,
        0.0f,
        max_speed
    );
}


/**
 * @brief 设置最大允许电频率
 *
 * @param frequency 电频率 Hz
 *
 * @return 1：设置成功
 *         0：参数无效
 *
 * @note 降低最大频率后，输出按斜坡减速
 */
uint8_t MotorOpenLoop_SetMaxFrequency(float frequency)
{
    /*
     * 软件限制：
     * 每个电周期至少包含10个控制周期
     */
    if (!(frequency > 0.0f) ||
        frequency > FOC_CURRENT_LOOP_FREQ * 0.1f)
    {
        return 0U;
    }

    openloop_max_freq = frequency;

    return 1U;
}


/* ============================================================
 * SPWM参数设置接口
 * ============================================================ */

/**
 * @brief 设置SPWM正弦占空比幅值
 *
 * @param amplitude 范围0.0 ~ 0.5
 *
 * @return 1：设置成功
 *         0：参数无效
 */
uint8_t MotorOpenLoop_SetSPWMAmplitude(float amplitude)
{
    if (!(amplitude >= 0.0f && amplitude <= 0.5f))
    {
        return 0U;
    }

    spwm_amplitude = amplitude;

    return 1U;
}


/**
 * @brief 设置SPWM电频率加减速斜率
 *
 * @param accel 单位Hz/s，必须大于0
 *
 * @return 1：设置成功
 *         0：参数无效
 */
uint8_t MotorOpenLoop_SetSPWMAccel(float accel)
{
    if (!isfinite(accel) || accel <= 0.0f)
    {
        return 0U;
    }

    spwm_accel = accel;

    return 1U;
}


/* ============================================================
 * V/F参数设置接口
 * ============================================================ */

/**
 * @brief 设置V/F归一化电压限幅
 *
 * @param min_voltage 最小幅值
 * @param max_voltage 最大幅值
 *
 * @return 1：设置成功
 *         0：参数无效
 *
 * @note 多参数更新，建议停止控制后调用
 */
uint8_t MotorOpenLoop_SetVFLimit(float min_voltage,
                                 float max_voltage)
{
    if (!(min_voltage >= 0.0f &&
          max_voltage >= min_voltage &&
          max_voltage <= 0.5f))
    {
        return 0U;
    }

    vf_min_voltage = min_voltage;
    vf_max_voltage = max_voltage;

    return 1U;
}


/**
 * @brief 设置V/F基础斜率
 *
 * @param gain 归一化调制度/Hz
 *
 * @return 1：设置成功
 *         0：参数无效
 */
uint8_t MotorOpenLoop_SetVFGain(float gain)
{
    if (!isfinite(gain) || gain < 0.0f)
    {
        return 0U;
    }

    vf_gain = gain;

    return 1U;
}


/**
 * @brief 设置V/F低频电压补偿参数
 *
 * @param boost          基础电压补偿
 * @param low_boost      零频附近的低速补偿
 * @param boost_end_freq 额外补偿退出频率 Hz
 *
 * @return 1：设置成功
 *         0：参数无效
 *
 * @note 多参数更新，建议停止控制后调用
 */
uint8_t MotorOpenLoop_SetVFBoost(float boost,
                                 float low_boost,
                                 float boost_end_freq)
{
    if (!(boost >= 0.0f && boost <= 0.5f) ||
        !(low_boost >= boost && low_boost <= 0.5f) ||
        !isfinite(boost_end_freq) ||
        boost_end_freq <= 0.0f)
    {
        return 0U;
    }

    vf_boost = boost;
    vf_low_boost = low_boost;
    vf_boost_end_freq = boost_end_freq;

    return 1U;
}


/**
 * @brief 设置V/F电频率加减速斜率
 *
 * @param accel 单位Hz/s，必须大于0
 *
 * @return 1：设置成功
 *         0：参数无效
 */
uint8_t MotorOpenLoop_SetVFAccel(float accel)
{
    if (!isfinite(accel) || accel <= 0.0f)
    {
        return 0U;
    }

    vf_accel = accel;

    return 1U;
}


/**
 * @brief 设置V/F预定位参数
 *
 * @param voltage 归一化定位电压
 * @param time_ms 预定位时间 ms
 *
 * @return 1：设置成功
 *         0：参数无效
 *
 * @note 停止控制后设置
 *       重新Reset或Init后生效
 *       时间设置为0可跳过预定位
 */
uint8_t MotorOpenLoop_SetVFAlign(float voltage,
                                 uint32_t time_ms)
{
    if (!(voltage >= 0.0f && voltage <= 0.5f) ||
        time_ms > 60000U)
    {
        return 0U;
    }

    vf_align_voltage = voltage;
    vf_align_time_ms = time_ms;

    return 1U;
}


/* ============================================================
 * 开环SPWM控制
 *
 * 固定调制幅值
 * 电频率斜坡启动
 *
 * 调用频率：FOC_CURRENT_LOOP_FREQ
 * ============================================================ */

/**
 * @brief 执行一次开环SPWM控制
 */
void MotorOpenLoop_UpdateSPWM(void)
{
    float theta;
    float amplitude;

    float duty_u;
    float duty_v;
    float duty_w;

    if (!Motor_IsRunning())
    {
        return;
    }

    /* 更新电频率 */
    OpenLoop_UpdateFrequency(
        OpenLoop_GetTargetFreq(),
        spwm_accel
    );

    /* 更新电角度 */
    theta = OpenLoop_UpdateAngle();

    /* 获取本周期调制幅值 */
    amplitude = spwm_amplitude;

    /* 三相正弦PWM */
    duty_u = 0.5f +
             amplitude * sinf(theta);

    duty_v = 0.5f +
             amplitude *
             sinf(theta - OPENLOOP_PHASE_120);

    duty_w = 0.5f +
             amplitude *
             sinf(theta + OPENLOOP_PHASE_120);

    /* 输出三相PWM */
    MotorPort_SetPWM(duty_u, duty_v, duty_w);
}


/* ============================================================
 * 开环V/F + SVPWM控制
 *
 * 1. 固定磁场预定位
 * 2. 电频率斜坡启动
 * 3. V/F电压计算
 * 4. SVPWM调制
 *
 * 调用频率：FOC_CURRENT_LOOP_FREQ
 * ============================================================ */

/**
 * @brief 执行一次开环V/F + SVPWM控制
 */
void MotorOpenLoop_UpdateSVPWM(void)
{
    float theta;
    float voltage;

    float v_alpha;
    float v_beta;

    float duty_u;
    float duty_v;
    float duty_w;
	
	    float iu;
    float iv;
    float iw;
	
	

    if (!Motor_IsRunning())
    {
        return;
    }

    /* 固定磁场预定位 */
    if (align_count < align_ticks)
    {
        align_count++;

        theta = 0.0f;
        voltage = vf_align_voltage;
    }
    else
    {
        /* 更新电频率 */
        OpenLoop_UpdateFrequency(
            OpenLoop_GetTargetFreq(),
            vf_accel
        );

        /* 更新电角度 */
        theta = OpenLoop_UpdateAngle();

        /* 计算V/F调制幅值 */
        voltage = OpenLoop_CalcVFVoltage(
            electrical_frequency
        );
    }

    /* 生成旋转电压矢量 */
    v_alpha = voltage * cosf(theta);
    v_beta  = voltage * sinf(theta);

    /* SVPWM调制 */
    SVPWM_Calc(
        v_alpha,
        v_beta,
        &duty_u,
        &duty_v,
        &duty_w
    );

    /* 输出三相PWM */
    MotorPort_SetPWM(duty_u, duty_v, duty_w);
		
		    /* 获取三相电流 */
    MotorPort_GetCurrents(&iu, &iv, &iw);
		
		qdebug_update1(iu,iv,iw,duty_u,duty_v,duty_w);
		
		
		qdebug_update2(SpeedController_GetTargetRadS(),SpeedController_GetSpeedRadS(),SpeedController_GetRawSpeedRadS(),SpeedController_GetDisplaySpeedRadS(),
		Motor_GetMechanicalAngle(),Motor_GetElectricalAngle(),iu,iv);
		
		
		
		
		
}


/* ============================================================
 * 开环状态获取接口
 * ============================================================ */

/**
 * @brief 获取限幅后的目标机械角速度
 *
 * @return rad/s
 */
float MotorOpenLoop_GetTargetRadS(void)
{
    return OpenLoop_GetTargetFreq() *
           MOTOR_TWO_PI /
           (float)MOTOR_POLE_PAIRS;
}


/**
 * @brief 获取当前输出电频率
 *
 * @return Hz
 */
float MotorOpenLoop_GetFrequency(void)
{
    return electrical_frequency;
}


/**
 * @brief 获取理论同步机械角速度
 *
 * @note 并非编码器实测速度
 *
 * @return rad/s
 */
float MotorOpenLoop_GetSpeedRadS(void)
{
    return electrical_frequency *
           MOTOR_TWO_PI /
           (float)MOTOR_POLE_PAIRS;
}


/* ============================================================
 * 常用参数获取接口
 * ============================================================ */

float MotorOpenLoop_GetMaxFrequency(void)
{
    return openloop_max_freq;
}


float MotorOpenLoop_GetSPWMAmplitude(void)
{
    return spwm_amplitude;
}


float MotorOpenLoop_GetSPWMAccel(void)
{
    return spwm_accel;
}


float MotorOpenLoop_GetVFGain(void)
{
    return vf_gain;
}


float MotorOpenLoop_GetVFAccel(void)
{
    return vf_accel;
}

