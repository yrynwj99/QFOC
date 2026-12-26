/*
 * ============================================================
 * File        : motor.c
 * Description : Motor control implementation
 * Author      : YangQingfeng
 * Copyright   : Copyright (c) 2026 清风嵌入式
 * License     : MIT
 * Version     : 1.2.0
 * ============================================================
 */

#include "motor.h"
#include "motor_port.h"
#include "foc_config.h"
#include "foc_math.h"
#include "foc_controller.h"
#include "speed_controller.h"
#include <stdint.h>



/* ============================================================
 * 参数配置
 * ============================================================ */

/* 等待编码器新数据的最大时间 ms */
#define MOTOR_ENCODER_READY_TIMEOUT_MS    20U

/* 释放定位电压后的等待时间 ms */
#define MOTOR_ALIGN_RELEASE_TIME_MS       100U


/* ============================================================
 * 电机运行状态
 * ============================================================ */

/* 电机运行标志 */
static volatile uint8_t motor_running = 0U;

/* PWM硬件启动标志 */
static uint8_t motor_pwm_started = 0U;

/* 编码器零点对齐标志 */
static volatile uint8_t motor_aligned = 0U;

/* 编码器反馈有效标志 */
static volatile uint8_t feedback_valid = 0U;


/* ============================================================
 * 电机角度状态
 * ============================================================ */

/* 机械角度 rad：编码器原生坐标 */
static volatile float mechanical_angle = 0.0f;

/* 电角度 rad：完成零点及方向校准 */
static volatile float electrical_angle = 0.0f;

/* 电角度零点对应的机械角度 rad */
static volatile float electrical_zero = 0.0f;


/* ============================================================
 * 内部辅助函数
 * ============================================================ */

/**
 * @brief 角度归一化至 [0, 2PI)
 */
static float Motor_WrapAngle(float angle)
{
    while (angle >= MOTOR_TWO_PI)
    {
        angle -= MOTOR_TWO_PI;
    }

    while (angle < 0.0f)
    {
        angle += MOTOR_TWO_PI;
    }

    return angle;
}


/**
 * @brief 等待有效的编码器反馈
 *
 * @param timeout_ms 超时时间 ms
 *
 * @return 1：反馈有效
 *         0：等待超时
 */
static uint8_t Motor_WaitForFeedback(uint32_t timeout_ms)
{
    uint32_t elapsed_ms = 0U;

    while (!feedback_valid)
    {
        if (elapsed_ms >= timeout_ms)
        {
            return 0U;
        }

        MotorPort_DelayMs(1U);

        elapsed_ms++;
    }

    return 1U;
}


/* ============================================================
 * 电机管理
 * ============================================================ */

/**
 * @brief 初始化电机控制模块
 */
void Motor_Init(void)
{
    /* 复位运行状态 */
    motor_running = 0U;
    motor_pwm_started = 0U;
    motor_aligned = 0U;
    feedback_valid = 0U;

    /* 复位角度状态 */
    mechanical_angle = 0.0f;
    electrical_angle = 0.0f;
    electrical_zero = 0.0f;

    /* 初始化FOC控制器 */
    FOC_Init();

    FOC_SetCurrentRef(0.0f, 0.0f);

    /* 设置PWM中性占空比 */
    MotorPort_SetPWM(0.5f, 0.5f, 0.5f);
}


/**
 * @brief 启动电机PWM及底层硬件
 */
void Motor_Start(void)
{
    /* 硬件已经启动 */
    if (motor_pwm_started)
    {
        motor_running = 1U;
        return;
    }

    motor_running = 0U;

    /* 复位FOC控制器 */
    FOC_Reset();

    FOC_SetCurrentRef(0.0f, 0.0f);

    /* 启动底层硬件 */
    if (!MotorPort_Start())
    {
        return;
    }

    motor_pwm_started = 1U;
    motor_running = 1U;
}


/**
 * @brief 停止电机
 *
 * @note 停止后需要重新执行编码器零点对齐
 */
void Motor_Stop(void)
{
    /* 禁止闭环控制 */
    motor_running = 0U;
    motor_aligned = 0U;
    feedback_valid = 0U;

    /* 复位FOC控制器 */
    FOC_SetCurrentRef(0.0f, 0.0f);

    FOC_Reset();

    /* 停止底层硬件 */
    if (motor_pwm_started)
    {
        MotorPort_Stop();

        motor_pwm_started = 0U;
    }
}


/* ============================================================
 * 编码器电角度零点对齐
 * ============================================================ */

/**
 * @brief 转子电角度零点校准
 *
 * @note 必须在普通任务中调用
 *       编码器反馈任务需要正常运行
 *
 * @return 1：对齐成功
 *         0：对齐失败
 */
uint8_t Motor_Align(void)
{
    float duty_u;
    float duty_v;
    float duty_w;

    /* 检查PWM是否已经启动 */
    if (!motor_pwm_started)
    {
        return 0U;
    }

    /* 暂停闭环控制 */
    motor_running = 0U;
    motor_aligned = 0U;
    feedback_valid = 0U;

    FOC_Reset();

    FOC_SetCurrentRef(0.0f, 0.0f);

    /* 输出固定Alpha轴电压矢量 */
    SVPWM_Calc(
        MOTOR_ALIGN_VOLTAGE,
        0.0f,
        &duty_u,
        &duty_v,
        &duty_w
    );

    MotorPort_SetPWM(duty_u, duty_v, duty_w);

    /* 等待转子完成定位 */
    MotorPort_DelayMs(MOTOR_ALIGN_TIME_MS);

    /* 等待新的编码器反馈 */
    feedback_valid = 0U;

    if (!Motor_WaitForFeedback(
            MOTOR_ENCODER_READY_TIMEOUT_MS))
    {
        MotorPort_SetPWM(0.5f, 0.5f, 0.5f);

        return 0U;
    }

    /* 建立电角度零点 */
    electrical_zero = mechanical_angle;
    electrical_angle = 0.0f;

    motor_aligned = 1U;

    /* 释放定位电压 */
    MotorPort_SetPWM(0.5f, 0.5f, 0.5f);

    MotorPort_DelayMs(MOTOR_ALIGN_RELEASE_TIME_MS);

    /* 恢复闭环控制 */
    motor_running = 1U;

    return 1U;
}


/* ============================================================
 * 电机角度反馈
 * ============================================================ */

/**
 * @brief 更新机械角度和电角度
 *
 * @note 由编码器反馈任务周期调用
 *       不依赖固定的执行频率
 *
 * @return 1：角度更新成功
 *         0：没有新的角度数据
 */
uint8_t Motor_UpdateFeedback(void)
{
    float angle;

    /* 获取最新机械角度 */
    if (!MotorPort_GetMechanicalAngleIfUpdated(&angle))
    {
        return 0U;
    }

    /* 更新机械角度 */
    mechanical_angle = Motor_WrapAngle(angle);

    /* 更新电角度 */
    if (motor_aligned)
    {
        electrical_angle = Motor_WrapAngle(
            MOTOR_PHASE_DIRECTION *
            (mechanical_angle - electrical_zero) *
            (float)MOTOR_POLE_PAIRS
        );
    }

    feedback_valid = 1U;

    return 1U;
}


/* ============================================================
 * FOC闭环电流控制
 * ============================================================ */

/**
 * @brief 执行一次FOC电流闭环控制
 *
 * @note 由电流采样完成事件周期调用
 *       实际执行周期必须与FOC_CURRENT_LOOP_DT一致
 *
 * 流程：
 * 电流采样 -> FOC -> SVPWM -> PWM输出
 */
void Motor_Update(void)
{
    float iu;
    float iv;
    float iw;

    float duty_u;
    float duty_v;
    float duty_w;

    const FOC_State_t *foc;

    /* 检查电机运行及对齐状态 */
    if (!motor_running || !motor_aligned)
    {
        return;
    }
		
	
    /* 获取三相电流 */
    MotorPort_GetCurrents(&iu, &iv, &iw);

    /* 执行FOC电流闭环 */
    FOC_Run(iu, iv, iw, electrical_angle);

    /* 获取FOC输出 */
    foc = FOC_GetState();

    /* 计算三相PWM占空比 */
    SVPWM_Calc(
        foc->v_ab.alpha,
        foc->v_ab.beta,
        &duty_u,
        &duty_v,
        &duty_w
    );

    /* 输出三相PWM */
    MotorPort_SetPWM(duty_u, duty_v, duty_w);
		
		
		qdebug_update1(iu,iv,iw,duty_u,duty_v,duty_w);

		
}


/* ============================================================
 * 电机状态获取接口
 * ============================================================ */

/**
 * @brief 获取机械角度
 * @return 机械角度 rad，范围 [0, 2PI)
 */
float Motor_GetMechanicalAngle(void)
{
    return mechanical_angle;
}


/**
 * @brief 获取电角度
 * @return 电角度 rad，范围 [0, 2PI)
 */
float Motor_GetElectricalAngle(void)
{
    return electrical_angle;
}


/**
 * @brief 获取电机运行状态
 * @return 1：运行中
 *         0：已停止
 */
uint8_t Motor_IsRunning(void)
{
    return motor_running;
}