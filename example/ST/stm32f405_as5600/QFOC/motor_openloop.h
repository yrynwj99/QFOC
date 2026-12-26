/*
 * ============================================================
 * File        : motor_openloop.h
 * Description : Motor open-loop control interface
 * Author      : YangQingfeng
 * Copyright   : Copyright (c) 2026 清风嵌入式
 * License     : MIT
 * Version     : 1.1.0
 * ============================================================
 */

#ifndef MOTOR_OPENLOOP_H
#define MOTOR_OPENLOOP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif


/* ============================================================
 * 开环控制管理
 * ============================================================ */

/* 初始化开环控制器 */
void MotorOpenLoop_Init(void);

/* 复位运行状态，不修改配置参数 */
void MotorOpenLoop_Reset(void);


/* ============================================================
 * 公共参数设置
 *
 * 返回值：
 * 1：设置成功
 * 0：参数无效
 *
 * SetTargetRadS自动限幅，无返回值
 * ============================================================ */

/* 设置目标机械角速度 rad/s */
void MotorOpenLoop_SetTargetRadS(float speed_rad_s);

/* 设置最大允许电频率 Hz */
uint8_t MotorOpenLoop_SetMaxFrequency(float frequency);


/* ============================================================
 * SPWM参数设置
 * ============================================================ */

/* 设置正弦占空比幅值：0.0 ~ 0.5 */
uint8_t MotorOpenLoop_SetSPWMAmplitude(float amplitude);

/* 设置电频率加减速斜率 Hz/s */
uint8_t MotorOpenLoop_SetSPWMAccel(float accel);


/* ============================================================
 * V/F参数设置
 * ============================================================ */

/* 设置最小及最大归一化电压 */
uint8_t MotorOpenLoop_SetVFLimit(float min_voltage,
                                 float max_voltage);

/* 设置V/F基础斜率 */
uint8_t MotorOpenLoop_SetVFGain(float gain);

/* 设置低频电压补偿 */
uint8_t MotorOpenLoop_SetVFBoost(float boost,
                                 float low_boost,
                                 float boost_end_freq);

/* 设置电频率加减速斜率 Hz/s */
uint8_t MotorOpenLoop_SetVFAccel(float accel);

/* 设置预定位电压及时间 ms */
uint8_t MotorOpenLoop_SetVFAlign(float voltage,
                                 uint32_t time_ms);


/* ============================================================
 * 开环控制
 *
 * 两种控制方式二选一调用
 * 调用周期与FOC电流环周期一致
 * ============================================================ */

/* 开环SPWM */
void MotorOpenLoop_UpdateSPWM(void);

/* 开环V/F + SVPWM */
void MotorOpenLoop_UpdateSVPWM(void);


/* ============================================================
 * 开环状态获取
 * ============================================================ */

/* 获取限幅后的目标机械角速度 rad/s */
float MotorOpenLoop_GetTargetRadS(void);

/* 获取当前输出电频率 Hz */
float MotorOpenLoop_GetFrequency(void);

/* 获取理论同步机械角速度 rad/s */
float MotorOpenLoop_GetSpeedRadS(void);


/* ============================================================
 * 常用参数获取
 * ============================================================ */

float MotorOpenLoop_GetMaxFrequency(void);

float MotorOpenLoop_GetSPWMAmplitude(void);

float MotorOpenLoop_GetSPWMAccel(void);

float MotorOpenLoop_GetVFGain(void);

float MotorOpenLoop_GetVFAccel(void);


#ifdef __cplusplus
}
#endif

#endif


