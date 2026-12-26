/*
 * ============================================================
 * File        : motor.h
 * Description : Motor control interface
 * Author      : YangQingfeng
 * Copyright   : Copyright (c) 2026 清风嵌入式
 * License     : MIT
 * Version     : 1.2.0
 * ============================================================
 */

#ifndef __MOTOR_H
#define __MOTOR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif


/* ============================================================
 * 电机管理
 * ============================================================ */

void Motor_Init(void);

void Motor_Start(void);

void Motor_Stop(void);


/* ============================================================
 * 编码器对齐及反馈
 * ============================================================ */

uint8_t Motor_Align(void);

uint8_t Motor_UpdateFeedback(void);


/* ============================================================
 * FOC闭环控制
 * ============================================================ */

void Motor_Update(void);


/* ============================================================
 * 电机状态获取
 * ============================================================ */

float Motor_GetMechanicalAngle(void);

float Motor_GetElectricalAngle(void);

uint8_t Motor_IsRunning(void);


#ifdef __cplusplus
}
#endif

#endif
