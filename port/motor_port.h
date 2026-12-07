
/*
 * ============================================================
 * File        : motor_port.h
 * Description : Motor hardware abstraction interface
 * Author      : YangQingfeng
 * Copyright   : Copyright (c) 2026 清风嵌入式
 * License     : MIT
 * Version     : 1.0.0
 * ============================================================
 */

#ifndef MOTOR_PORT_H
#define MOTOR_PORT_H

#include <stdint.h>
#include "main.h"
#include "cmsis_os.h"
#include "adc.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include <string.h>
#include <math.h>
#include <stdio.h>




#ifdef __cplusplus
extern "C" {
#endif


/**
 * @brief 毫秒延时
 * @param ms 延时时间
 */
void MotorPort_DelayMs(uint32_t ms);

/* ============================================================
 * PWM硬件接口
 * ============================================================ */

/* 设置三相PWM占空比，范围0~1 */
void MotorPort_SetPWM(float duty_u,float duty_v,float duty_w);

/* 启动PWM及ADC触发 */
uint8_t MotorPort_Start(void);

/* 停止PWM及ADC触发 */
void MotorPort_Stop(void);

/* ============================================================
 * 编码器接口
 * ============================================================ */
/*
 * 编码器数据更新通知
 *
 * 调用位置：
 * SPI DMA完成并且原始角度缓存更新之后
 *
 * 作用：
 * 标记有新的编码器数据
 */
void MotorPort_NotifyEncoderUpdated(void);

/*
 * 获取最新机械角度
 *
 * 参数：
 * angle_rad：输出机械角度，单位rad
 *
 * 返回：
 * 1：有新数据，获取成功
 * 0：没有新数据，或者参数无效
 *
 * 成功读取后自动清除更新标志
 *
 * 角度范围：0~2PI
 */
uint8_t MotorPort_GetMechanicalAngleIfUpdated(float *angle_rad);

/* ============================================================
 * 电流采样接口
 * ============================================================ */
/* 获取三相电流，单位A */
void MotorPort_GetCurrents(float *iu,float *iv,float *iw);


#ifdef __cplusplus
}
#endif

#endif

