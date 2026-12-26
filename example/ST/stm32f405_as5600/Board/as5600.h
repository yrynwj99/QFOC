/*
 * ============================================================
 * File        : as5600.h
 * Description : AS5600 I2C DMA driver interface
 * Author      : YangQingfeng
 * Copyright   : Copyright (c) 2026 清风嵌入式
 * License     : MIT
 * Version     : 2.0.0
 * ============================================================
 */

#ifndef AS5600_H
#define AS5600_H

#include <stdint.h>
#include "stm32f4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif


/* ============================================================
 * AS5600硬件配置
 * ============================================================ */

/* 7bit I2C地址 */
#define AS5600_I2C_ADDR          0x36U

/* 配置寄存器 */
#define AS5600_REG_CONF_H        0x07U
#define AS5600_REG_CONF_L        0x08U

/* 磁场状态寄存器 */
#define AS5600_REG_STATUS        0x0BU

/* 原始角度寄存器 */
#define AS5600_REG_RAW_ANGLE_H   0x0CU
#define AS5600_REG_RAW_ANGLE_L   0x0DU

/* 处理后的角度寄存器 */
#define AS5600_REG_ANGLE_H       0x0EU
#define AS5600_REG_ANGLE_L       0x0FU

/* 自动增益及磁场幅值 */
#define AS5600_REG_AGC           0x1AU
#define AS5600_REG_MAGNITUDE_H   0x1BU
#define AS5600_REG_MAGNITUDE_L   0x1CU


/* ============================================================
 * 初始化及配置
 * ============================================================ */

void AS5600_Init(void);

HAL_StatusTypeDef AS5600_ConfigFilter(void);


/* ============================================================
 * 基础寄存器操作
 *
 * 阻塞接口，仅允许在停止DMA采集时调用
 * ============================================================ */

uint8_t AS5600_WriteReg(uint8_t reg,
                        uint8_t *data,
                        uint16_t size);

uint8_t AS5600_ReadReg(uint8_t reg,
                       uint8_t *data,
                       uint16_t size);

uint8_t AS5600_ReadAngle(uint16_t *angle);


/* ============================================================
 * DMA周期采集
 * ============================================================ */

uint8_t AS5600_StartReadAngleDMA(void);

void AS5600_TimerIRQ(void);


/* ============================================================
 * 角度获取
 * ============================================================ */

/* 原始机械角度：0~4095 */
uint16_t AS5600_GetLatestRawAngle(void);

/* 最新机械角度：degree */
float AS5600_GetLatestDegree(void);

/* 最新机械角度：rad */
float AS5600_GetLatestRad(void);

/* 获取并消费新角度：rad */
uint8_t AS5600_GetAngleIfUpdated(float *angle_rad);


/* ============================================================
 * 驱动状态
 * ============================================================ */

uint8_t AS5600_HasValidAngle(void);

uint8_t AS5600_IsFresh(uint32_t max_age_ms);

uint8_t AS5600_IsBusy(void);

uint8_t AS5600_IsFault(void);


#ifdef __cplusplus
}
#endif

#endif
