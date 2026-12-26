/*
 * ============================================================
 * File        : qfoc.h
 * Description : QFOC unified control interface
 * Author      : YangQingfeng
 * Copyright   : Copyright (c) 2026 清风嵌入式
 * License     : MIT
 * Version     : 1.0.0
 * ============================================================
 */

#ifndef QFOC_H
#define QFOC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif


/* ============================================================
 * QFOC控制模式
 * ============================================================ */

typedef enum
{
    QFOC_MODE_OPENLOOP = 0,     /* 开环 V/F + SVPWM */
    QFOC_MODE_SPEED,            /* 速度闭环 */
    QFOC_MODE_POSITION          /* 位置闭环，预留 */

} QFOC_Mode_t;


/* ============================================================
 * QFOC管理接口
 * ============================================================ */

/* 初始化QFOC */
void QFOC_Init(void);

/* 启动电机：1成功，0失败 */
uint8_t QFOC_Start(void);

/* 停止电机 */
void QFOC_Stop(void);

/* 获取运行状态 */
uint8_t QFOC_IsRunning(void);


/* ============================================================
 * 控制模式接口
 * ============================================================ */

/* 设置控制模式：仅允许停机时切换 */
uint8_t QFOC_SetMode(QFOC_Mode_t mode);

/* 获取当前控制模式 */
QFOC_Mode_t QFOC_GetMode(void);


/* ============================================================
 * 控制目标接口
 * ============================================================ */

/* 设置目标机械角速度：rad/s */
void QFOC_SetTargetSpeed(float speed_rad_s);

/* 获取目标机械角速度：rad/s */
float QFOC_GetTargetSpeed(void);


/* ==================== 位置控制接口 ==================== */

/* 设置目标机械位置：rad */
uint8_t QFOC_SetTargetPosition(float position_rad);

/* 获取目标机械位置：rad */
float QFOC_GetTargetPosition(void);

/* 获取实际机械位置：rad */
float QFOC_GetPosition(void);

/* 获取位置误差：rad */
float QFOC_GetPositionError(void);




/* ============================================================
 * 底层周期调用接口
 * ============================================================ */

/* 电流控制 / 开环控制任务 */
void QFOC_Update(void);

/* 编码器反馈任务 */
void QFOC_UpdateFeedback(void);

/* 速度控制任务 */
void QFOC_UpdateSpeed(void);

/* 位置控制任务预留 */
void QFOC_UpdatePosition(void);


#ifdef __cplusplus
}
#endif

#endif

