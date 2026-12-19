/*
 * ============================================================
 * File        : position_controller.h
 * Description : FOC Position Controller Interface
 * Author      : YangQingfeng
 * Copyright   : Copyright (c) 2026 清风嵌入式
 * License     : MIT
 * Version     : 1.0.0
 * ============================================================
 */

#ifndef POSITION_CONTROLLER_H
#define POSITION_CONTROLLER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif


/* ==================== 在线调节参数 ==================== */

extern volatile float position_kp;

extern volatile float position_speed_limit;


/* ==================== 状态管理 ==================== */

void PositionController_Init(void);

/* 将当前位置设置为目标位置 */
uint8_t PositionController_Reset(void);


/* ==================== 控制接口 ==================== */

/* 位置环更新：100Hz */
uint8_t PositionController_Update(void);

/* 设置单圈目标机械位置：rad */
uint8_t PositionController_SetTargetRad(float position_rad);


/* ==================== 反馈接口 ==================== */

/* 目标机械位置：rad */
float PositionController_GetTargetRad(void);

/* 实际机械位置：rad */
float PositionController_GetPositionRad(void);

/* 位置误差：rad */
float PositionController_GetError(void);

/* 位置环输出速度：rad/s */
float PositionController_GetSpeedRef(void);


#ifdef __cplusplus
}
#endif

#endif
