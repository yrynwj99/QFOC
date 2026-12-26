#ifndef SPEED_CONTROLLER_H
#define SPEED_CONTROLLER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 速度环参数结构体
 * ============================================================ */

typedef struct
{
    float speed;        /* 目标机械速度 rad/s */
    float kp;           /* 比例系数 */
    float ki;           /* 积分系数 */
    float iq_limit;     /* Iq及积分限幅 A */
    float window_ms;    /* 测速窗口 ms */

} SpeedParam_t;


/* 参数表节点数量 */
#define SPEED_PARAM_COUNT    24U

/* 全局参数表，支持Keil在线调试 */
extern volatile SpeedParam_t
    speed_param_table[SPEED_PARAM_COUNT];


/* ============================================================
 * 基础控制接口
 * ============================================================ */

void SpeedController_Init(void);

void SpeedController_Reset(void);

void SpeedController_Update(void);

void SpeedController_SetTargetRadS(float speed_rad_s);


/* ============================================================
 * 速度反馈接口
 * ============================================================ */

/* 目标机械速度 */
float SpeedController_GetTargetRadS(void);

/* 滤波后的实际机械速度：参与PI控制 */
float SpeedController_GetSpeedRadS(void);

/* 原始窗口测速 */
float SpeedController_GetRawSpeedRadS(void);

/* 显示速度：不参与PI控制 */
float SpeedController_GetDisplaySpeedRadS(void);


/* ============================================================
 * 调试接口
 * ============================================================ */

float SpeedController_GetIqRef(void);

float SpeedController_GetError(void);

float SpeedController_GetIntegral(void);

float SpeedController_GetKp(void);

float SpeedController_GetKi(void);

float SpeedController_GetIqLimit(void);

uint8_t SpeedController_GetWindowMs(void);


/*
 * 设置位置控制模式
 *
 * 0：普通速度控制，允许零速释放
 * 1：位置控制，保持零速闭环
 *
 * 在停止状态下调用。
 */
void SpeedController_SetPositionMode(uint8_t enable);



#ifdef __cplusplus
}
#endif

#endif

