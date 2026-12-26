#ifndef CURRENT_SENSE_H
#define CURRENT_SENSE_H

#include "stdint.h"

// 初始化电流采样（启动 ADC + DMA）
void CurrentSense_Init(void);

// 校准零电流偏置（电机静止且无电流时调用）
void CurrentSense_CalibrateOffset(void);

// 获取三相电流（单位：安培）
// iu: U相电流, iv: V相电流, iw: W相电流
void CurrentSense_GetCurrents(float *iu, float *iv, float *iw);

// 对外暴露当前值，方便调试
extern volatile float g_i_u;
extern volatile float g_i_v;
extern volatile float g_i_w;

#endif
