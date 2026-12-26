
/**
 * @file    foc_controller.h
 * @brief   FOC D/Q轴电流闭环控制器接口
 *
 * @author  YangQingfeng 
 * @date    2026
 * @version 1.0.0
 *
 * @copyright Copyright (c) 2026 <清风嵌入式>
 * @license <开源许可证>
 */

#ifndef FOC_CONTROLLER_H
#define FOC_CONTROLLER_H

#include "foc_math.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ==================== FOC状态 ==================== */

typedef struct
{
    /* 三相实际电流 A */
    float iu;
    float iv;
    float iw;

    /* Alpha/Beta电流 A */
    AlphaBeta_t i_ab;

    /* D/Q实际电流 A */
    DQ_t i_dq;

    /* 电流参考值 A */
    float id_ref;
    float iq_ref;

    /* D/Q归一化电压输出 */
    DQ_t v_dq;

    /* Alpha/Beta归一化电压输出 */
    AlphaBeta_t v_ab;

    /* FOC使用的电角度 rad */
    float theta_e;

} FOC_State_t;

/* ==================== 初始化及复位 ==================== */

void FOC_Init(void);

void FOC_Reset(void);

/* ==================== 电流参考值 ==================== */

void FOC_SetIdRef(float id_ref);

void FOC_SetIqRef(float iq_ref);

void FOC_SetCurrentRef(float id_ref,
                       float iq_ref);

/* ==================== 20kHz电流环 ==================== */

/* 输入：
 * iu/iv/iw：三相实际电流，单位A
 * theta_e：电角度，单位rad
 */
void FOC_Run(float iu,
             float iv,
             float iw,
             float theta_e);

/* ==================== 状态读取 ==================== */

const FOC_State_t *FOC_GetState(void);

#ifdef __cplusplus
}
#endif

#endif /* FOC_CONTROLLER_H */
