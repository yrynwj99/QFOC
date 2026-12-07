/**
 * @file    foc_math.h
 * @brief   FOC数学算法与通用PI控制器接口
 *
 * @author  YangQingfeng 
 * @date    2026
 * @version 1.0.0
 *
 * @copyright Copyright (c) 2026 <清风嵌入式>
 * @license <开源许可证>
 */

#ifndef FOC_MATH_H
#define FOC_MATH_H

#ifdef __cplusplus
extern "C" {
#endif

/* ==================== PI控制器 ==================== */

typedef struct
{
    float kp;
    float ki;

    float integral;

    float output_min;
    float output_max;

} PI_Controller_t;

void PI_Init(PI_Controller_t *pi,
             float kp,
             float ki,
             float out_min,
             float out_max);

void PI_Reset(PI_Controller_t *pi);

float PI_Update(PI_Controller_t *pi,
                float error,
                float dt);

/* ==================== 坐标结构体 ==================== */

typedef struct
{
    float alpha;
    float beta;

} AlphaBeta_t;

typedef struct
{
    float d;
    float q;

} DQ_t;

/* ==================== 坐标变换 ==================== */

/* 两相电流Clarke变换，单位A */
void FOC_Clarke(float iu,
                float iv,
                AlphaBeta_t *iab);

/* Park变换，theta单位rad */
void FOC_Park(const AlphaBeta_t *iab,
              float theta,
              DQ_t *idq);

/* 反Park变换，theta单位rad */
void FOC_InvPark(const DQ_t *vdq,
                 float theta,
                 AlphaBeta_t *vab);

/* ==================== SVPWM ==================== */

/* 输入归一化Alpha/Beta电压
 * 输出U/V/W三相占空比，范围0~1
 */
void SVPWM_Calc(float Valpha,
                float Vbeta,
                float *duty_u,
                float *duty_v,
                float *duty_w);

#ifdef __cplusplus
}
#endif

#endif /* FOC_MATH_H */

								