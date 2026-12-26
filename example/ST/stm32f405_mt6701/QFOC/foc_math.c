/**
 * @file    foc_math.c
 * @brief   FOC数学算法与通用PI控制器
 *
 * @author  YangQingfeng 
 * @date    2026
 * @version 1.0.0
 *
 * @copyright Copyright (c) 2026 <清风嵌入式>
 * @license <开源许可证>
 */



#include "foc_math.h"
#include "foc_config.h"
#include <math.h>
#include <stdint.h>



static float Clamp(float x,
                   float min_val,
                   float max_val)
{
    if (x > max_val)
        return max_val;

    if (x < min_val)
        return min_val;

    return x;
}


void PI_Init(PI_Controller_t *pi,
             float kp,
             float ki,
             float out_min,
             float out_max)
{
    pi->kp = kp;
    pi->ki = ki;

    pi->integral = 0.0f;

    pi->output_min = out_min;
    pi->output_max = out_max;
}


void PI_Reset(PI_Controller_t *pi)
{
    pi->integral = 0.0f;
}


float PI_Update(PI_Controller_t *pi,
                float error,
                float dt)
{
    float proportional;
    float integral_new;
    float output_new;

    proportional = pi->kp * error;

    /* 计算候选积分 */
    integral_new =
        pi->integral +
        pi->ki * error * dt;

    output_new =
        proportional + integral_new;

    /*
     * 条件积分 anti-windup：
     *
     * 1. 输出未饱和：允许积分
     * 2. 输出超过上限，但误差为负：允许积分释放
     * 3. 输出低于下限，但误差为正：允许积分释放
     */
    if ((output_new <= pi->output_max &&
         output_new >= pi->output_min) ||
        (output_new > pi->output_max &&
         error < 0.0f) ||
        (output_new < pi->output_min &&
         error > 0.0f))
    {
        pi->integral = integral_new;
    }

    /* 最终输出 */
    return Clamp(
        proportional + pi->integral,
        pi->output_min,
        pi->output_max
    );
}





void FOC_Clarke(float iu,
                float iv,
                AlphaBeta_t *iab)
{
    iab->alpha = iu;

    iab->beta =
        (iu + 2.0f * iv) * INV_SQRT3;
}

void FOC_Park(const AlphaBeta_t *iab,
              float theta,
              DQ_t *idq)
{
    float sin_theta = sinf(theta);
    float cos_theta = cosf(theta);

    idq->d =
        iab->alpha * cos_theta + iab->beta * sin_theta;

    idq->q =
        -iab->alpha * sin_theta + iab->beta * cos_theta;
}

void FOC_InvPark(const DQ_t *vdq,
                 float theta,
                 AlphaBeta_t *vab)
{
    float sin_theta = sinf(theta);
    float cos_theta = cosf(theta);

    vab->alpha =
        vdq->d * cos_theta - vdq->q * sin_theta;

    vab->beta =
        vdq->d * sin_theta + vdq->q * cos_theta;
}

static volatile uint8_t motor_sector = 0;
static uint8_t SVPWM_GetSector(float Valpha, float Vbeta)
{
    float u1 = Vbeta;
    float u2 = -0.5f * Vbeta + SQRT3_BY_2 * Valpha;
    float u3 = -0.5f * Vbeta - SQRT3_BY_2 * Valpha;
    uint8_t code = 0;

    if (u1 > 0.0f)
        code |= 1U;
    if (u2 > 0.0f)
        code |= 2U;
    if (u3 > 0.0f)
        code |= 4U;

    switch (code)
    {
    case 3:
        return 1;
    case 1:
        return 2;
    case 5:
        return 3;
    case 4:
        return 4;
    case 6:
        return 5;
    case 2:
        return 6;
    default:
        return 0;
    }
}

void SVPWM_Calc(float Valpha, float Vbeta, float *duty_u, float *duty_v, float *duty_w)
{
    float X;
    float Y;
    float Z;
    float T1;
    float T2;
    float T0;
    float Ta;
    float Tb;
    float Tc;

    uint8_t sector;

    X = Vbeta;
    Y = SQRT3_BY_2 * Valpha + 0.5f * Vbeta;
    Z = -SQRT3_BY_2 * Valpha + 0.5f * Vbeta;

    sector = SVPWM_GetSector(Valpha, Vbeta);
    motor_sector = sector;

    switch (sector)
    {
    case 1:
        T1 = -Z;
        T2 = X;
        break;
    case 2:
        T1 = Y;
        T2 = Z;
        break; //
    case 3:
        T1 = X;
        T2 = -Y;
        break;
    case 4:
        T1 = Z;
        T2 = -X;
        break;
    case 5:
        T1 = -Y;
        T2 = -Z;
        break;
    case 6:
        T1 = -X;
        T2 = Y;
        break;
    default:
        T1 = 0.0f;
        T2 = 0.0f;
        break;
    }

    T1 *= TWO_BY_SQRT3;
    T2 *= TWO_BY_SQRT3;

    if (T1 < 0.0f)
        T1 = 0.0f;
    if (T2 < 0.0f)
        T2 = 0.0f;

    T0 = 1.0f - T1 - T2;

    if (T0 < 0.0f)
    {
        float sum = T1 + T2;

        if (sum > 0.0f)
        {
            T1 /= sum;
            T2 /= sum;
        }

        T0 = 0.0f;
    }

    switch (sector)
    {
    case 1:
        Ta = T1 + T2 + T0 * 0.5f;
        Tb = T2 + T0 * 0.5f;
        Tc = T0 * 0.5f;
        break;

    case 2:
        Ta = T1 + T0 * 0.5f;
        Tb = T1 + T2 + T0 * 0.5f;
        Tc = T0 * 0.5f;
        break;

    case 3:
        Ta = T0 * 0.5f;
        Tb = T1 + T2 + T0 * 0.5f;
        Tc = T2 + T0 * 0.5f;
        break;

    case 4:
        Ta = T0 * 0.5f;
        Tb = T1 + T0 * 0.5f;
        Tc = T1 + T2 + T0 * 0.5f;
        break;

    case 5:
        Ta = T2 + T0 * 0.5f;
        Tb = T0 * 0.5f;
        Tc = T1 + T2 + T0 * 0.5f;
        break;

    case 6:
        Ta = T1 + T2 + T0 * 0.5f;
        Tb = T0 * 0.5f;
        Tc = T1 + T0 * 0.5f;
        break;

    default:
        Ta = 0.5f;
        Tb = 0.5f;
        Tc = 0.5f;
        break;
    }

    if (Ta < 0.0f)
        Ta = 0.0f;
    if (Ta > 1.0f)
        Ta = 1.0f;
    if (Tb < 0.0f)
        Tb = 0.0f;
    if (Tb > 1.0f)
        Tb = 1.0f;
    if (Tc < 0.0f)
        Tc = 0.0f;
    if (Tc > 1.0f)
        Tc = 1.0f;

    *duty_u = Ta;
    *duty_v = Tb;
    *duty_w = Tc;
}


