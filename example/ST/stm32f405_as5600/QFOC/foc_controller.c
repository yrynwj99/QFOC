/**
 * @file    foc_controller.c
 * @brief   FOC D/Q轴电流闭环控制器实现
 *
 * @author  YangQingfeng
 * @date    2026
 * @version 1.1.0
 *
 * @copyright Copyright (c) 2026 <清风嵌入式>
 * @license <开源许可证>
 */

#include "foc_controller.h"
#include "foc_config.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

/* ============================================================
 * 电流环配置
 *
 * 频率：20kHz
 * 周期：50us
 *
 * PI输出：SVPWM归一化电压
 * ============================================================ */

/*
 * D/Q轴电流环PI参数
 *
 * 普通全局变量，支持Keil Debug实时修改。
 *
 * 参数修改后，在下一次FOC_Run()执行时生效。
 * 不需要重新初始化，不清除积分器。
 */

/* D轴PI */
volatile float foc_id_kp = 0.135f;
volatile float foc_id_ki = 361.28f;

/* Q轴PI */
volatile float foc_iq_kp = 0.135f;
volatile float foc_iq_ki = 361.28f;


/* 归一化电压限幅 */
#define FOC_DQ_OUTPUT_LIMIT  1.00f
#define FOC_VECTOR_LIMIT     1.00f

/* 数值判断容差 */
#define FOC_SAT_EPS          0.000001f


/* ============================================================
 * 内部状态
 * ============================================================ */

static FOC_State_t foc_state;

static PI_Controller_t pi_id;
static PI_Controller_t pi_iq;

/* 调试统计：发生联合或单轴限幅的次数 */
static volatile uint32_t foc_saturation_count = 0;


/* ============================================================
 * 基本限幅
 * ============================================================ */

static float FOC_Clamp(float value,
                       float min_value,
                       float max_value)
{
    if (value > max_value)
    {
        return max_value;
    }

    if (value < min_value)
    {
        return min_value;
    }

    return value;
}


/* ============================================================
 * DQ电压限幅
 *
 * 先进行单轴限幅
 * 再进行DQ联合矢量限幅
 *
 * 输入输出：归一化电压
 * ============================================================ */

static void FOC_LimitVoltageVector(DQ_t *vdq)
{
    float magnitude_sq;
    float scale;

    /* 单轴限幅 */
    vdq->d = FOC_Clamp(
        vdq->d,
        -FOC_DQ_OUTPUT_LIMIT,
        FOC_DQ_OUTPUT_LIMIT
    );

    vdq->q = FOC_Clamp(
        vdq->q,
        -FOC_DQ_OUTPUT_LIMIT,
        FOC_DQ_OUTPUT_LIMIT
    );

    /* 矢量幅值平方 */
    magnitude_sq =
        vdq->d * vdq->d +
        vdq->q * vdq->q;

    /* 未达到联合限幅 */
    if (magnitude_sq <=
        FOC_VECTOR_LIMIT * FOC_VECTOR_LIMIT)
    {
        return;
    }

    /* 超过联合限幅，等比例缩放 */
    scale = FOC_VECTOR_LIMIT /
            sqrtf(magnitude_sq);

    vdq->d *= scale;
    vdq->q *= scale;
}


/* ============================================================
 * 初始化
 * ============================================================ */

void FOC_Init(void)
{
    memset(
        &foc_state,
        0,
        sizeof(foc_state)
    );

    foc_state.id_ref = 0.0f;
    foc_state.iq_ref = 0.0f;

    /* D轴PI初始化 */
    PI_Init(
        &pi_id,
        foc_id_kp,
        foc_id_ki,
        -FOC_DQ_OUTPUT_LIMIT,
        FOC_DQ_OUTPUT_LIMIT
    );

    /* Q轴PI初始化 */
    PI_Init(
        &pi_iq,
        foc_iq_kp,
        foc_iq_ki,
        -FOC_DQ_OUTPUT_LIMIT,
        FOC_DQ_OUTPUT_LIMIT
    );

    foc_saturation_count = 0;
}


/* ============================================================
 * 复位
 *
 * 仅复位控制器内部状态，不修改全局PI参数。
 * ============================================================ */

void FOC_Reset(void)
{
    PI_Reset(&pi_id);
    PI_Reset(&pi_iq);

    foc_state.v_dq.d = 0.0f;
    foc_state.v_dq.q = 0.0f;

    foc_state.v_ab.alpha = 0.0f;
    foc_state.v_ab.beta = 0.0f;

    foc_saturation_count = 0;
}


/* ============================================================
 * 电流目标设置
 * ============================================================ */

void FOC_SetIdRef(float id_ref)
{
    foc_state.id_ref = id_ref;
}

void FOC_SetIqRef(float iq_ref)
{
    foc_state.iq_ref = iq_ref;
}

void FOC_SetCurrentRef(float id_ref,
                       float iq_ref)
{
    foc_state.id_ref = id_ref;
    foc_state.iq_ref = iq_ref;
}


/* ============================================================
 * 20kHz FOC电流环
 *
 * 1. 实时同步PI参数
 * 2. Clarke变换
 * 3. Park变换
 * 4. 计算电流误差
 * 5. 计算比例输出
 * 6. 计算候选积分
 * 7. 计算候选DQ电压
 * 8. 执行单轴及联合矢量限幅
 * 9. 判断积分是否加重饱和
 * 10. 更新积分器
 * 11. 重新计算最终DQ输出
 * 12. 最终DQ联合限幅
 * 13. 反Park变换
 * ============================================================ */

void FOC_Run(float iu,
             float iv,
             float iw,
             float theta_e)
{
    float id_error;
    float iq_error;

    float pd;
    float pq;

    float id_integral_new;
    float iq_integral_new;

    DQ_t voltage_raw;
    DQ_t voltage_limited;

    uint8_t d_block_integral;
    uint8_t q_block_integral;

    /* ========================================================
     * 0. 实时同步D/Q轴PI参数
     *
     * 支持Keil Debug在线修改。
     *
     * 仅更新Kp、Ki，不重新初始化PI，
     * 不改变当前积分器状态。
     * ======================================================== */

    pi_id.kp = foc_id_kp;
    pi_id.ki = foc_id_ki;

    pi_iq.kp = foc_iq_kp;
    pi_iq.ki = foc_iq_ki;

    /* ========================================================
     * 1. 保存输入
     * ======================================================== */

    foc_state.iu = iu;
    foc_state.iv = iv;
    foc_state.iw = iw;

    foc_state.theta_e = theta_e;

    /* ========================================================
     * 2. Clarke变换
     * ======================================================== */

    FOC_Clarke(
        iu,
        iv,
        &foc_state.i_ab
    );

    /* ========================================================
     * 3. Park变换
     * ======================================================== */

    FOC_Park(
        &foc_state.i_ab,
        theta_e,
        &foc_state.i_dq
    );

    /* ========================================================
     * 4. 电流误差
     * ======================================================== */

    id_error =
        foc_state.id_ref -
        foc_state.i_dq.d;

    iq_error =
        foc_state.iq_ref -
        foc_state.i_dq.q;

    /* ========================================================
     * 5. 比例输出
     * ======================================================== */

    pd = pi_id.kp * id_error;
    pq = pi_iq.kp * iq_error;

    /* ========================================================
     * 6. 计算候选积分
     *
     * 此时不立即修改积分器状态
     * ======================================================== */

    id_integral_new =
        pi_id.integral +
        pi_id.ki *
        id_error *
        FOC_CURRENT_LOOP_DT;

    iq_integral_new =
        pi_iq.integral +
        pi_iq.ki *
        iq_error *
        FOC_CURRENT_LOOP_DT;

    /* ========================================================
     * 7. 计算尚未限幅的候选电压
     * ======================================================== */

    voltage_raw.d = pd + id_integral_new;
    voltage_raw.q = pq + iq_integral_new;

    /* ========================================================
     * 8. 计算限幅后的候选电压
     * ======================================================== */

    voltage_limited = voltage_raw;

    FOC_LimitVoltageVector(
        &voltage_limited
    );

    /* ========================================================
     * 9. 判断积分是否继续加重饱和
     *
     * 如果：
     * 原始输出与限幅输出存在差异，
     * 并且误差仍希望继续增大饱和方向电压，
     * 则暂停该轴积分。
     *
     * 反向误差可以释放积分。
     * ======================================================== */

    d_block_integral = 0U;
    q_block_integral = 0U;

    if ((voltage_raw.d - voltage_limited.d) *
        id_error > FOC_SAT_EPS)
    {
        d_block_integral = 1U;
    }

    if ((voltage_raw.q - voltage_limited.q) *
        iq_error > FOC_SAT_EPS)
    {
        q_block_integral = 1U;
    }

    /* ========================================================
     * 10. 更新积分器
     *
     * 只接受不会继续加重饱和的积分
     * ======================================================== */

    if (!d_block_integral)
    {
        pi_id.integral = id_integral_new;
    }

    if (!q_block_integral)
    {
        pi_iq.integral = iq_integral_new;
    }

    /* ========================================================
     * 11. 重新计算最终PI输出
     *
     * 使用已经确定的积分器状态
     * ======================================================== */

    foc_state.v_dq.d =
        pd + pi_id.integral;

    foc_state.v_dq.q =
        pq + pi_iq.integral;

    /* ========================================================
     * 12. 最终DQ联合限幅
     * ======================================================== */

    voltage_raw = foc_state.v_dq;

    FOC_LimitVoltageVector(
        &foc_state.v_dq
    );

    /* 饱和次数统计 */
    if (fabsf(voltage_raw.d - foc_state.v_dq.d) >
            FOC_SAT_EPS ||
        fabsf(voltage_raw.q - foc_state.v_dq.q) >
            FOC_SAT_EPS)
    {
        foc_saturation_count++;
    }

    /* ========================================================
     * 13. 反Park变换
     *
     * DQ -> Alpha/Beta
     * ======================================================== */

    FOC_InvPark(
        &foc_state.v_dq,
        theta_e,
        &foc_state.v_ab
    );
}


/* ============================================================
 * 获取FOC状态
 * ============================================================ */

const FOC_State_t *FOC_GetState(void)
{
    return &foc_state;
}