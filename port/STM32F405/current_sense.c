#include "current_sense.h"
#include "adc.h"
#include <stdio.h>
#include "motor.h"
#include "qfoc.h"


/* ADC DMA缓冲区 */
static volatile uint16_t adc_buffer[2];

/* U、V两路ADC数据快照 */
static volatile uint32_t adc_pair_snapshot = 0;

/* ADC采样序号 */
static volatile uint32_t adc_sample_seq = 0;

/* 零电流偏置 */
static float offset_u = 0.0f;
static float offset_v = 0.0f;

/* 三相电流 */
volatile float g_i_u = 0.0f;
volatile float g_i_v = 0.0f;
volatile float g_i_w = 0.0f;

volatile uint8_t adc_data_ready = 0;


#define CURRENT_FILTER_ALPHA  0.3f

/* IIR滤波状态 */
static float iir_u = 0.0f;
static float iir_v = 0.0f;

/* 首次滤波标志 */
static uint8_t current_filter_initialized = 0;




// 转换系数： ADC码值 → 电流(A)
// 推导: V_adc = (ADC/4095)*3.3
//       I = (V_adc - 1.65) / (50 * 0.01) = (V_adc - 1.65) / 0.5
// 代入: I = (ADC - offset) * 3.3 / 4095 / 0.5
//      = (ADC - offset) * 3.3 / 2047
#define ADC_TO_CURRENT_FACTOR  (3.3f / 2047.0f)

// 初始化：启动 ADC 的 DMA 循环模式
void CurrentSense_Init(void)
{
    // 启动 ADC1 的 DMA 循环采样，一共 2 个通道
    HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_buffer, 2);
}

// 零电流校准：必须在电机不通电（占空比 50% 且不旋转）时调用
void CurrentSense_CalibrateOffset(void)
{
    uint64_t sum_u = 0;
    uint64_t sum_v = 0;

    uint32_t last_seq = adc_sample_seq;
    uint32_t count = 0;

    const uint32_t samples = 512;

    /*
     * 必须确保：
     * 1. 电机没有相电流
     * 2. ADC仍然在正常触发
     * 3. 在任务上下文调用，不在中断里调用
     */

    adc_data_ready = 0;

    while (count < samples)
    {
        uint32_t seq = adc_sample_seq;

        if (seq == last_seq)
        {
            continue;
        }

        /*
         * 等待DMA的新采样完成。
         * 当前只考虑没有并发重复调用校准的情况。
         */
        uint32_t sample = adc_pair_snapshot;

        last_seq = seq;

        uint16_t raw_u =
            (uint16_t)(sample & 0xFFFFU);

        uint16_t raw_v =
            (uint16_t)(sample >> 16);

        sum_u += raw_u;
        sum_v += raw_v;

        count++;
    }

    offset_u = (float)sum_u / (float)samples;
    offset_v = (float)sum_v / (float)samples;

    /*
     */
    iir_u = 0.0f;
    iir_v = 0.0f;
    current_filter_initialized = 0;

    /* 保持原有的校准完成状态约定 */
    adc_data_ready = 2;

    printf("Offset U = %.3f\r\n", offset_u);
    printf("Offset V = %.3f\r\n", offset_v);
}



void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance != ADC1)
        return;
		
		
			static uint32_t adc_irq_cnt = 0;
			adc_irq_cnt++; 
			if(adc_irq_cnt >= 20000)
			{
				//printf("adc 1s..\r\n");
				adc_irq_cnt = 0;
			}
			

    /* DMA已经完成两个Rank的转换 */
    uint16_t raw_u = adc_buffer[0];
    uint16_t raw_v = adc_buffer[1];

    /* 打包成一个32位数据 */
    adc_pair_snapshot =
        ((uint32_t)raw_v << 16) |
        (uint32_t)raw_u;

    __DMB();

    adc_sample_seq++;
		if(adc_data_ready!=2)
				adc_data_ready = 1;

    /* 每组ADC数据完成后，只计算一次 */
    if (adc_data_ready==2)
    {
			QFOC_Update();
			//Motor_UpdateOpenLoopSVPWM();
			
			//Motor_Update1();
    }
		
		
}



void CurrentSense_GetCurrents(float *iu,
                              float *iv,
                              float *iw)
{
    /* 一次性读取两路数据快照 */
    uint32_t sample = adc_pair_snapshot;

    uint16_t raw_u = (uint16_t)(sample & 0xFFFF);
    uint16_t raw_v = (uint16_t)(sample >> 16);

    int32_t diff_u = (int32_t)raw_u - offset_u;
    int32_t diff_v = (int32_t)raw_v - offset_v;

    float iu_val = -diff_u * ADC_TO_CURRENT_FACTOR;
    float iv_val = -diff_v * ADC_TO_CURRENT_FACTOR;

    float iw_val = -(iu_val + iv_val);

    g_i_u = iu_val;
    g_i_v = iv_val;
    g_i_w = iw_val;

    if (iu) *iu = iu_val;
    if (iv) *iv = iv_val;
    if (iw) *iw = iw_val;
}


/* ============================================================
 * 电流一阶 IIR 低通滤波
 *
 * ADC采样频率：20kHz
 *
 * alpha越大：
 *   响应越快，滤波越弱
 *
 * alpha越小：
 *   滤波越强，延迟越大
 *
 * 推荐先测试0.4
 * ============================================================ */




/* ============================================================
 * 获取三相电流
 *
 * U、V两相ADC实际采样
 * W相通过基尔霍夫定律计算
 *
 * 保证：
 * Iu + Iv + Iw = 0
 * ============================================================ */

//void CurrentSense_GetCurrents(float *iu,
//                             float *iv,
//                             float *iw)
//{
//    /* 1. 获取ADC快照 */
//    uint32_t sample = adc_pair_snapshot;

//    uint16_t raw_u = (uint16_t)(sample & 0xFFFFU);
//    uint16_t raw_v = (uint16_t)(sample >> 16);

//		float diff_u = (float)raw_u - offset_u;
//		float diff_v = (float)raw_v - offset_v;

//		float raw_iu = -diff_u * ADC_TO_CURRENT_FACTOR;
//		float raw_iv = -diff_v * ADC_TO_CURRENT_FACTOR;
//	
//	

//    /* 4. 一阶IIR滤波 */
//    if (!current_filter_initialized)
//    {
//        /* 第一次直接赋值，避免从0缓慢建立 */
//        iir_u = raw_iu;
//        iir_v = raw_iv;

//        current_filter_initialized = 1;
//    }
//    else
//    {
//        iir_u += CURRENT_FILTER_ALPHA * (raw_iu - iir_u);
//        iir_v += CURRENT_FILTER_ALPHA * (raw_iv - iir_v);
//    }

//    /* 5. 计算第三相电流 */
//    float iir_w = -(iir_u + iir_v);

//    /* 6. 更新全局变量 */
//    g_i_u = iir_u;
//    g_i_v = iir_v;
//    g_i_w = iir_w;

//    /* 7. 返回电流 */
//    if (iu != NULL)
//        *iu = iir_u;

//    if (iv != NULL)
//        *iv = iir_v;

//    if (iw != NULL)
//        *iw = iir_w;
//}
