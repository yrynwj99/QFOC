#ifndef QDEBUG_H
#define QDEBUG_H

#include <stdint.h>

/* ============================================================
 * 调试参数
 * ============================================================ */

/* 调试总开关：0关闭，1开启 */
#define QDEBUG_ENABLE          1U

/* 通道数量：只能选择6或者8 */
#define QDEBUG_CHANNELS        8U

/*
 * 降采样系数（FOC频率20kHz）
 *
 * 1  = 20kHz
 * 2  = 10kHz
 * 4  = 5kHz
 * 10 = 2kHz
 * 20 = 1kHz
 */
#define QDEBUG_DECIMATION      4U

/* 每个缓冲区的采样帧数 */
#define QDEBUG_BUFFER_SIZE     64U


/* 初始化 */
void qdebug_init(void);

/* 6通道数据采集 */
void qdebug_update1(float ch1, float ch2,
                    float ch3, float ch4,
                    float ch5, float ch6);

/* 8通道数据采集 */
void qdebug_update2(float ch1, float ch2,
                    float ch3, float ch4,
                    float ch5, float ch6,
                    float ch7, float ch8);

/* DMA发送处理：普通任务中调用 */
void qdebug_process(void);

/* 获取丢帧数量 */
uint32_t qdebug_get_drop_count(void);

#endif
										
										
										