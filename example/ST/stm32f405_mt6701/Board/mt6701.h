/*
 * ============================================================
 * File        : mt6701.h
 * Description : MT6701 SSI DMA driver interface
 * Author      : YangQingfeng
 * Version     : 1.1.0
 * ============================================================
 */

#ifndef MT6701_H
#define MT6701_H

#include <stdint.h>
#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

#include "spi.h"
#include "gpio.h"

/* ============================================================
 * MT6701 SPI片选控制
 * ============================================================ */

#define MT6701_CS_HIGH() \
    HAL_GPIO_WritePin(MT6701_CSN_GPIO_Port, \
                      MT6701_CSN_Pin, GPIO_PIN_SET)

#define MT6701_CS_LOW() \
    HAL_GPIO_WritePin(MT6701_CSN_GPIO_Port, \
                      MT6701_CSN_Pin, GPIO_PIN_RESET)
											
											


/* ============================================================
 * 硬件配置
 *
 * 保留原来的片选GPIO宏定义
 *
 * MT6701_CS_HIGH()
 * MT6701_CS_LOW()
 * ============================================================ */


/* ============================================================
 * 初始化及周期采集
 * ============================================================ */

void MT6701_Init(void);

void MT6701_TimerIRQ(void);


/* ============================================================
 * 角度获取
 * ============================================================ */

/* 最新原始角度：0~16383 */
uint16_t MT6701_GetLatestRawAngle(void);

/* 最新机械角度：rad */
float MT6701_GetLatestRad(void);

/* 获取并消费最新机械角度 */
uint8_t MT6701_GetAngleIfUpdated(float *angle_rad);


/* ============================================================
 * 驱动状态
 * ============================================================ */

/* 是否收到过有效角度 */
uint8_t MT6701_HasValidAngle(void);

/* 角度是否在有效时间内，单位ms */
uint8_t MT6701_IsFresh(uint32_t max_age_ms);

/* DMA是否正在传输 */
uint8_t MT6701_IsBusy(void);

/* 驱动是否故障 */
uint8_t MT6701_IsFault(void);


#ifdef __cplusplus
}
#endif

#endif

