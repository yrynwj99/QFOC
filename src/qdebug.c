#include "qdebug.h"
#include "usart.h"

/* ============================================================
 * 1. 串口配置
 * ============================================================ */

/* 根据实际使用的串口修改 */
#define QDEBUG_UART    huart3

#if (QDEBUG_CHANNELS != 6U) && (QDEBUG_CHANNELS != 8U)
    #error "QDEBUG_CHANNELS must be 6 or 8"
#endif

#if QDEBUG_DECIMATION == 0U
    #error "QDEBUG_DECIMATION must be greater than 0"
#endif


/* ============================================================
 * 2. JustFloat数据帧
 *
 * 6通道：24 + 4 = 28字节
 * 8通道：32 + 4 = 36字节
 *
 * 帧尾：00 00 80 7F
 * ============================================================ */

typedef struct
{
    float data[QDEBUG_CHANNELS];

    uint32_t tail;

} QDebug_Frame_t;


/* ============================================================
 * 3. 双缓冲区
 *
 * buffer_ready = 0：允许写入
 * buffer_ready = 1：等待发送或正在发送
 *
 * DMA发送完成后才允许重新写入。
 * ============================================================ */

static QDebug_Frame_t
    debug_buffer[2][QDEBUG_BUFFER_SIZE];

static volatile uint8_t buffer_ready[2] = {0, 0};

/* 当前写入的缓冲区 */
static uint8_t write_buffer = 0U;

/* 当前发送的缓冲区 */
static volatile uint8_t read_buffer = 0U;

/* 当前写入位置 */
static uint16_t write_index = 0U;

/* DMA发送忙标志 */
static volatile uint8_t dma_busy = 0U;

/* 降采样计数器 */
static uint32_t decimation_count = 0U;

/* 丢帧统计 */
static volatile uint32_t drop_count = 0U;


/* ============================================================
 * 4. 初始化
 *
 * 在启动FOC和调试发送任务之前调用。
 * ============================================================ */

void qdebug_init(void)
{
    buffer_ready[0] = 0U;
    buffer_ready[1] = 0U;

    write_buffer = 0U;
    read_buffer = 0U;

    write_index = 0U;

    dma_busy = 0U;

    decimation_count = 0U;
    drop_count = 0U;

    __DMB();
}


/* ============================================================
 * 5. 获取当前可写入的数据帧
 *
 * 在20kHz FOC中断中调用。
 *
 * 不等待、不发送、不调用RTOS接口。
 * ============================================================ */

static QDebug_Frame_t *qdebug_get_frame(void)
{
    /* 降采样 */
    decimation_count++;

    if (decimation_count < QDEBUG_DECIMATION)
    {
        return 0;
    }

    decimation_count = 0U;

    /*
     * 当前缓冲区还没有发送完成。
     * 直接丢弃本次数据。
     */
    if (buffer_ready[write_buffer])
    {
        drop_count++;

        return 0;
    }

    return &debug_buffer[write_buffer][write_index];
}


/* ============================================================
 * 6. 提交当前数据帧
 * ============================================================ */

static void qdebug_commit_frame(QDebug_Frame_t *frame)
{
    /* JustFloat固定帧尾 */
    frame->tail = 0x7F800000U;

    write_index++;

    /* 当前缓冲区已经写满 */
    if (write_index >= QDEBUG_BUFFER_SIZE)
    {
        /* 确保数据写入完成后再发布标志 */
        __DMB();

        buffer_ready[write_buffer] = 1U;

        /* 切换到另一个缓冲区 */
        write_buffer ^= 1U;

        write_index = 0U;
    }
}


/* ============================================================
 * 7. 第一组：6通道数据采集
 * ============================================================ */

void qdebug_update1(float ch1, float ch2,
                    float ch3, float ch4,
                    float ch5, float ch6)
{
#if QDEBUG_ENABLE && (QDEBUG_CHANNELS == 6U)

    QDebug_Frame_t *frame;

    frame = qdebug_get_frame();

    if (frame == 0)
    {
        return;
    }

    frame->data[0] = ch1;
    frame->data[1] = ch2;
    frame->data[2] = ch3;

    frame->data[3] = ch4;
    frame->data[4] = ch5;
    frame->data[5] = ch6;

    qdebug_commit_frame(frame);

#else

    (void)ch1;
    (void)ch2;
    (void)ch3;
    (void)ch4;
    (void)ch5;
    (void)ch6;

#endif
}


/* ============================================================
 * 8. 第二组：8通道数据采集
 * ============================================================ */

void qdebug_update2(float ch1, float ch2,
                    float ch3, float ch4,
                    float ch5, float ch6,
                    float ch7, float ch8)
{
#if QDEBUG_ENABLE && (QDEBUG_CHANNELS == 8U)

    QDebug_Frame_t *frame;

    frame = qdebug_get_frame();

    if (frame == 0)
    {
        return;
    }

    frame->data[0] = ch1;
    frame->data[1] = ch2;
    frame->data[2] = ch3;
    frame->data[3] = ch4;

    frame->data[4] = ch5;
    frame->data[5] = ch6;
    frame->data[6] = ch7;
    frame->data[7] = ch8;

    qdebug_commit_frame(frame);

#else

    (void)ch1;
    (void)ch2;
    (void)ch3;
    (void)ch4;
    (void)ch5;
    (void)ch6;
    (void)ch7;
    (void)ch8;

#endif
}


/* ============================================================
 * 9. DMA异步发送
 *
 * 只能在一个普通任务中调用。
 * 禁止在FOC中断中调用。
 * ============================================================ */

void qdebug_process(void)
{
#if QDEBUG_ENABLE

    /* DMA正在发送 */
    if (dma_busy)
    {
        return;
    }

    /* 当前缓冲区还没有采满 */
    if (!buffer_ready[read_buffer])
    {
        return;
    }

    /* 保证读取到完整的数据 */
    __DMB();

    dma_busy = 1U;

    /* 启动DMA异步发送 */
    if (HAL_UART_Transmit_DMA(
            &QDEBUG_UART,
            (uint8_t *)debug_buffer[read_buffer],
            (uint16_t)sizeof(debug_buffer[0])
        ) != HAL_OK)
    {
        /*
         * 启动失败：
         * 保留缓冲区，下次重新发送。
         */
        dma_busy = 0U;
    }

#endif
}


/* ============================================================
 * 10. DMA发送完成回调
 * ============================================================ */

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != &QDEBUG_UART)
    {
        return;
    }

    if (!dma_busy)
    {
        return;
    }

    /*
     * DMA发送完成。
     * 释放当前缓冲区，允许FOC重新写入。
     */
    __DMB();

    buffer_ready[read_buffer] = 0U;

    /* 按顺序切换到另一个缓冲区 */
    read_buffer ^= 1U;

    __DMB();

    /* 解除DMA忙标志 */
    dma_busy = 0U;
}


/* ============================================================
 * 11. 获取丢帧数量
 * ============================================================ */

uint32_t qdebug_get_drop_count(void)
{
    return drop_count;
}