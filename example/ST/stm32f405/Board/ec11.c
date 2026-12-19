#include "ec11.h"
#include "main.h"
#include "usart.h"
#include "gpio.h"


#define EC11_A_Pin        GPIO_PIN_12
#define EC11_A_GPIO_Port  GPIOB
#define EC11_B_Pin        GPIO_PIN_13
#define EC11_B_GPIO_Port  GPIOB

volatile int32_t encoder_count = 0;   // 旋转计数（正转递增，反转递减）
volatile uint8_t last_ab_state = 0;   // 上一次AB相状态

/* 读取当前AB相状态，组合成一个2位值：bit1=A, bit0=B */
static uint8_t EC11_ReadAB(void)
{
    uint8_t a = HAL_GPIO_ReadPin(EC11_A_GPIO_Port, EC11_A_Pin) == GPIO_PIN_SET ? 1 : 0;
    uint8_t b = HAL_GPIO_ReadPin(EC11_B_GPIO_Port, EC11_B_Pin) == GPIO_PIN_SET ? 1 : 0;
    return (a << 1) | b;
}

/* EXTI回调函数，A/B相任意边沿触发时调用 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == EC11_A_Pin || GPIO_Pin == EC11_B_Pin)
    {
        uint8_t curr = EC11_ReadAB();
        uint8_t prev = last_ab_state;

        /* 状态跳变表：根据上一次和当前的AB组合判断方向 */
        /* 顺时针：00->01->11->10->00 (A滞后B) */
        /* 逆时针：00->10->11->01->00 (A超前B) */
        if ((prev == 0x00 && curr == 0x01) ||
            (prev == 0x01 && curr == 0x03) ||
            (prev == 0x03 && curr == 0x02) ||
            (prev == 0x02 && curr == 0x00))
        {
            encoder_count++;    // 顺时针
        }
        else if ((prev == 0x00 && curr == 0x02) ||
                 (prev == 0x02 && curr == 0x03) ||
                 (prev == 0x03 && curr == 0x01) ||
                 (prev == 0x01 && curr == 0x00))
        {
            encoder_count--;    // 逆时针
        }
        /* 其他跳变（如00->11, 01->10等）为抖动或无效跳变，直接忽略 */

        last_ab_state = curr;
    }
}


int32_t ec11_get_count(void)
{
	
	return encoder_count / 2;
}





