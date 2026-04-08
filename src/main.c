#include "BOARD.h"
#include "stm32f4xx_ll_gpio.h"
#include "gpio.h"
#include "stm32f4xx_hal_gpio_ex.h"
#include "app.h"
#include "Adc.h"
#include "stm32f4xx_hal_gpio.h"
#include "board_pins.h"
#include "stm32f4xx_hal.h"

#if !ROBOT_TESTBENCH
#include "Uart.h"
#endif

UART_HandleTypeDef huart2;

static void MX_USART2_UART_Init(void)
{
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* USART2 TX/RX on PA2 / PA3 */
    GPIO_InitStruct.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    huart2.Instance = USART2;
    huart2.Init.BaudRate = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;

    HAL_UART_Init(&huart2);
}

int _write(int file, char *ptr, int len)
{
    (void)file;
    HAL_UART_Transmit(&huart2, (uint8_t *)ptr, len, HAL_MAX_DELAY);
    return len;
}

void SystemClock_Config(void);

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    ADC_Init(ADC_SINGLE_SHOT_POLLING);
    MX_GPIO_Init();
    MX_USART2_UART_Init();

#if !ROBOT_TESTBENCH
    static uint8_t dummy_rx = 0;
    UART6_Init(115200, &dummy_rx);
#endif

    App_Init();
    App_Start();

    while (1)
    {
        App_Task();
    }
}