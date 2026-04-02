#include "BOARD.h"
#include "stm32f4xx_ll_gpio.h"
#include "gpio.h"
#include "stm32f4xx_hal_gpio_ex.h"
#include "app.h"
#include "stm32f4xx_hal_gpio.h"
#include "board_pins.h"

#if !ROBOT_TESTBENCH
#include "Uart.h"
#endif

void SystemClock_Config(void);

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();

#if !ROBOT_TESTBENCH
    MX_USART6_UART_Init();
#endif

    App_Init();
    App_Start();

    while (1)
    {
        App_Task();
    }
}