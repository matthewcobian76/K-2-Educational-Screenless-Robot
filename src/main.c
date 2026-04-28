#include "BOARD.h"
#include "gpio.h"
#include "app.h"
#include "Adc.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_gpio.h"
#include "stm32f4xx_ll_gpio.h"
#include "stm32f4xx_hal_gpio_ex.h"

/*
 * main.c
 *
 * This is the top-level entry point for the robot firmware.
 *
 * Responsibilities of this file:
 *   1. Initialize the MCU and system clock
 *   2. Initialize low-level hardware needed at startup
 *   3. Initialize the application layer
 *   4. Repeatedly run the application task loop forever
 *
 * Final robot architecture reflected here:
 *   - GPIO is used for RGB LEDs, button input, ULN2003 motor outputs,
 *     PISO control lines, and charger interface signals
 *   - ADC is used to sample the IR/PISO data input on PC1
 *   - USART2 is kept as a debug serial port for printf output
 *   - The old UART6 IR parser path is no longer part of the final design
 */

UART_HandleTypeDef huart2;

/*
 * Configure USART2 on PA2 / PA3 for debug output.
 *
 * This is useful during development so printf() messages can be viewed
 * in a serial terminal without affecting the final robot logic.
 */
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

/*
 * Retarget printf() to USART2 so normal printf calls print to the
 * debug serial terminal.
 */
int _write(int file, char *ptr, int len)
{
    (void)file;
    HAL_UART_Transmit(&huart2, (uint8_t *)ptr, len, HAL_MAX_DELAY);
    return len;
}

/* Provided elsewhere in the project / CubeMX-generated system code */
void SystemClock_Config(void);

int main(void)
{
    /*
     * HAL_Init() sets up the STM32 HAL library and basic MCU state.
     * SystemClock_Config() then establishes the clock tree used by the MCU.
     */
    HAL_Init();
    SystemClock_Config();

    /*
     * Initialize low-level hardware needed before the application starts.
     *
     * ADC:
     *   Used for reading the PISO/IR analog data path on PC1.
     *
     * GPIO:
     *   Sets up the final robot pins such as LEDs, button input,
     *   ULN2003 motor outputs, and PISO control lines.
     *
     * USART2:
     *   Used only for debug prints during development.
     */
    ADC_Init(ADC_SINGLE_SHOT_POLLING);
    MX_GPIO_Init();
    MX_USART2_UART_Init();

    /*
     * Initialize and start the higher-level robot application.
     *
     * App_Init():
     *   sets up software state, FSM, executor, actuators, etc.
     *
     * App_Start():
     *   reserved for any post-init startup behavior needed by the app layer.
     */
    App_Init();
    App_Start();

    /*
     * Main superloop:
     * repeatedly run the application task forever.
     *
     * The application layer handles:
     *   - button events
     *   - PISO/chalkboard program capture
     *   - FSM transitions
     *   - executor timing
     *   - ULN2003 motor stepping service
     */
    while (1)
    {
        App_Task();
    }
}