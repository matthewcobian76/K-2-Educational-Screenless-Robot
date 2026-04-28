#include "gpio.h"
#include "board_pins.h"
#include "stm32f4xx_hal.h"

/*
 * gpio.c
 *
 * This file is responsible for configuring all GPIO pins used by the
 * final robot hardware.
 *
 * What gets configured here:
 *   - RGB LED outputs
 *   - the single combined action/program button
 *   - left and right ULN2003 motor driver inputs
 *   - PISO/chalkboard interface pins
 *   - MCP73871 charger status/control pins
 *
 * Important note:
 * This file only sets up GPIO direction/mode/default state.
 * It does NOT implement higher-level behavior. That happens in:
 *   - app.c
 *   - actuators.c
 *   - piso_program.c
 *   - uln2003.c
 */

void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* Enable the peripheral clocks for all GPIO ports used by the robot */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /*
     * RGB LED outputs
     *
     * The robot uses shared RGB control lines for both RGB LEDs.
     * These are ordinary push-pull outputs.
     *
     * We initialize them low here. Since the RGB LEDs are configured as
     * common-anode in board_pins.h, the higher-level actuator code is what
     * decides whether low means "on" or "off" for a given channel.
     */
    HAL_GPIO_WritePin(RGB_R_GPIO_Port, RGB_R_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(RGB_G_GPIO_Port, RGB_G_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(RGB_B_GPIO_Port, RGB_B_Pin, GPIO_PIN_RESET);

    GPIO_InitStruct.Pin = RGB_R_Pin | RGB_G_Pin | RGB_B_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /*
     * Combined action/program button
     *
     * Final hardware uses one button on PA0.
     * It is active-low and generates an interrupt on the falling edge.
     *
     * Falling-edge trigger means:
     *   idle state (pull-up)  = high
     *   button press          = low
     */
    GPIO_InitStruct.Pin = ACTION_BTN_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(ACTION_BTN_GPIO_Port, &GPIO_InitStruct);

    /*
     * Left ULN2003 motor driver inputs
     *
     * These 4 outputs drive the left motor's ULN2003 input pins.
     * Default state is all outputs low so the motor is off at startup.
     */
    HAL_GPIO_WritePin(GPIOC, ULN2003_L_IN1_Pin | ULN2003_L_IN2_Pin, GPIO_PIN_RESET);
    GPIO_InitStruct.Pin = ULN2003_L_IN1_Pin | ULN2003_L_IN2_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    HAL_GPIO_WritePin(GPIOA, ULN2003_L_IN3_Pin | ULN2003_L_IN4_Pin, GPIO_PIN_RESET);
    GPIO_InitStruct.Pin = ULN2003_L_IN3_Pin | ULN2003_L_IN4_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /*
     * Right ULN2003 motor driver inputs
     *
     * These 4 outputs drive the right motor's ULN2003 input pins.
     * Default state is all outputs low so the motor is off at startup.
     */
    HAL_GPIO_WritePin(GPIOB,
                      ULN2003_R_IN1_Pin | ULN2003_R_IN2_Pin |
                      ULN2003_R_IN3_Pin | ULN2003_R_IN4_Pin,
                      GPIO_PIN_RESET);

    GPIO_InitStruct.Pin = ULN2003_R_IN1_Pin | ULN2003_R_IN2_Pin |
                          ULN2003_R_IN3_Pin | ULN2003_R_IN4_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /*
     * PISO / chalkboard interface
     *
     * The robot actively drives:
     *   - PISO_CLK   : clock line for shifting out bits
     *   - PISO_SHLD  : shift/load control
     *
     * The robot reads:
     *   - PISO_DATA  : analog IR receiver signal on PC1
     *
     * Default states:
     *   CLK   = low
     *   SH/LD = high (shift mode)
     */
    HAL_GPIO_WritePin(PISO_CLK_GPIO_Port, PISO_CLK_Pin, GPIO_PIN_RESET);
    GPIO_InitStruct.Pin = PISO_CLK_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(PISO_CLK_GPIO_Port, &GPIO_InitStruct);

    HAL_GPIO_WritePin(PISO_SHLD_GPIO_Port, PISO_SHLD_Pin, GPIO_PIN_SET);
    GPIO_InitStruct.Pin = PISO_SHLD_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(PISO_SHLD_GPIO_Port, &GPIO_InitStruct);

    /*
     * PC1 is used as the analog input for the returned IR/PISO data.
     * piso_program.c samples this through the ADC and thresholds it into bits.
     */
    GPIO_InitStruct.Pin = PISO_DATA_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(PISO_DATA_GPIO_Port, &GPIO_InitStruct);

    /* 
     * MCP73871 charger interface
     * 
     * Status pins from the charger are inputs to the MCU.
     * CE is a control output from the MCU.
     *
     * PG / STAT1 / STAT2 are often open-drain on the charger side, so this
     * code uses pull-ups here unless external pull-ups are already present
     * in the hardware design.
     */
    GPIO_InitStruct.Pin = CHG_PG_Pin | CHG_STAT1_Pin | CHG_STAT2_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;   /* change to NOPULL if using external pull-ups */
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    /*
     * Set the charger-enable line to its default state before enabling
     * the output pin.
     */
#if CHG_CE_ACTIVE_HIGH
    HAL_GPIO_WritePin(CHG_CE_GPIO_Port, CHG_CE_Pin, GPIO_PIN_SET);
#else
    HAL_GPIO_WritePin(CHG_CE_GPIO_Port, CHG_CE_Pin, GPIO_PIN_RESET);
#endif

    GPIO_InitStruct.Pin = CHG_CE_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(CHG_CE_GPIO_Port, &GPIO_InitStruct);

    /* 
     * EXTI interrupt setup
     * 
     * Only EXTI0 is needed now because the final robot uses only the
     * single PA0 button. The old PA1 PROGRAM button path has been removed.
     */
    HAL_NVIC_SetPriority(EXTI0_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);
}

/*
 * EXTI line 0 interrupt handler
 *
 * This handler is triggered by the single combined button on PA0.
 * HAL_GPIO_EXTI_IRQHandler() passes control to HAL_GPIO_EXTI_Callback(),
 * which is implemented in app.c.
 */
void EXTI0_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(ACTION_BTN_Pin);
}