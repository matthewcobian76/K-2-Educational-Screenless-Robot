#include "gpio.h"
#include "board_pins.h"
#include "stm32f4xx_hal.h"

void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    // LED1 / LD2 on PA5
    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
    GPIO_InitStruct.Pin = LED1_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED1_GPIO_Port, &GPIO_InitStruct);

    // RGB pins
    HAL_GPIO_WritePin(RGB_R_GPIO_Port, RGB_R_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(RGB_G_GPIO_Port, RGB_G_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(RGB_B_GPIO_Port, RGB_B_Pin, GPIO_PIN_RESET);

    GPIO_InitStruct.Pin = RGB_R_Pin | RGB_G_Pin | RGB_B_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    // Command LEDs on GPIOA: FWD, LEFT, RIGHT
    HAL_GPIO_WritePin(GPIOA, CMD_FWD_Pin | CMD_LEFT_Pin | CMD_RIGHT_Pin, GPIO_PIN_RESET);
    GPIO_InitStruct.Pin = CMD_FWD_Pin | CMD_LEFT_Pin | CMD_RIGHT_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    // Command LED on GPIOB: NOP
    HAL_GPIO_WritePin(CMD_NOP_GPIO_Port, CMD_NOP_Pin, GPIO_PIN_RESET);
    GPIO_InitStruct.Pin = CMD_NOP_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(CMD_NOP_GPIO_Port, &GPIO_InitStruct);

    // ACTION button: PA0, active low, falling-edge EXTI
    GPIO_InitStruct.Pin = ACTION_BTN_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(ACTION_BTN_GPIO_Port, &GPIO_InitStruct);

    // PROGRAM button: PA1, active low, falling-edge EXTI
    GPIO_InitStruct.Pin = PROGRAM_BTN_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(PROGRAM_BTN_GPIO_Port, &GPIO_InitStruct);


    // ULN2003 motor pins: PC8, PC9, PA8, PA9
    HAL_GPIO_WritePin(GPIOC, ULN2003_IN1_Pin | ULN2003_IN2_Pin, GPIO_PIN_RESET);
    GPIO_InitStruct.Pin = ULN2003_IN1_Pin | ULN2003_IN2_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    HAL_GPIO_WritePin(GPIOA, ULN2003_IN3_Pin | ULN2003_IN4_Pin, GPIO_PIN_RESET);
    GPIO_InitStruct.Pin = ULN2003_IN3_Pin | ULN2003_IN4_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

        /* PISO clock output: default low */
    HAL_GPIO_WritePin(PISO_CLK_GPIO_Port, PISO_CLK_Pin, GPIO_PIN_RESET);
    GPIO_InitStruct.Pin = PISO_CLK_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(PISO_CLK_GPIO_Port, &GPIO_InitStruct);

    /* PISO SH/LD output: default high = shift mode */
    HAL_GPIO_WritePin(PISO_SHLD_GPIO_Port, PISO_SHLD_Pin, GPIO_PIN_SET);
    GPIO_InitStruct.Pin = PISO_SHLD_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(PISO_SHLD_GPIO_Port, &GPIO_InitStruct);

    /* IR receiver analog input */
    GPIO_InitStruct.Pin = PISO_IR_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(PISO_IR_GPIO_Port, &GPIO_InitStruct);

    HAL_NVIC_SetPriority(EXTI0_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);

    HAL_NVIC_SetPriority(EXTI1_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(EXTI1_IRQn);
}

void EXTI0_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0);
}

void EXTI1_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_1);
}