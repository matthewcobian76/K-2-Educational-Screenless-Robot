#pragma once
#include "stm32f4xx_hal.h"

/*
 * board_pins.h
 * ------------
 * ONE place to define what pins your robot uses.
 * When you move from Nucleo -> custom PCB, I mostly update this file.
 *
 */

// Stepper DIR/EN 
#define STEPPER_DIR_L_GPIO_Port   GPIOC
#define STEPPER_DIR_L_Pin         GPIO_PIN_0

#define STEPPER_DIR_R_GPIO_Port   GPIOC
#define STEPPER_DIR_R_Pin         GPIO_PIN_1

#define STEPPER_EN_GPIO_Port      GPIOC
#define STEPPER_EN_Pin            GPIO_PIN_2
#define STEPPER_EN_ACTIVE_LOW     1   // many drivers use EN low = enabled

// LEDs 
#define LED1_GPIO_Port            GPIOA
#define LED1_Pin                  GPIO_PIN_5

#define LED2_GPIO_Port            GPIOB
#define LED2_Pin                  GPIO_PIN_5

// External action button (EXTI) 
#define ACTION_BTN_GPIO_Port      GPIOA
#define ACTION_BTN_Pin            GPIO_PIN_0
#define ACTION_BTN_ACTIVE_LOW     1   // using pull-up, press -> 0

// ---------- USART6 (IR UART) ----------
/*
 * USART6 pins, wire IR receiver output to USART6_RX (PC7).
 * No pin macros needed here (HAL uses huart6).
 */

// ---------- Timer handles ----------
/*
 * Make sure to create htim1 and htim4 in tim.c / tim.h.
 */