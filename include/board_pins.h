#pragma once
#include "stm32f4xx_hal.h"

/*
 * board_pins.h
 * ------------
 * ONE place to define what pins your robot uses.
 *
 * NUCLEO-F411RE test-bench map (no shield required):
 *   - LD2 user LED        : PA5
 *   - ACTION button       : PA0  (CN8 / A0)
 *   - PROGRAM button      : PA1  (CN8 / A1)
 *   - IR receiver UART RX : PC7  (CN5 / D9, USART6_RX)
 *   - Speaker PWM         : PB6  (CN5 / D10, TIM4_CH1)
 *   - Optional LED2       : PB5  (CN9 / D4)
 *
 * Keep the GPIO names in code. The old shield numbering is no longer needed.
 */

/* -------------------- Build mode -------------------- */
#ifndef ROBOT_TESTBENCH
#define ROBOT_TESTBENCH         1   /* 1 = button-driven bench test, 0 = real hardware path */
#endif

#ifndef TESTBENCH_RANDOM_PROGRAM
#define TESTBENCH_RANDOM_PROGRAM 1  /* 1 = random 1..16 command program on each PROGRAM press */
#endif

/* -------------------- Stepper DIR/EN -------------------- */
#define STEPPER_DIR_L_GPIO_Port   GPIOC
#define STEPPER_DIR_L_Pin         GPIO_PIN_0

#define STEPPER_DIR_R_GPIO_Port   GPIOC
#define STEPPER_DIR_R_Pin         GPIO_PIN_1

#define STEPPER_EN_GPIO_Port      GPIOC
#define STEPPER_EN_Pin            GPIO_PIN_2
#define STEPPER_EN_ACTIVE_LOW     1   /* many drivers use EN low = enabled */

/* -------------------- LEDs -------------------- */
/* Built-in Nucleo user LED (LD2) */
#define LED1_GPIO_Port            GPIOA
#define LED1_Pin                  GPIO_PIN_5

#define RGB_LED_PRESENT         1

#define RGB_R_GPIO_Port         GPIOB
#define RGB_R_Pin               GPIO_PIN_5   // CN9 D4

#define RGB_G_GPIO_Port         GPIOB
#define RGB_G_Pin               GPIO_PIN_4   // CN9 D5

#define RGB_B_GPIO_Port         GPIOB
#define RGB_B_Pin               GPIO_PIN_10  // CN9 D6

/* Set this after checking your actual encoder part */
#define RGB_LED_COMMON_ANODE    1   /* 1 = common anode, 0 = common cathode */

/* -------------------- External buttons -------------------- */
/* ACTION / START button on CN8 / A0 */
#define ACTION_BTN_GPIO_Port      GPIOA
#define ACTION_BTN_Pin            GPIO_PIN_0
#define ACTION_BTN_ACTIVE_LOW     1   /* using pull-up, press -> 0 */

/* PROGRAM button on CN8 / A1 */
#define PROGRAM_BTN_GPIO_Port     GPIOA
#define PROGRAM_BTN_Pin           GPIO_PIN_1
#define PROGRAM_BTN_ACTIVE_LOW    1   /* using pull-up, press -> 0 */

/* -------------------- USART6 (IR UART) -------------------- */
/* Wire IR receiver output to USART6_RX on PC7 (CN5 / D9). */

/* -------------------- Timer handles -------------------- */
/*
 * For the final hardware path, make sure TIM1 / TIM4 exist in your CubeMX files.
 * The test-bench path does not require the real stepper or speaker timers to run.
 */
