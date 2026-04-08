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

/* -------------------- Command LEDs -------------------- */
/* Active-high external LEDs:
 * MCU pin -> resistor -> LED anode, LED cathode -> GND
 */

#define CMD_FWD_GPIO_Port      GPIOA
#define CMD_FWD_Pin            GPIO_PIN_7

#define CMD_LEFT_GPIO_Port     GPIOA
#define CMD_LEFT_Pin           GPIO_PIN_6

#define CMD_RIGHT_GPIO_Port    GPIOA
#define CMD_RIGHT_Pin          GPIO_PIN_4

#define CMD_NOP_GPIO_Port      GPIOB
#define CMD_NOP_Pin            GPIO_PIN_0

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


 /* -------------------- ULN2003 single-motor test bench -------------------- */
#define ULN2003_IN1_GPIO_Port   GPIOC
#define ULN2003_IN1_Pin         GPIO_PIN_8

#define ULN2003_IN2_GPIO_Port   GPIOC
#define ULN2003_IN2_Pin         GPIO_PIN_9

#define ULN2003_IN3_GPIO_Port   GPIOA
#define ULN2003_IN3_Pin         GPIO_PIN_8

#define ULN2003_IN4_GPIO_Port   GPIOA
#define ULN2003_IN4_Pin         GPIO_PIN_9


/* -------------------- PISO / IR programming interface -------------------- */
#define PISO_CLK_GPIO_Port      GPIOA
#define PISO_CLK_Pin            GPIO_PIN_10   /* D2 */

#define PISO_SHLD_GPIO_Port     GPIOB
#define PISO_SHLD_Pin           GPIO_PIN_3    /* D3 */

#define PISO_IR_GPIO_Port       GPIOC
#define PISO_IR_Pin             GPIO_PIN_1    /* A4, ADC input */

#define PISO_BIT_COUNT          16u
#define PISO_ADC_THRESHOLD      1800u   /* starting guess; tune later */