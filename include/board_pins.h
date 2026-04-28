#pragma once
#include "stm32f4xx_hal.h"

/*
 * board_pins.h
 *
 * Central pin map for the FINAL robot hardware.
 *
 * This file is meant to be the single place where the physical wiring of the
 * robot is described in code. Other files should refer to these symbolic pin
 * names instead of hard-coding GPIO ports and pins directly.
 *
 * Final hardware decisions reflected here:
 *   - One combined button on PA0
 *   - PISO/chalkboard programming interface:
 *       PA10 = clock output
 *       PB3  = shift/load output
 *       PC1  = analog IR data input
 *   - Two ULN2003 motor driver sections:
 *       one for the left motor, one for the right motor
 *   - RGB LEDs used for robot state / feedback
 *   - Optional speaker output on PB6
 *   - MCP73871 charger-status/control pins on GPIOC
 *
 * Reserved bring-up/debug pins:
 *   PA13 = SWDIO
 *   PA14 = SWCLK
 *   NRST = hardware reset
 *   BOOT0 = boot/recovery strap
 *
 * Important board-level power notes:
 *   VDD, VDDA  -> 3.3V rail
 *   VSS, VSSA  -> GND
 *   VBAT       -> 3.3V if no backup battery is used
 *   VCAP_1     -> capacitor to GND (not a GPIO pin)
 */

/* Build mode */
/*
 * Keep this define for compatibility while the project is being converted
 * file-by-file. Final code should behave the same in either case once the
 * transition is complete.
 */
#ifndef ROBOT_TESTBENCH
#define ROBOT_TESTBENCH  0
#endif

/* User input */
/*
 * Combined action/program button.
 *
 * Active-low means:
 *   not pressed = logic 1
 *   pressed     = logic 0
 *
 * Use an internal or external pull-up as appropriate.
 */
#define ACTION_BTN_GPIO_Port      GPIOA
#define ACTION_BTN_Pin            GPIO_PIN_0
#define ACTION_BTN_ACTIVE_LOW     1

/* PISO / chalkboard interface */
/*
 * The robot drives the chalkboard/PISO control lines and reads the returned
 * serial bitstream through the IR receiver path.
 *
 * Signal meanings:
 *   PISO_CLK   - clocks one bit out of the shift-register chain
 *   PISO_SHLD  - selects SHIFT vs LOAD mode on the PISO
 *   PISO_DATA  - analog IR receiver signal sampled by the robot
 *
 * Current implementation reads the IR signal through the ADC on PC1 and then
 * thresholds that reading into a 0 or 1 bit.
 */
#define PISO_CLK_GPIO_Port        GPIOA
#define PISO_CLK_Pin              GPIO_PIN_10

#define PISO_SHLD_GPIO_Port       GPIOB
#define PISO_SHLD_Pin             GPIO_PIN_3

#define PISO_DATA_GPIO_Port       GPIOC
#define PISO_DATA_Pin             GPIO_PIN_1

/* Total number of serial bits expected from the chalkboard interface */
#define PISO_BIT_COUNT            16u

/* ADC threshold used to decide whether a sampled bit is 0 or 1 */
#define PISO_ADC_THRESHOLD        1800u

/* Dual ULN2003 motor drive */
/*
 * Left motor coil-control outputs.
 * These four pins drive the inputs of the left ULN2003 section.
 */
#define ULN2003_L_IN1_GPIO_Port   GPIOC
#define ULN2003_L_IN1_Pin         GPIO_PIN_8

#define ULN2003_L_IN2_GPIO_Port   GPIOC
#define ULN2003_L_IN2_Pin         GPIO_PIN_9

#define ULN2003_L_IN3_GPIO_Port   GPIOA
#define ULN2003_L_IN3_Pin         GPIO_PIN_8

#define ULN2003_L_IN4_GPIO_Port   GPIOA
#define ULN2003_L_IN4_Pin         GPIO_PIN_9

/*
 * Right motor coil-control outputs.
 * These four pins drive the inputs of the right ULN2003 section.
 */
#define ULN2003_R_IN1_GPIO_Port   GPIOB
#define ULN2003_R_IN1_Pin         GPIO_PIN_12

#define ULN2003_R_IN2_GPIO_Port   GPIOB
#define ULN2003_R_IN2_Pin         GPIO_PIN_13

#define ULN2003_R_IN3_GPIO_Port   GPIOB
#define ULN2003_R_IN3_Pin         GPIO_PIN_14

#define ULN2003_R_IN4_GPIO_Port   GPIOB
#define ULN2003_R_IN4_Pin         GPIO_PIN_15

/* RGB state LEDs */
/*
 * Two RGB LEDs on the robot always mirror each other, so they share the same
 * three control nets.
 *
 * Current hardware plan assumes common-anode RGB LEDs:
 *   channel ON  -> drive MCU pin low
 *   channel OFF -> drive MCU pin high
 */
#define RGB_LED_PRESENT           1
#define RGB_LED_COMMON_ANODE      1   /* 1 = common anode, 0 = common cathode */

#define RGB_R_GPIO_Port           GPIOB
#define RGB_R_Pin                 GPIO_PIN_5

#define RGB_G_GPIO_Port           GPIOB
#define RGB_G_Pin                 GPIO_PIN_4

#define RGB_B_GPIO_Port           GPIOB
#define RGB_B_Pin                 GPIO_PIN_10

/* Optional speaker */
/*
 * PB6 is reserved for a future PWM-driven speaker/buzzer path.
 * If the speaker is removed from the final hardware, code can check
 * SPEAKER_PRESENT before using it.
 */
#define SPEAKER_PRESENT           1

#define SPKR_GPIO_Port            GPIOB
#define SPKR_Pin                  GPIO_PIN_6

/* MCP73871 charger interface */
/*
 * Charger/Power-management interface pins.
 *
 * Suggested usage:
 *   CHG_PG    - charger power-good status input to MCU
 *   CHG_STAT1 - charger / low-battery status input to MCU
 *   CHG_STAT2 - charger status input to MCU
 *   CHG_CE    - charge-enable output from MCU
 *
 * PG / STAT1 / STAT2 are open-drain outputs on the charger side, so they
 * require pull-ups somewhere in the hardware design.
 */
#define CHG_PG_GPIO_Port          GPIOC
#define CHG_PG_Pin                GPIO_PIN_0

#define CHG_STAT1_GPIO_Port       GPIOC
#define CHG_STAT1_Pin             GPIO_PIN_2

#define CHG_STAT2_GPIO_Port       GPIOC
#define CHG_STAT2_Pin             GPIO_PIN_3

#define CHG_CE_GPIO_Port          GPIOC
#define CHG_CE_Pin                GPIO_PIN_6

/* 1 means driving CE high enables the charger */
#define CHG_CE_ACTIVE_HIGH        1

/* Optional debug UART */
/*
 * If you keep debug serial prints during bring-up:
 *   PA2 = USART2_TX
 *   PA3 = USART2_RX
 *
 * These are not otherwise used by the final robot logic.
 */