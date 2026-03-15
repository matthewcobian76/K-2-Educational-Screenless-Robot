#pragma once
#include <stdint.h>
#include "stm32f4xx_hal.h"

/*
 * stepper.c drives STEP/DIR style stepper drivers.
 *
 * It generates STEP pulses using TIM1 PWM on two channels (left/right),
 * and counts timer "update events" to stop after a target number of steps.
 *
 * This does NOT depend on microstepping or a specific driver brand.
 * It assumes the driver steps once per STEP pulse.
 */

void Stepper_Init(TIM_HandleTypeDef *htim, uint32_t ch_left, uint32_t ch_right);

void Stepper_SetStepFreqHz(uint32_t hz);

/*
 * Start a move:
 *   steps = number of pulses to output. If steps==0 => run continuously.
 *   dir_left / dir_right: 0=forward, 1=reverse (you can define however you want)
 */
void Stepper_Move(uint32_t steps, uint8_t dir_left, uint8_t dir_right);

void Stepper_Stop(void);
uint8_t Stepper_IsBusy(void);

// call this from HAL_TIM_PeriodElapsedCallback
void Stepper_OnTimerUpdate(TIM_HandleTypeDef *htim);