#pragma once
#include <stdint.h>

/*
 * Dual-ULN2003 motor driver interface
 *
 * Direction convention:
 *   +1 = advance forward through the phase table
 *   -1 = advance backward through the phase table
 *    0 = motor off
 */

void ULN2003_Init(void);
void ULN2003_StartDrive(int8_t left_dir, int8_t right_dir);
void ULN2003_StopAll(void);
void ULN2003_Task(void);

/* Optional legacy wrappers so old code will not immediately break */
void ULN2003_StartCW(void);
void ULN2003_StartCCW(void);
void ULN2003_Stop(void);