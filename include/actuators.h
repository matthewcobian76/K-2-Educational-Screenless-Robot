#pragma once
#include <stdint.h>
#include "app_fsm.h"

/*
 * actuators.c is the only place that should touch real hardware outputs:
 *  - steppers (via stepper.c)
 *  - LEDs
 *  - speaker PWM
 *
 * The rest of your app calls these "high-level" actions.
 */

void Actuators_Init(void);
void Actuators_SetIndicator(RobotState_t st);

void Actuators_StopAll(void);
void Actuators_StopMotion(void);

// Motion actions (step-based, tuned later)
void Actuators_Forward(uint32_t steps);
void Actuators_TurnLeft90(uint32_t steps);
void Actuators_TurnRight90(uint32_t steps);
void Actuators_Spin(uint32_t steps);

// Non-motion
void Actuators_LedPatternA(uint8_t param);
void Actuators_LedPatternB(uint8_t param);
void Actuators_BeepStart(uint8_t param);
void Actuators_BeepStop(void);

void Actuators_ShowOpcode(uint8_t opcode);
void Actuators_SetCommandColor(uint8_t opcode);
void Actuators_RestoreStateColor(void);
void Actuators_ShowBasicCommand(uint8_t opcode);