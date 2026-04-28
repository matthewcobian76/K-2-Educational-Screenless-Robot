#pragma once
#include <stdint.h>
#include "app_fsm.h"

/*
 * actuators.h
 *
 * High-level hardware control interface for the robot.
 *
 * This module is the only layer that should directly drive:
 *   - dual ULN2003 motor outputs
 *   - RGB state LEDs
 *   - speaker output (if enabled)
 *
 * The rest of the application should request actions through this API
 * instead of touching GPIO hardware directly.
 */

void Actuators_Init(void);
void Actuators_SetIndicator(RobotState_t st);

/*
 * Periodic actuator service.
 *
 * Right now this is mainly used to keep the RGB LED blink/flash policy
 * updated over time.
 */
void Actuators_Task(void);

/*
 * Starts a temporary red warning flash used when the user presses the button
 * but no valid new program is detected and no stored program is available.
 */
void Actuators_NotifyNoProgramFlash(void);

/* Global stop helpers */
void Actuators_StopAll(void);
void Actuators_StopMotion(void);

/*
 * Motion actions
 *
 * Note:
 * The 'steps' parameter is kept only for interface compatibility with the
 * earlier design. In the final ULN2003-based robot, motion duration is
 * controlled by executor timing rather than step counts.
 */
void Actuators_Forward(uint32_t steps);
void Actuators_TurnLeft90(uint32_t steps);
void Actuators_TurnRight90(uint32_t steps);
void Actuators_Spin(uint32_t steps);

/* Non-motion actions */
void Actuators_LedPatternA(uint8_t param);
void Actuators_LedPatternB(uint8_t param);
void Actuators_BeepStart(uint8_t param);
void Actuators_BeepStop(void);

/*
 * Visual helper functions
 *
 * Some of these remain as compatibility hooks even if the final hardware
 * no longer uses the original debug LED behavior.
 */
void Actuators_ShowOpcode(uint8_t opcode);
void Actuators_SetCommandColor(uint8_t opcode);
void Actuators_RestoreStateColor(void);
void Actuators_ShowBasicCommand(uint8_t opcode);