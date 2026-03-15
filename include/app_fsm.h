#pragma once
#include <stdint.h>

/*
 * app_fsm.c implements my visual FSM:
 *
 *   INIT -> IDLE_EMPTY
 *   IDLE_EMPTY -> PROGRAMMING on IR/UART activity
 *   PROGRAMMING -> IDLE_PROGRAMMED on valid program packet
 *   PROGRAMMING -> IDLE_EMPTY on disconnect before packet done (or error)
 *   IDLE_PROGRAMMED -> ACTION on button press
 *   ACTION -> IDLE_PROGRAMMED when executor finishes
 *   Any state -> ERROR on program fail / serious fault
 *   RESET -> INIT
 */

typedef enum {
    ST_INIT = 0,
    ST_IDLE_EMPTY,
    ST_PROGRAMMING,
    ST_IDLE_PROGRAMMED,
    ST_ACTION,
    ST_ERROR
} RobotState_t;

typedef enum {
    EV_NONE = 0,
    EV_INIT_DONE,

    // IR/UART related
    EV_UART_ACTIVITY,     // any byte received recently
    EV_PROGRAM_OK,        // full valid packet received
    EV_PROGRAM_FAIL,      // framing/checksum failure (optional transition to ERROR)
    EV_IR_DISCONNECT,     // no UART activity for timeout

    // Button / action
    EV_ACTION_BUTTON,
    EV_ACTION_DONE,

    // Global
    EV_RESET
} FsmEvent_t;

void AppFSM_Init(void);
void AppFSM_Dispatch(FsmEvent_t ev);
RobotState_t AppFSM_GetState(void);