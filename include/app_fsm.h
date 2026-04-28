#pragma once
#include <stdint.h>

/*
 * app_fsm.h
 *
 * Robot high-level state machine.
 *
 * Final intended flow:
 *   INIT -> IDLE_EMPTY
 *   IDLE_EMPTY -> PROGRAMMING when a new program capture begins
 *   PROGRAMMING -> IDLE_PROGRAMMED when a valid program is stored
 *   PROGRAMMING -> ERROR on capture/decode failure
 *   IDLE_PROGRAMMED -> ACTION on button press when no new program is present
 *   ACTION -> IDLE_PROGRAMMED when execution completes
 *   RESET -> INIT
 *
 * Compatibility note:
 *   EV_UART_ACTIVITY is still kept as an event name for now, but in the
 *   final PISO-based design it really means "program activity detected",
 *   not literal UART traffic.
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

    /* Program capture / load events */
    EV_UART_ACTIVITY,   /* compatibility name: really "program activity" */
    EV_PROGRAM_OK,
    EV_PROGRAM_FAIL,
    EV_IR_DISCONNECT,   /* retained for compatibility; not used in final flow */

    /* Button / action events */
    EV_ACTION_BUTTON,
    EV_ACTION_DONE,

    /* Global control */
    EV_RESET
} FsmEvent_t;

void AppFSM_Init(void);
void AppFSM_Dispatch(FsmEvent_t ev);
RobotState_t AppFSM_GetState(void);