#include "app_fsm.h"
#include "actuators.h"
#include "ir_proto.h"
#include "executor.h"

static volatile RobotState_t s_state = ST_INIT;

static void EnterState(RobotState_t st)
{
    switch (st) {
        case ST_INIT:
            // This is where "clear memory" happens.
            Actuators_StopAll();
            IRProto_Reset();
            Executor_Reset();
            Actuators_SetIndicator(st);
            break;

        case ST_IDLE_EMPTY:
            Actuators_StopAll();
            Actuators_SetIndicator(st);
            break;

        case ST_PROGRAMMING:
            Actuators_StopAll();
            IRProto_Reset();            // start fresh capture
            Actuators_SetIndicator(st);
            break;

        case ST_IDLE_PROGRAMMED:
            Actuators_StopAll();
            Actuators_SetIndicator(st);
            break;

        case ST_ACTION:
            Actuators_SetIndicator(st);
            Executor_Start();           // start running the stored 16-command program
            break;

        case ST_ERROR:
            Actuators_StopAll();
            Actuators_SetIndicator(st);
            break;

        default:
            break;
    }
}

static void ExitState(RobotState_t st)
{
    (void)st;
    // Safety: anytime we exit a state, ensure motion is stopped.
    Actuators_StopMotion();
}

void AppFSM_Init(void)
{
    s_state = ST_INIT;
    EnterState(s_state);
}

RobotState_t AppFSM_GetState(void)
{
    return s_state;
}

void AppFSM_Dispatch(FsmEvent_t ev)
{
    // Global reset
    if (ev == EV_RESET) {
        ExitState(s_state);
        s_state = ST_INIT;
        EnterState(s_state);
        return;
    }

    switch (s_state) {
        case ST_INIT:
            if (ev == EV_INIT_DONE) {
                ExitState(s_state);
                s_state = ST_IDLE_EMPTY;
                EnterState(s_state);
            }
            break;

        case ST_IDLE_EMPTY:
            if (ev == EV_UART_ACTIVITY) {
                ExitState(s_state);
                s_state = ST_PROGRAMMING;
                EnterState(s_state);
            }
            break;

        case ST_PROGRAMMING:
            if (ev == EV_PROGRAM_OK) {
                ExitState(s_state);
                s_state = ST_IDLE_PROGRAMMED;
                EnterState(s_state);
            } else if (ev == EV_IR_DISCONNECT) {
                // disconnected before a full valid program arrived
                ExitState(s_state);
                s_state = ST_IDLE_EMPTY;
                EnterState(s_state);
            } else if (ev == EV_PROGRAM_FAIL) {
                ExitState(s_state);
                s_state = ST_ERROR;
                EnterState(s_state);
            }
            break;

        case ST_IDLE_PROGRAMMED:
            if (ev == EV_ACTION_BUTTON) {
                ExitState(s_state);
                s_state = ST_ACTION;
                EnterState(s_state);
            } else if (ev == EV_UART_ACTIVITY) {
                // re-docked and reprogramming
                ExitState(s_state);
                s_state = ST_PROGRAMMING;
                EnterState(s_state);
            }
            break;

        case ST_ACTION:
            if (ev == EV_ACTION_DONE) {
                ExitState(s_state);
                s_state = ST_IDLE_PROGRAMMED;
                EnterState(s_state);
            }
            break;

        case ST_ERROR:
            // Simplest behavior: require reset to recover
            // could also allow EV_UART_ACTIVITY to go to PROGRAMMING... not sure to do that or not
            break;

        default:
            break;
    }
}