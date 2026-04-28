#include "app_fsm.h"
#include "actuators.h"
#include "executor.h"

/*
 * app_fsm.c
 *
 * This file implements the robot's high-level finite state machine.
 *
 * The FSM is responsible for controlling the robot's major operating modes:
 *
 *   ST_INIT
 *      Initial startup / reset state
 *
 *   ST_IDLE_EMPTY
 *      No valid stored program exists yet
 *
 *   ST_PROGRAMMING
 *      A new program is being captured/loaded from the chalkboard/PISO path
 *
 *   ST_IDLE_PROGRAMMED
 *      A valid program is stored and waiting to be executed
 *
 *   ST_ACTION
 *      The stored program is actively being executed
 *
 *   ST_ERROR
 *      An error occurred during program capture/load
 *
 * Final design note:
 * This project originally used event names tied to UART/IR framing.
 * Those names are being kept for compatibility, but the real final behavior is:
 *
 *   EV_UART_ACTIVITY  -> really means "program activity detected"
 *   EV_IR_DISCONNECT  -> legacy / not used in the final PISO-based flow
 */

static volatile RobotState_t s_state = ST_INIT;

/*
 * EnterState()
 *
 * Runs the side effects associated with entering a new state.
 *
 * This is where we:
 *   - stop motion when appropriate
 *   - update RGB state indication
 *   - reset the executor when needed
 *   - start program execution when entering ACTION
 */
static void EnterState(RobotState_t st)
{
    switch (st) {
        case ST_INIT:
            /*
             * Reset-like state used at startup and when recovering from error.
             * Stop all outputs, clear executor runtime state, and show INIT color.
             *
             * Note:
             * The actual program buffer ownership/load logic is handled in app.c
             * and executor.c, not directly here.
             */
            Actuators_StopAll();
            Executor_Reset();
            Actuators_SetIndicator(st);
            break;

        case ST_IDLE_EMPTY:
            /*
             * Robot is powered and ready, but there is no valid stored program.
             * It waits here until a new program capture begins.
             */
            Actuators_StopAll();
            Actuators_SetIndicator(st);
            break;

        case ST_PROGRAMMING:
            /*
             * In the final design, this is no longer a long UART streaming state.
             * Instead, it represents a brief "capture and store a program" stage
             * driven by the chalkboard/PISO read path.
             */
            Actuators_StopAll();
            Actuators_SetIndicator(st);
            break;

        case ST_IDLE_PROGRAMMED:
            /*
             * A valid program is stored and ready to execute.
             * The robot is idle, waiting for the user to press the button to run it.
             */
            Actuators_StopAll();
            Actuators_SetIndicator(st);
            break;

        case ST_ACTION:
            /*
             * Begin executing the currently stored command program.
             * executor.c handles stepping through the command list over time.
             */
            Actuators_SetIndicator(st);
            Executor_Start();
            break;

        case ST_ERROR:
            /*
             * Program capture or decode failed.
             * The robot stops motion and shows the error indication.
             *
             * Recovery is currently handled by app.c posting EV_RESET before
             * retrying a new program capture.
             */
            Actuators_StopAll();
            Actuators_SetIndicator(st);
            break;

        default:
            break;
    }
}

/*
 * ExitState()
 *
 * Runs the side effects associated with leaving a state.
 *
 * For safety, we always stop motion whenever leaving a state so the robot
 * does not accidentally continue moving across state transitions.
 */
static void ExitState(RobotState_t st)
{
    (void)st;
    Actuators_StopMotion();
}

/*
 * AppFSM_Init()
 *
 * Initializes the FSM to the startup state and runs that state's entry logic.
 */
void AppFSM_Init(void)
{
    s_state = ST_INIT;
    EnterState(s_state);
}

/*
 * AppFSM_GetState()
 *
 * Returns the current FSM state.
 *
 * app.c uses this to decide how a button press should be interpreted.
 */
RobotState_t AppFSM_GetState(void)
{
    return s_state;
}

/*
 * AppFSM_Dispatch()
 *
 * Main event dispatcher for the robot state machine.
 *
 * app.c posts events here to drive the robot through its major modes.
 */
void AppFSM_Dispatch(FsmEvent_t ev)
{
    /*
     * Global reset handling:
     * regardless of current state, EV_RESET forces the FSM back to ST_INIT.
     */
    if (ev == EV_RESET) {
        ExitState(s_state);
        s_state = ST_INIT;
        EnterState(s_state);
        return;
    }

    switch (s_state) {
        case ST_INIT:
            /*
             * Startup completes immediately once the app layer posts EV_INIT_DONE.
             */
            if (ev == EV_INIT_DONE) {
                ExitState(s_state);
                s_state = ST_IDLE_EMPTY;
                EnterState(s_state);
            }
            break;

        case ST_IDLE_EMPTY:
            /*
             * Compatibility note:
             * EV_UART_ACTIVITY is still the event name used by the rest of the
             * codebase, but in the final design it now means:
             *   "new program activity has started"
             *
             * In practice, app.c posts this when a valid chalkboard/PISO capture
             * is underway.
             */
            if (ev == EV_UART_ACTIVITY) {
                ExitState(s_state);
                s_state = ST_PROGRAMMING;
                EnterState(s_state);
            }
            break;

        case ST_PROGRAMMING:
            /*
             * If a valid program capture succeeds, the robot now has a stored
             * program and can move into the programmed idle state.
             *
             * If capture/decode fails, move into the error state.
             *
             * EV_IR_DISCONNECT is intentionally not used anymore in the final
             * PISO-based design.
             */
            if (ev == EV_PROGRAM_OK) {
                ExitState(s_state);
                s_state = ST_IDLE_PROGRAMMED;
                EnterState(s_state);
            } else if (ev == EV_PROGRAM_FAIL) {
                ExitState(s_state);
                s_state = ST_ERROR;
                EnterState(s_state);
            }
            break;

        case ST_IDLE_PROGRAMMED:
            /*
             * If the user presses the button and no new valid program is found,
             * app.c interprets that as a request to execute the stored program
             * and posts EV_ACTION_BUTTON.
             *
             * If a new program-capture attempt begins, app.c posts
             * EV_UART_ACTIVITY again, which means "start reprogramming."
             */
            if (ev == EV_ACTION_BUTTON) {
                ExitState(s_state);
                s_state = ST_ACTION;
                EnterState(s_state);
            } else if (ev == EV_UART_ACTIVITY) {
                ExitState(s_state);
                s_state = ST_PROGRAMMING;
                EnterState(s_state);
            }
            break;

        case ST_ACTION:
            /*
             * executor.c runs the stored program while in ACTION.
             * Once the executor reports completion, return to the
             * programmed idle state so the same stored program can be
             * run again later if desired.
             */
            if (ev == EV_ACTION_DONE) {
                ExitState(s_state);
                s_state = ST_IDLE_PROGRAMMED;
                EnterState(s_state);
            }
            break;

        case ST_ERROR:
            /*
             * Error handling is intentionally simple for now.
             * app.c is expected to post EV_RESET before retrying a new program
             * capture so the robot cleanly returns through ST_INIT.
             */
            break;

        default:
            break;
    }
}