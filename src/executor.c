#include "executor.h"
#include "actuators.h"

#include <stdio.h>
#include <stdint.h>

/*
 * executor.c
 *
 * This file runs the stored command program while the robot is in ST_ACTION.
 *
 * Final execution model:
 *   - The executor owns a local copy of the command list.
 *   - One command is active at a time.
 *   - Each command runs for a time duration.
 *   - App_Task() calls Executor_Tick10ms() every 10 ms while in ACTION state.
 *   - When the final command completes, the executor reports "done" so the
 *     FSM can return to ST_IDLE_PROGRAMMED.
 *
 * Important final-design note:
 * The older version of this file supported:
 *   - a ROBOT_TESTBENCH split
 *   - a STEP/DIR-style motion path
 *   - waiting on Stepper_IsBusy()
 *
 * The final robot no longer uses that architecture.
 * Motion is now time-based and the dual ULN2003 stepping is serviced by
 * ULN2003_Task() elsewhere in the application loop.
 */

/*
 * Timing constants
 *
 * These are first-pass timing values for how long each command should run.
 * They will likely need tuning on the real robot once both motors are mounted.
 *
 * NOP_MS_DEFAULT:
 *   Visible pause for a NOP command.
 *
 * FWD_MS_UNIT:
 *   Base forward motion time for param = 1.
 *
 * TURN_MS_90:
 *   Approximate time for a 90-degree pivot turn.
 *
 * SPIN_MS_360:
 *   Approximate time for a full spin in place.
 *
 * LED_MS_DEFAULT / BEEP_MS_DEFAULT:
 *   Default durations for non-motion actions.
 */
#define NOP_MS_DEFAULT      400u
#define FWD_MS_UNIT        3000u
#define TURN_MS_90         1800u
#define SPIN_MS_360        3600u

#define LED_MS_DEFAULT      700u
#define BEEP_MS_DEFAULT     600u

/*
 * Executor state
 *
 * prog:
 *   Local copy of the currently loaded program.
 *
 * prog_len:
 *   Number of valid commands currently loaded.
 *
 * i_cmd:
 *   Index of the command currently being executed.
 *
 * remaining_ms:
 *   Time left for the active command.
 */
static Cmd prog[MAX_CMDS];
static uint8_t prog_len = MAX_CMDS;
static uint8_t i_cmd = 0;

/* Time remaining for the current command */
static int32_t remaining_ms = 0;

/*
 * scale_ms()
 *
 * Uses the command parameter as a multiplier.
 *
 * If param == 0, treat it as 1 so commands still produce a visible action.
 */
static int32_t scale_ms(uint32_t base, uint8_t param)
{
    uint32_t k = (param == 0u) ? 1u : (uint32_t)param;
    return (int32_t)(base * k);
}

/*
 * Executor_Reset()
 *
 * Clears the stored local program and resets executor runtime state.
 *
 * This is used when the robot enters ST_INIT.
 */
void Executor_Reset(void)
{
    for (int i = 0; i < MAX_CMDS; i++) {
        prog[i].op = 0u;
        prog[i].param = 0u;
    }

    prog_len = MAX_CMDS;
    i_cmd = 0u;
    remaining_ms = 0;
}

/*
 * Executor_Load()
 *
 * Copies a new command program into the executor.
 *
 * app.c calls this after a valid program has been captured from the
 * chalkboard/PISO interface.
 */
void Executor_Load(const Cmd *cmds, uint8_t n)
{
    if (n > MAX_CMDS) n = MAX_CMDS;

    prog_len = n;

    for (uint8_t i = 0; i < prog_len; i++) {
        prog[i] = cmds[i];
    }

    /* Clear any unused tail entries for safety/debug clarity */
    for (uint8_t i = prog_len; i < MAX_CMDS; i++) {
        prog[i].op = 0u;
        prog[i].param = 0u;
    }
}

/*
 * StopCmd()
 *
 * Cleans up the hardware side effects of the command that just finished.
 *
 * Motion commands must stop the motors.
 * Beep commands must stop the sound output.
 * LED pattern commands do not need explicit cleanup here because the
 * actuator layer restores the state color when appropriate.
 */
static void StopCmd(const Cmd *c)
{
    switch (c->op) {
        case 1: /* forward */
        case 2: /* left */
        case 3: /* right */
        case 4: /* spin */
            Actuators_StopMotion();
            break;

        case 6: /* beep */
            Actuators_BeepStop();
            break;

        default:
            break;
    }
}

/*
 * StartCmd()
 *
 * Starts the currently selected command and sets its duration.
 *
 * The actual actuator behavior is delegated to actuators.c.
 * This function decides:
 *   - which action to start
 *   - how long it should run
 *   - what debug information to print
 */
static void StartCmd(const Cmd *c)
{
    remaining_ms = 0;

    printf("[EXEC] slot=%u op=%u param=%u\r\n",
           (unsigned)i_cmd,
           (unsigned)c->op,
           (unsigned)c->param);

    /*
     * These helpers are kept for compatibility with the existing actuator API.
     * Some may be no-ops in the final hardware, but they are still useful as
     * stable interface points.
     */
    if (c->op <= 7u) {
        Actuators_ShowOpcode(c->op);
        Actuators_ShowBasicCommand(c->op);
    }

    /*
     * For opcodes 4..7, temporarily override the RGB color to represent the
     * current command. For simpler motion commands, restore the FSM state color.
     */
    if (c->op >= 4u) {
        Actuators_SetCommandColor(c->op);
    } else {
        Actuators_RestoreStateColor();
    }

    switch (c->op) {
        case 0: /* NOP */
            remaining_ms = NOP_MS_DEFAULT;
            break;

        case 1: /* Forward */
            Actuators_Forward(0u);
            remaining_ms = scale_ms(FWD_MS_UNIT, c->param);
            break;

        case 2: /* Turn Left */
            Actuators_TurnLeft90(0u);
            remaining_ms = scale_ms(TURN_MS_90, c->param);
            break;

        case 3: /* Turn Right */
            Actuators_TurnRight90(0u);
            remaining_ms = scale_ms(TURN_MS_90, c->param);
            break;

        case 4: /* Spin */
            Actuators_Spin(0u);
            remaining_ms = scale_ms(SPIN_MS_360, c->param);
            break;

        case 5: /* LED pattern A */
            Actuators_LedPatternA(c->param);
            remaining_ms = (c->param == 0u) ? LED_MS_DEFAULT
                                            : (int32_t)c->param * 100;
            break;

        case 6: /* Beep */
            Actuators_BeepStart(c->param);
            remaining_ms = (c->param == 0u) ? BEEP_MS_DEFAULT
                                            : (int32_t)c->param * 50;
            break;

        case 7: /* LED pattern B */
            Actuators_LedPatternB(c->param);
            remaining_ms = (c->param == 0u) ? LED_MS_DEFAULT
                                            : (int32_t)c->param * 100;
            break;

        default:
            /*
             * Unknown opcodes are treated as a safety fault for this command.
             * Stop everything and allow the executor to move on cleanly.
             */
            printf("[EXEC] Unknown opcode %u, stopping.\r\n", (unsigned)c->op);
            Actuators_StopAll();
            remaining_ms = 0;
            break;
    }
}

/*
 * Executor_Start()
 *
 * Begins running the currently loaded program from slot 0.
 *
 * Called when the FSM enters ST_ACTION.
 */
void Executor_Start(void)
{
    i_cmd = 0u;
    remaining_ms = 0;

    if (prog_len == 0u) return;

    StartCmd(&prog[0]);
}

/*
 * Advance()
 *
 * Ends the current command and moves to the next one.
 *
 * Returns:
 *   1 if the entire program is finished
 *   0 if another command was started
 */
static int Advance(void)
{
    StopCmd(&prog[i_cmd]);

    i_cmd++;
    if (i_cmd >= prog_len) {
        Actuators_StopAll();
        return 1; /* finished */
    }

    StartCmd(&prog[i_cmd]);
    return 0;
}

/*
 * Executor_Tick10ms()
 *
 * Main periodic executor service.
 *
 * This function is called every 10 ms while the FSM is in ST_ACTION.
 * It decreases the remaining time of the active command and advances to the
 * next command when the current one expires.
 *
 * Returns:
 *   1 when the entire program has finished
 *   0 while execution is still in progress
 */
int Executor_Tick10ms(void)
{
    if (prog_len == 0u) return 1;

    if (remaining_ms > 0) {
        remaining_ms -= 10;
        if (remaining_ms <= 0) {
            return Advance();
        }
        return 0;
    }

    /*
     * Commands with zero duration are treated as instantaneous and the
     * executor advances immediately.
     */
    return Advance();
}