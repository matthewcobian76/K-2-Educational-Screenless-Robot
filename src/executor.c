#include "executor.h"
#include "actuators.h"
#include "stepper.h"
#include "board_pins.h"

#include <stdio.h>

/* ---- Will need to tune these later by experiment ---- */
#define STEPS_FORWARD_UNIT   2000u   /* "one forward tile" (example) */
#define STEPS_TURN_90        1000u   /* "90 degree turn" (example) */
#define STEPS_SPIN_360       (STEPS_TURN_90 * 4u)

#define LED_MS_DEFAULT       700u
#define BEEP_MS_DEFAULT      600u

#if ROBOT_TESTBENCH
#define FWD_MS_UNIT          3000u
#define TURN_MS_90           1800u
#define SPIN_MS_360          3600u
#endif

static Cmd prog[MAX_CMDS];
static uint8_t prog_len = MAX_CMDS;

static uint8_t i_cmd = 0;

/* For time-based non-motion actions */
static int32_t remaining_ms = 0;

/* For motion actions: wait until stepper finishes */
static uint8_t waiting_for_motion = 0;

static uint32_t scale_steps(uint32_t base, uint8_t param)
{
    /* Use param as a multiplier if you want. If param=0 treat as 1. */
    uint32_t k = (param == 0) ? 1u : (uint32_t)param;
    return base * k;
}

#if ROBOT_TESTBENCH
static int32_t scale_ms(uint32_t base, uint8_t param)
{
    uint32_t k = (param == 0) ? 1u : (uint32_t)param;
    return (int32_t)(base * k);
}
#endif

void Executor_Reset(void)
{
    for (int i = 0; i < MAX_CMDS; i++) {
        prog[i].op = 0;
        prog[i].param = 0;
    }
    prog_len = MAX_CMDS;
    i_cmd = 0;
    remaining_ms = 0;
    waiting_for_motion = 0;
}

void Executor_Load(const Cmd *cmds, uint8_t n)
{
    if (n > MAX_CMDS) n = MAX_CMDS;
    prog_len = n;
    for (uint8_t i = 0; i < prog_len; i++) prog[i] = cmds[i];
}

static void StopCmd(const Cmd *c)
{
    switch (c->op) {
#if ROBOT_TESTBENCH
        case 1: /* forward */
        case 2: /* left */
        case 3: /* right */
        case 4: /* spin */
            Actuators_StopMotion();
            break;
#endif
        case 6: /* beep */
            Actuators_BeepStop();
            break;

        default:
            break;
    }
}

static void StartCmd(const Cmd *c)
{
    remaining_ms = 0;
    waiting_for_motion = 0;

#if ROBOT_TESTBENCH
    printf("[EXEC] slot=%u op=%u param=%u\r\n",
           (unsigned)i_cmd,
           (unsigned)c->op,
           (unsigned)c->param);

    if (c->op <= 7) {
        Actuators_ShowOpcode(c->op);
        Actuators_ShowBasicCommand(c->op);
    }

    if (c->op >= 4) {
        Actuators_SetCommandColor(c->op);
    } else {
        Actuators_RestoreStateColor();
    }
#endif

    switch (c->op) {
        case 0: /* NOP */
#if ROBOT_TESTBENCH
            remaining_ms = 700;   /* visible pause for NOP LED */
#else
            remaining_ms = 0;
#endif
            break;

        case 1: /* Forward */
#if ROBOT_TESTBENCH
            Actuators_Forward(scale_steps(STEPS_FORWARD_UNIT, c->param));
            remaining_ms = scale_ms(FWD_MS_UNIT, c->param);
#else
            waiting_for_motion = 1;
            Actuators_Forward(scale_steps(STEPS_FORWARD_UNIT, c->param));
#endif
            break;

        case 2: /* Turn Left */
#if ROBOT_TESTBENCH
            Actuators_TurnLeft90(scale_steps(STEPS_TURN_90, c->param));
            remaining_ms = scale_ms(TURN_MS_90, c->param);
#else
            waiting_for_motion = 1;
            Actuators_TurnLeft90(scale_steps(STEPS_TURN_90, c->param));
#endif
            break;

        case 3: /* Turn Right */
#if ROBOT_TESTBENCH
            Actuators_TurnRight90(scale_steps(STEPS_TURN_90, c->param));
            remaining_ms = scale_ms(TURN_MS_90, c->param);
#else
            waiting_for_motion = 1;
            Actuators_TurnRight90(scale_steps(STEPS_TURN_90, c->param));
#endif
            break;

        case 4: /* Spin */
#if ROBOT_TESTBENCH
            Actuators_Spin(scale_steps(STEPS_SPIN_360, c->param));
            remaining_ms = scale_ms(SPIN_MS_360, c->param);
#else
            waiting_for_motion = 1;
            Actuators_Spin(scale_steps(STEPS_SPIN_360, c->param));
#endif
            break;

        case 5: /* LED pattern A */
            Actuators_LedPatternA(c->param);
            remaining_ms = (c->param == 0) ? LED_MS_DEFAULT : (int32_t)c->param * 100;
            break;

        case 6: /* Beep */
            Actuators_BeepStart(c->param);
            remaining_ms = (c->param == 0) ? BEEP_MS_DEFAULT : (int32_t)c->param * 50;
            break;

        case 7: /* LED pattern B */
            Actuators_LedPatternB(c->param);
            remaining_ms = (c->param == 0) ? LED_MS_DEFAULT : (int32_t)c->param * 100;
            break;

        default:
            /* Unknown -> safe stop */
            Actuators_StopAll();
            break;
    }
}

void Executor_Start(void)
{
    i_cmd = 0;
    remaining_ms = 0;
    waiting_for_motion = 0;

    if (prog_len == 0) return;
    StartCmd(&prog[0]);
}

static int Advance(void)
{
    /* stop current command outputs cleanly */
    StopCmd(&prog[i_cmd]);

    i_cmd++;
    if (i_cmd >= prog_len) {
        Actuators_StopAll();
        return 1; /* finished */
    }

    StartCmd(&prog[i_cmd]);
    return 0;
}

int Executor_Tick10ms(void)
{
    if (prog_len == 0) return 1;

    

    #if !ROBOT_TESTBENCH
    if (waiting_for_motion) {
        /* Wait until stepper finishes */
        if (!Stepper_IsBusy()) {
            return Advance();
        }
        return 0;
    }
    #endif

    if (remaining_ms > 0) {
        remaining_ms -= 10;
        if (remaining_ms <= 0) {
            return Advance();
        }
    } else {
        /* If non-motion had no duration, advance immediately */
        return Advance();
    }

    return 0;
}
