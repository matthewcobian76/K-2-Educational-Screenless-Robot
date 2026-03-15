#include "executor.h"
#include "actuators.h"
#include "stepper.h"

// ---- Will need to tune these later by experiment ----
#define STEPS_FORWARD_UNIT   2000u   // "one forward tile" (example)
#define STEPS_TURN_90        1000u   // "90 degree turn" (example)
#define STEPS_SPIN_360       (STEPS_TURN_90 * 4u)

#define LED_MS_DEFAULT       300u
#define BEEP_MS_DEFAULT      200u

static Cmd prog[MAX_CMDS];
static uint8_t prog_len = MAX_CMDS;

static uint8_t i_cmd = 0;

// For time-based non-motion actions
static int32_t remaining_ms = 0;

// For motion actions: wait until stepper finishes
static uint8_t waiting_for_motion = 0;

static uint32_t scale_steps(uint32_t base, uint8_t param)
{
    // Use param as a multiplier if you want. If param=0 treat as 1.
    uint32_t k = (param == 0) ? 1u : (uint32_t)param;
    return base * k;
}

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
    // Stop time-based outputs
    switch (c->op) {
        case 6: // beep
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

    switch (c->op) {
        case 0: // NOP
            // do nothing; executor will advance immediately
            break;

        case 1: // Forward
            waiting_for_motion = 1;
            Actuators_Forward(scale_steps(STEPS_FORWARD_UNIT, c->param));
            break;

        case 2: // Turn Left
            waiting_for_motion = 1;
            Actuators_TurnLeft90(scale_steps(STEPS_TURN_90, c->param));
            break;

        case 3: // Turn Right
            waiting_for_motion = 1;
            Actuators_TurnRight90(scale_steps(STEPS_TURN_90, c->param));
            break;

        case 4: // Spin
            waiting_for_motion = 1;
            Actuators_Spin(scale_steps(STEPS_SPIN_360, c->param));
            break;

        case 5: // LED pattern A
            Actuators_LedPatternA(c->param);
            remaining_ms = (c->param == 0) ? LED_MS_DEFAULT : (int32_t)c->param * 100;
            break;

        case 6: // Beep
            Actuators_BeepStart(c->param);
            remaining_ms = (c->param == 0) ? BEEP_MS_DEFAULT : (int32_t)c->param * 50;
            break;

        case 7: // LED pattern B
            Actuators_LedPatternB(c->param);
            remaining_ms = (c->param == 0) ? LED_MS_DEFAULT : (int32_t)c->param * 100;
            break;

        default:
            // Unknown -> safe stop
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
    // stop current command outputs cleanly
    StopCmd(&prog[i_cmd]);

    i_cmd++;
    if (i_cmd >= prog_len) {
        Actuators_StopAll();
        return 1; // finished
    }

    StartCmd(&prog[i_cmd]);
    return 0;
}

int Executor_Tick10ms(void)
{
    if (prog_len == 0) return 1;

    // Keep advancing through NOPs immediately
    while (prog[i_cmd].op == 0) {
        if (Advance()) return 1;
    }

    if (waiting_for_motion) {
        // Wait until stepper finishes
        if (!Stepper_IsBusy()) {
            return Advance();
        }
        return 0;
    }

    if (remaining_ms > 0) {
        remaining_ms -= 10;
        if (remaining_ms <= 0) {
            return Advance();
        }
    } else {
        // If non-motion had no duration, advance immediately
        return Advance();
    }

    return 0;
}