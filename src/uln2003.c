#include "uln2003.h"
#include "board_pins.h"
#include "stm32f4xx_hal.h"
#include <stdint.h>

/*
 * uln2003.c
 *
 * This file drives the robot's two stepper motors through two ULN2003-style
 * driver sections.
 *
 * Final hardware model:
 *   - Left motor uses:
 *       ULN2003_L_IN1 .. ULN2003_L_IN4
 *   - Right motor uses:
 *       ULN2003_R_IN1 .. ULN2003_R_IN4
 *
 * Each motor is driven by stepping through an 8-phase half-step sequence.
 *
 * Important final-design note:
 * This is NOT a STEP/DIR driver architecture.
 * There is no separate hardware STEP pin, DIR pin, or EN pin here.
 *
 * Instead:
 *   - "direction" means whether we walk forward or backward through the
 *     phase table
 *   - "stepping" happens by advancing the phase index over time
 *   - "stop" means turning all 4 outputs for that motor off
 *
 * ULN2003_Task() must be called regularly (from app.c) so the motors keep
 * advancing through their phase sequence while motion is active.
 */

/*
 * Driver state
 *
 *
 * s_running:
 *   overall flag indicating whether either motor is currently active
 *
 * s_left_dir / s_right_dir:
 *   desired direction for each motor
 *     +1 = advance forward through sequence
 *     -1 = advance backward through sequence
 *      0 = motor off
 *
 * s_left_phase / s_right_phase:
 *   current half-step sequence index for each motor (0..7)
 *
 * s_last_ms:
 *   last time the sequence was advanced
 *
 * s_step_interval_ms:
 *   time between phase advances; smaller = faster motor stepping
 *   This is a tuning value and may need adjustment on real hardware.
 */
static uint8_t  s_running = 0u;
static int8_t   s_left_dir = 0;
static int8_t   s_right_dir = 0;

static uint8_t  s_left_phase = 0u;
static uint8_t  s_right_phase = 0u;

static uint32_t s_last_ms = 0u;
static const uint32_t s_step_interval_ms = 2u;

/*
 * Half-step coil sequence for a typical 4-wire stepper driven through ULN2003.
 *
 * Each row corresponds to one phase index.
 * Each column corresponds to one of the 4 driver inputs IN1..IN4.
 *
 * This is the same basic stepping pattern used in my earlier single-motor
 * bench code, now reused for both motors. The only difference is that each
 * motor keeps its own phase index and direction.
 */
static const uint8_t seq[8][4] = {
    {1,0,0,0},
    {1,1,0,0},
    {0,1,0,0},
    {0,1,1,0},
    {0,0,1,0},
    {0,0,1,1},
    {0,0,0,1},
    {1,0,0,1}
};

/*
 * Low-level output helpers
 *
 */

/*
 * write_left_off()
 *
 * De-energizes all four left-motor driver inputs.
 * This stops the left motor from actively driving any coil.
 */
static void write_left_off(void)
{
    HAL_GPIO_WritePin(ULN2003_L_IN1_GPIO_Port, ULN2003_L_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ULN2003_L_IN2_GPIO_Port, ULN2003_L_IN2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ULN2003_L_IN3_GPIO_Port, ULN2003_L_IN3_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ULN2003_L_IN4_GPIO_Port, ULN2003_L_IN4_Pin, GPIO_PIN_RESET);
}

/*
 * write_right_off()
 *
 * De-energizes all four right-motor driver inputs.
 */
static void write_right_off(void)
{
    HAL_GPIO_WritePin(ULN2003_R_IN1_GPIO_Port, ULN2003_R_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ULN2003_R_IN2_GPIO_Port, ULN2003_R_IN2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ULN2003_R_IN3_GPIO_Port, ULN2003_R_IN3_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ULN2003_R_IN4_GPIO_Port, ULN2003_R_IN4_Pin, GPIO_PIN_RESET);
}

/*
 * write_left_phase()
 *
 * Applies one half-step sequence row to the left motor outputs.
 */
static void write_left_phase(uint8_t idx)
{
    HAL_GPIO_WritePin(ULN2003_L_IN1_GPIO_Port, ULN2003_L_IN1_Pin,
                      seq[idx][0] ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ULN2003_L_IN2_GPIO_Port, ULN2003_L_IN2_Pin,
                      seq[idx][1] ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ULN2003_L_IN3_GPIO_Port, ULN2003_L_IN3_Pin,
                      seq[idx][2] ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ULN2003_L_IN4_GPIO_Port, ULN2003_L_IN4_Pin,
                      seq[idx][3] ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/*
 * write_right_phase()
 *
 * Applies one half-step sequence row to the right motor outputs.
 */
static void write_right_phase(uint8_t idx)
{
    HAL_GPIO_WritePin(ULN2003_R_IN1_GPIO_Port, ULN2003_R_IN1_Pin,
                      seq[idx][0] ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ULN2003_R_IN2_GPIO_Port, ULN2003_R_IN2_Pin,
                      seq[idx][1] ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ULN2003_R_IN3_GPIO_Port, ULN2003_R_IN3_Pin,
                      seq[idx][2] ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ULN2003_R_IN4_GPIO_Port, ULN2003_R_IN4_Pin,
                      seq[idx][3] ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/*
 * apply_outputs()
 *
 * Pushes the current left/right motor state to the hardware pins.
 *
 * If a motor's direction is 0, that motor is treated as "off" and all of its
 * outputs are de-energized.
 *
 * Otherwise, the current phase index for that motor is written to its 4 pins.
 */
static void apply_outputs(void)
{
    if (s_left_dir == 0) {
        write_left_off();
    } else {
        write_left_phase(s_left_phase);
    }

    if (s_right_dir == 0) {
        write_right_off();
    } else {
        write_right_phase(s_right_phase);
    }
}

/*
 * Public API
 *
 */

/*
 * ULN2003_Init()
 *
 * Initializes the ULN2003 driver state.
 *
 * This function:
 *   - clears both motor directions
 *   - resets phase indices
 *   - stores an initial timestamp
 *   - turns both motors off
 *
 * It should be called once during actuator initialization.
 */
void ULN2003_Init(void)
{
    s_running = 0u;
    s_left_dir = 0;
    s_right_dir = 0;
    s_left_phase = 0u;
    s_right_phase = 0u;
    s_last_ms = HAL_GetTick();

    write_left_off();
    write_right_off();
}

/*
 * ULN2003_StartDrive()
 *
 * Starts motor drive for the left and right motors.
 *
 * Inputs:
 *   left_dir  = +1, -1, or 0
 *   right_dir = +1, -1, or 0
 *
 * Any nonzero value is clamped to +1 or -1.
 * A value of 0 means that motor should remain off.
 *
 * This function does not continuously step the motors by itself.
 * It only sets the requested directions, marks the driver active,
 * and applies the current phase immediately.
 *
 * Ongoing stepping happens in ULN2003_Task().
 */
void ULN2003_StartDrive(int8_t left_dir, int8_t right_dir)
{
    /* Clamp inputs to {-1, 0, +1} so callers cannot leave invalid values */
    if (left_dir > 0) left_dir = 1;
    else if (left_dir < 0) left_dir = -1;
    else left_dir = 0;

    if (right_dir > 0) right_dir = 1;
    else if (right_dir < 0) right_dir = -1;
    else right_dir = 0;

    s_left_dir = left_dir;
    s_right_dir = right_dir;

    /* Driver is considered active if at least one motor is supposed to move */
    s_running = (uint8_t)((s_left_dir != 0) || (s_right_dir != 0));

    /* Reset timing reference so motion starts cleanly from "now" */
    s_last_ms = HAL_GetTick();

    /* Immediately apply the current phase so outputs reflect the requested state */
    apply_outputs();
}

/*
 * ULN2003_StopAll()
 *
 * Stops both motors immediately by:
 *   - clearing the running flag
 *   - zeroing both directions
 *   - turning all outputs off
 */
void ULN2003_StopAll(void)
{
    s_running = 0u;
    s_left_dir = 0;
    s_right_dir = 0;

    write_left_off();
    write_right_off();
}

/*
 * Legacy compatibility wrappers
 *
 * These are kept so older code can still compile while the project is being
 * converted file-by-file.
 *
 * In the final dual-motor design, they simply drive both motors in the same
 * direction together.
 */
void ULN2003_StartCW(void)
{
    ULN2003_StartDrive(+1, +1);
}

void ULN2003_StartCCW(void)
{
    ULN2003_StartDrive(-1, -1);
}

void ULN2003_Stop(void)
{
    ULN2003_StopAll();
}

/*
 * ULN2003_Task()
 *
 * Periodic stepping service for both motors.
 *
 * This must be called repeatedly from the main loop.
 *
 * Behavior:
 *   - if neither motor is active, do nothing
 *   - wait until s_step_interval_ms has elapsed
 *   - advance each motor's phase index according to its own direction
 *   - apply the new phase outputs
 *
 * This is what keeps the motors physically moving over time.
 */
void ULN2003_Task(void)
{
    uint32_t now;

    if (!s_running) return;

    now = HAL_GetTick();

    /* Wait until the next step interval has elapsed */
    if ((uint32_t)(now - s_last_ms) < s_step_interval_ms) return;
    s_last_ms = now;

    /*
     * Advance left motor phase.
     * +1 means move forward through the sequence table.
     * -1 means move backward through the sequence table.
     */
    if (s_left_dir > 0) {
        s_left_phase = (uint8_t)((s_left_phase + 1u) & 0x07u);
    } else if (s_left_dir < 0) {
        s_left_phase = (uint8_t)((s_left_phase + 7u) & 0x07u);
    }

    /*
     * Advance right motor phase independently using the same timing base.
     */
    if (s_right_dir > 0) {
        s_right_phase = (uint8_t)((s_right_phase + 1u) & 0x07u);
    } else if (s_right_dir < 0) {
        s_right_phase = (uint8_t)((s_right_phase + 7u) & 0x07u);
    }

    /* Push the new phase state to the output pins */
    apply_outputs();
}