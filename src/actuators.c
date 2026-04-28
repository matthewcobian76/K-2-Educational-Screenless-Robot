#include "actuators.h"
#include "board_pins.h"
#include "uln2003.h"
#include <stdio.h>
#include <stdint.h>

/*
 * actuators.c
 *
 * Hardware-action layer for the final robot.
 *
 * This file converts high-level robot behavior into:
 *   - dual ULN2003 motor drive commands
 *   - RGB LED state / status indication
 *   - optional speaker behavior
 *
 * Final LED behavior implemented here:
 *   - idle empty / no stored program      -> solid white
 *   - no valid program on button press    -> temporary red flash
 *   - programming in progress             -> slow purple flash
 *   - program just finished               -> slow purple flash for a short hold
 *   - programmed idle                     -> solid purple
 *   - charging                            -> slow blue flash
 *   - charged                             -> solid green
 *   - action running                      -> solid cyan
 *   - error                               -> solid red
 *
 * Priority order used by the LED logic:
 *   1. Error
 *   2. Programming active
 *   3. Temporary no-program red flash
 *   4. Action running
 *   5. Program-success flash hold
 *   6. Charging
 *   7. Charged
 *   8. Programmed idle
 *   9. Idle empty / init
 *
 * Notes:
 * - Both RGB LEDs share the same RGB control lines, so they always match.
 * - Fading/breathing is intentionally NOT implemented yet; flashing is simpler
 *   and more reliable with the current GPIO-only RGB control scheme.
 */

/*
 * Motor direction convention
 *
 * Left and right motors are often mirrored physically on a tank-drive robot.
 * Because of that, "forward" may require opposite phase-table directions.
 *
 * If the robot moves backward or turns the wrong way in real testing,
 * change these two values first.
 */
#define LEFT_FORWARD_DIR    (+1)
#define RIGHT_FORWARD_DIR   (-1)

/*
 * LED timing constants
 *
 * SLOW_FLASH_TOGGLE_MS:
 *   Used for charging and programming flashes.
 *
 * FAST_FLASH_TOGGLE_MS:
 *   Used for the temporary "no valid program" red flash.
 *
 * PROGRAM_DONE_HOLD_MS:
 *   After programming finishes successfully, keep flashing purple for a
 *   short time before falling back to solid purple.
 *
 * NO_PROGRAM_FLASH_MS:
 *   Total time to show the red "no program" warning flash.
 */
#define SLOW_FLASH_TOGGLE_MS   500u
#define FAST_FLASH_TOGGLE_MS   150u
#define PROGRAM_DONE_HOLD_MS  3000u
#define NO_PROGRAM_FLASH_MS    700u

typedef enum {
    CHG_STATE_NONE = 0,
    CHG_STATE_CHARGING,
    CHG_STATE_CHARGED
} ChargeState_t;

/*
 * s_motion_active:
 *   Tracks whether a motion command is currently active.
 *
 * s_last_state:
 *   Tracks the last FSM state so the RGB LEDs can reflect robot state.
 *
 * s_programming_active:
 *   Tracks whether the robot is actively in ST_PROGRAMMING.
 *
 * s_program_done_hold_until_ms:
 *   Deadline for how long the purple success flash should continue after a
 *   successful program capture finishes.
 *
 * s_no_program_flash_until_ms:
 *   Deadline for how long the red "no valid program" flash should continue.
 *
 * s_blink_on / s_last_blink_toggle_ms:
 *   Shared blink engine state for the current active flashing pattern.
 */
static uint8_t s_motion_active = 0u;
static RobotState_t s_last_state = ST_INIT;

static uint8_t s_programming_active = 0u;
static uint32_t s_program_done_hold_until_ms = 0u;
static uint32_t s_no_program_flash_until_ms = 0u;

static uint8_t s_blink_on = 1u;
static uint32_t s_last_blink_toggle_ms = 0u;

/* private helper functions */

/*
 * RGB_ChannelWrite()
 *
 * Writes one RGB channel while respecting the LED wiring style.
 *
 * For common-anode LEDs:
 *   on  -> drive pin low
 *   off -> drive pin high
 *
 * For common-cathode LEDs:
 *   on  -> drive pin high
 *   off -> drive pin low
 */
static void RGB_ChannelWrite(GPIO_TypeDef *port, uint16_t pin, uint8_t on)
{
#if RGB_LED_COMMON_ANODE
    HAL_GPIO_WritePin(port, pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
#else
    HAL_GPIO_WritePin(port, pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
#endif
}

/*
 * RGB_Set()
 *
 * Sets the robot RGB output immediately.
 */
static void RGB_Set(uint8_t r, uint8_t g, uint8_t b)
{
    RGB_ChannelWrite(RGB_R_GPIO_Port, RGB_R_Pin, r);
    RGB_ChannelWrite(RGB_G_GPIO_Port, RGB_G_Pin, g);
    RGB_ChannelWrite(RGB_B_GPIO_Port, RGB_B_Pin, b);
}

/*
 * ResetBlinkEngine()
 *
 * Resets the blinking phase so a new flash pattern starts in a visible "on"
 * state instead of inheriting timing from a previous pattern.
 */
static void ResetBlinkEngine(uint32_t now)
{
    s_blink_on = 1u;
    s_last_blink_toggle_ms = now;
}

/*
 * UpdateBlinkEngine()
 *
 * Toggles the shared blink state whenever the requested interval expires.
 */
static void UpdateBlinkEngine(uint32_t now, uint32_t toggle_ms)
{
    if ((uint32_t)(now - s_last_blink_toggle_ms) >= toggle_ms) {
        s_last_blink_toggle_ms = now;
        s_blink_on ^= 1u;
    }
}

/*
 * ReadChargeState()
 *
 * Interprets the charger status inputs and returns a simplified state for
 * LED indication.
 *
 * Assumptions used here:
 *   - PG / STAT pins are active-low style status signals
 *   - if PG is not asserted, the robot is treated as not docked / not charging
 *   - charging and charge-complete are distinguished using STAT1 / STAT2
 *
 * If the final MCP73871 wiring or logic proves to be inverted differently,
 * adjust this helper only; the rest of the LED policy can stay the same.
 */
static ChargeState_t ReadChargeState(void)
{
    GPIO_PinState pg    = HAL_GPIO_ReadPin(CHG_PG_GPIO_Port, CHG_PG_Pin);
    GPIO_PinState stat1 = HAL_GPIO_ReadPin(CHG_STAT1_GPIO_Port, CHG_STAT1_Pin);
    GPIO_PinState stat2 = HAL_GPIO_ReadPin(CHG_STAT2_GPIO_Port, CHG_STAT2_Pin);

    /* Not power-good / not docked / no charger status active */
    if (pg == GPIO_PIN_SET) {
        return CHG_STATE_NONE;
    }

    /* Common active-low style interpretation */
    if ((stat1 == GPIO_PIN_RESET) && (stat2 == GPIO_PIN_SET)) {
        return CHG_STATE_CHARGING;
    }

    if ((stat1 == GPIO_PIN_SET) && (stat2 == GPIO_PIN_RESET)) {
        return CHG_STATE_CHARGED;
    }

    return CHG_STATE_NONE;
}

/*
 * StartTankMotion()
 *
 * Starts both motors using the dual ULN2003 driver layer.
 *
 * Ongoing stepping is handled by ULN2003_Task() elsewhere in the app loop.
 */
static void StartTankMotion(int8_t left_dir, int8_t right_dir, const char *label)
{
    ULN2003_StartDrive(left_dir, right_dir);
    s_motion_active = 1u;
    printf("[ACT] %s\r\n", label);
}

/*
 * ApplyLedPolicyNow()
 *
 * Core LED policy engine.
 *
 * This function chooses the RGB output based on:
 *   - current robot state
 *   - temporary flash notifications
 *   - charger status
 *   - priority order
 *
 * It should be called whenever:
 *   - the FSM state changes
 *   - a temporary notification begins
 *   - time advances (for blinking)
 */
static void ApplyLedPolicyNow(void)
{
    uint32_t now = HAL_GetTick();
    ChargeState_t chg = ReadChargeState();

    /* 1) Error always wins */
    if (s_last_state == ST_ERROR) {
        RGB_Set(1, 0, 0);   /* red */
        return;
    }

    /* 2) Active programming -> slow purple flash */
    if (s_programming_active) {
        UpdateBlinkEngine(now, SLOW_FLASH_TOGGLE_MS);
        if (s_blink_on) RGB_Set(1, 0, 1);   /* purple */
        else            RGB_Set(0, 0, 0);
        return;
    }

    /* 3) Temporary "no program" warning -> fast red flash */
    if ((int32_t)(s_no_program_flash_until_ms - now) > 0) {
        UpdateBlinkEngine(now, FAST_FLASH_TOGGLE_MS);
        if (s_blink_on) RGB_Set(1, 0, 0);   /* red */
        else            RGB_Set(0, 0, 0);
        return;
    }

    /* 4) Action running -> solid cyan */
    if (s_last_state == ST_ACTION) {
        RGB_Set(0, 1, 1);   /* cyan */
        return;
    }

    /* 5) Program-success hold -> slow purple flash */
    if ((int32_t)(s_program_done_hold_until_ms - now) > 0) {
        UpdateBlinkEngine(now, SLOW_FLASH_TOGGLE_MS);
        if (s_blink_on) RGB_Set(1, 0, 1);   /* purple */
        else            RGB_Set(0, 0, 0);
        return;
    }

    /* 6) Charging -> slow blue flash */
    if (chg == CHG_STATE_CHARGING) {
        UpdateBlinkEngine(now, SLOW_FLASH_TOGGLE_MS);
        if (s_blink_on) RGB_Set(0, 0, 1);   /* blue */
        else            RGB_Set(0, 0, 0);
        return;
    }

    /* 7) Charge complete -> solid green */
    if (chg == CHG_STATE_CHARGED) {
        RGB_Set(0, 1, 0);   /* green */
        return;
    }

    /* 8) Program stored -> solid purple */
    if (s_last_state == ST_IDLE_PROGRAMMED) {
        RGB_Set(1, 0, 1);   /* purple */
        return;
    }

    /* 9) Default / no program stored -> solid white */
    RGB_Set(1, 1, 1);       /* white */
}

/* public API */

void Actuators_Task(void)
{
    /*
     * Periodic LED service.
     * Call this frequently from App_Task() so flashing patterns update.
     */
    ApplyLedPolicyNow();
}

void Actuators_NotifyNoProgramFlash(void)
{
    /*
     * Start a temporary red warning flash used when the button is pressed but
     * no valid new program is present and there is no stored program to run.
     */
    uint32_t now = HAL_GetTick();
    s_no_program_flash_until_ms = now + NO_PROGRAM_FLASH_MS;
    ResetBlinkEngine(now);
    ApplyLedPolicyNow();
}

void Actuators_RestoreStateColor(void)
{
    /*
     * In the new LED-policy design, "restore state color" means:
     * re-apply the current priority-based LED policy.
     */
    ApplyLedPolicyNow();
}

void Actuators_SetCommandColor(uint8_t opcode)
{
    /*
     * Compatibility hook.
     *
     * In the final LED-priority design, ACTION state stays cyan instead of
     * changing color per-command. We keep this function so executor.c does not
     * need a new API, but we intentionally do not override the LED policy here.
     */
    (void)opcode;
    ApplyLedPolicyNow();
}

void Actuators_ShowOpcode(uint8_t opcode)
{
    /*
     * Compatibility hook kept so executor.c can still call it.
     * Final hardware no longer uses the old dedicated opcode blink LED path.
     */
    (void)opcode;
}

void Actuators_ShowBasicCommand(uint8_t opcode)
{
    /*
     * Compatibility hook kept so executor.c can still call it.
     * Final hardware no longer uses separate CMD LEDs.
     */
    (void)opcode;
}

void Actuators_Init(void)
{
    ULN2003_Init();

    s_motion_active = 0u;
    s_last_state = ST_INIT;

    s_programming_active = 0u;
    s_program_done_hold_until_ms = 0u;
    s_no_program_flash_until_ms = 0u;

    ResetBlinkEngine(HAL_GetTick());

    ULN2003_StopAll();
    ApplyLedPolicyNow();
}

void Actuators_SetIndicator(RobotState_t st)
{
    RobotState_t prev = s_last_state;
    uint32_t now = HAL_GetTick();

    s_last_state = st;

    /*
     * Track whether we are actively in the programming state so the LED policy
     * can show the slow purple flash.
     */
    s_programming_active = (st == ST_PROGRAMMING) ? 1u : 0u;

    /*
     * If we just transitioned from PROGRAMMING to IDLE_PROGRAMMED,
     * start the "program success" flash hold window.
     */
    if ((prev == ST_PROGRAMMING) && (st == ST_IDLE_PROGRAMMED)) {
        s_program_done_hold_until_ms = now + PROGRAM_DONE_HOLD_MS;
        ResetBlinkEngine(now);
    }

    /*
     * Leaving programming for any other state clears any active programming
     * flag immediately.
     */
    if (st != ST_PROGRAMMING) {
        s_programming_active = 0u;
    }

    /*
     * If we enter ACTION or ERROR, any temporary no-program warning flash
     * should stop immediately.
     */
    if ((st == ST_ACTION) || (st == ST_ERROR)) {
        s_no_program_flash_until_ms = 0u;
    }

    ApplyLedPolicyNow();

    switch (st) {
        case ST_IDLE_EMPTY:
            printf("[FSM] ST_IDLE_EMPTY\r\n");
            break;
        case ST_PROGRAMMING:
            printf("[FSM] ST_PROGRAMMING\r\n");
            break;
        case ST_IDLE_PROGRAMMED:
            printf("[FSM] ST_IDLE_PROGRAMMED\r\n");
            break;
        case ST_ACTION:
            printf("[FSM] ST_ACTION\r\n");
            break;
        case ST_ERROR:
            printf("[FSM] ST_ERROR\r\n");
            break;
        default:
            break;
    }
}

void Actuators_StopAll(void)
{
    Actuators_StopMotion();
    Actuators_BeepStop();
}

void Actuators_StopMotion(void)
{
    ULN2003_StopAll();

    if (s_motion_active) {
        s_motion_active = 0u;
        printf("[ACT] motion stopped\r\n");
    }

    ApplyLedPolicyNow();
}

void Actuators_Forward(uint32_t steps)
{
    (void)steps;
    StartTankMotion(LEFT_FORWARD_DIR,
                    RIGHT_FORWARD_DIR,
                    "FORWARD");
    ApplyLedPolicyNow();
}

void Actuators_TurnLeft90(uint32_t steps)
{
    (void)steps;
    StartTankMotion(-LEFT_FORWARD_DIR,
                     RIGHT_FORWARD_DIR,
                     "TURN LEFT");
    ApplyLedPolicyNow();
}

void Actuators_TurnRight90(uint32_t steps)
{
    (void)steps;
    StartTankMotion( LEFT_FORWARD_DIR,
                    -RIGHT_FORWARD_DIR,
                     "TURN RIGHT");
    ApplyLedPolicyNow();
}

void Actuators_Spin(uint32_t steps)
{
    (void)steps;
    StartTankMotion( LEFT_FORWARD_DIR,
                    -RIGHT_FORWARD_DIR,
                     "SPIN");
    ApplyLedPolicyNow();
}

void Actuators_LedPatternA(uint8_t param)
{
    (void)param;
    printf("[ACT] LED pattern A\r\n");
    ApplyLedPolicyNow();
}

void Actuators_LedPatternB(uint8_t param)
{
    (void)param;
    printf("[ACT] LED pattern B\r\n");
    ApplyLedPolicyNow();
}

void Actuators_BeepStart(uint8_t param)
{
    (void)param;
#if SPEAKER_PRESENT
    printf("[ACT] BEEP placeholder, param=%u\r\n", (unsigned)param);
#else
    printf("[ACT] BEEP requested, but speaker disabled.\r\n");
#endif
    ApplyLedPolicyNow();
}

void Actuators_BeepStop(void)
{
    ApplyLedPolicyNow();
}