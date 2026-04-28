#include "app.h"

#include <stdio.h>
#include "stm32f4xx_hal.h"
#include "board_pins.h"

#include "piso_program.h"
#include "app_fsm.h"
#include "executor.h"
#include "actuators.h"
#include "uln2003.h"

/*
 * app.c
 *
 * This file is the main "application logic" layer of the robot.
 *
 * It sits between:
 *   - low-level hardware setup (gpio.c, main.c)
 *   - the high-level state machine (app_fsm.c)
 *   - the command executor (executor.c)
 *   - hardware actions (actuators.c / uln2003.c)
 *
 * Final robot behavior implemented here:
 *   - one combined button on PA0
 *   - when the button is pressed:
 *       1) try to read a new program from the chalkboard/PISO interface
 *       2) if valid program data is found, store that new program
 *       3) otherwise, if a program is already stored, execute it
 *
 * This file owns:
 *   - the application event queue
 *   - button debounce handling
 *   - the stored program buffer
 *   - periodic 10 ms task timing
 */

/* Tunable timing constants */
/*
 * APP_TICK_MS:
 *   main periodic software tick interval used for executor progress.
 *
 * BUTTON_DEBOUNCE_MS:
 *   minimum time between recognized button presses.
 */
#define APP_TICK_MS            10u
#define BUTTON_DEBOUNCE_MS     50u

/* Event queue sizing */
/*
 * Events can be posted from interrupt context and consumed in main context.
 * This queue is intentionally small because the robot behavior is simple.
 */
#define EVT_Q_SIZE             16u

/* Module state */
/*
 * evt_q / evt_w / evt_r:
 *   ring buffer holding pending FSM events.
 *
 * last_action_btn_ms:
 *   used to debounce the single combined button.
 *
 * action_btn_request:
 *   set in the EXTI callback, then handled later in App_Task() so that the
 *   real work happens in normal main-loop context instead of interrupt context.
 *
 * last_tick_ms:
 *   tracks the 10 ms periodic executor update timing.
 *
 * program_buf:
 *   the currently stored program that the robot will execute.
 */
static volatile FsmEvent_t evt_q[EVT_Q_SIZE];
static volatile uint8_t evt_w = 0;
static volatile uint8_t evt_r = 0;

static volatile uint32_t last_action_btn_ms = 0;
static volatile uint8_t action_btn_request = 0;

static uint32_t last_tick_ms = 0;

/* Latest stored program */
static Cmd program_buf[MAX_CMDS];

/* Private helper functions */

/*
 * PostEventFromISR()
 *
 * Adds a new event to the ring buffer.
 *
 * Safe to use from interrupt context because it only updates the write index
 * and writes one event entry. If the queue is full, the event is dropped.
 */
static void PostEventFromISR(FsmEvent_t ev)
{
    uint8_t next = (uint8_t)((evt_w + 1u) % EVT_Q_SIZE);
    if (next == evt_r) return; /* queue full */
    evt_q[evt_w] = ev;
    evt_w = next;
}

/*
 * PopEvent()
 *
 * Removes the next pending event from the queue.
 *
 * Returns:
 *   1 if an event was available
 *   0 if the queue was empty
 */
static int PopEvent(FsmEvent_t *out)
{
    if (evt_r == evt_w) return 0;

    *out = evt_q[evt_r];
    evt_r = (uint8_t)((evt_r + 1u) % EVT_Q_SIZE);
    return 1;
}

/*
 * ButtonIsPressed()
 *
 * Helper for reading a button that may be active-high or active-low.
 *
 * In the final robot, the button is active-low:
 *   pressed = pin reads low
 */
static int ButtonIsPressed(GPIO_TypeDef *port, uint16_t pin, uint8_t active_low)
{
    GPIO_PinState s = HAL_GPIO_ReadPin(port, pin);
    return active_low ? (s == GPIO_PIN_RESET) : (s == GPIO_PIN_SET);
}

/*
 * CmdName()
 *
 * Converts an opcode to a human-readable string for debug printing.
 */
static const char *CmdName(uint8_t op)
{
    switch (op) {
        case 0: return "NOP";
        case 1: return "FORWARD";
        case 2: return "LEFT";
        case 3: return "RIGHT";
        case 4: return "SPIN";
        case 5: return "LED_A";
        case 6: return "BEEP";
        case 7: return "LED_B";
        default: return "UNKNOWN";
    }
}

/*
 * PrintProgram()
 *
 * Prints the stored/decoded command list to the debug console.
 *
 * This is useful while tuning the PISO/chalkboard read path and confirming
 * that the robot interpreted the incoming bits correctly.
 */
static void PrintProgram(const Cmd cmds[MAX_CMDS])
{
    printf("[APP] Loaded program slots:\r\n");
    for (uint8_t i = 0; i < MAX_CMDS; i++) {
        printf("  [%02u] op=%u (%s), param=%u\r\n",
               (unsigned)i,
               (unsigned)cmds[i].op,
               CmdName(cmds[i].op),
               (unsigned)cmds[i].param);
    }
}

/*
 * ProgramHasAnyOpcode()
 *
 * Returns 1 if the decoded program contains at least one non-NOP command.
 *
 * Used as a simple validity check so the robot does not accept an empty/
 * meaningless program as a real one.
 */
static uint8_t ProgramHasAnyOpcode(const Cmd cmds[MAX_CMDS])
{
    for (uint8_t i = 0; i < MAX_CMDS; i++) {
        if (cmds[i].op != 0u) {
            return 1u;
        }
    }
    return 0u;
}

/*
 * BitsAllZero() / BitsAllOne()
 *
 * Helpers used as simple sanity checks for the raw bitstream.
 *
 * If the entire bitstream is all 0s or all 1s, that usually means the robot
 * did not actually receive a meaningful program from the chalkboard.
 */
static uint8_t BitsAllZero(const uint8_t bits[PISO_BIT_COUNT])
{
    for (uint8_t i = 0; i < PISO_BIT_COUNT; i++) {
        if (bits[i] != 0u) return 0u;
    }
    return 1u;
}

static uint8_t BitsAllOne(const uint8_t bits[PISO_BIT_COUNT])
{
    for (uint8_t i = 0; i < PISO_BIT_COUNT; i++) {
        if (bits[i] != 1u) return 0u;
    }
    return 1u;
}

/*
 * TryLoadProgramFromPISO()
 *
 * Attempts to capture a new program from the chalkboard/PISO interface.
 *
 * Process:
 *   1) read the raw serial bits through piso_program.c
 *   2) decode those bits into Cmd entries
 *   3) reject obviously invalid captures
 *   4) if valid, store the new program and hand it to the executor
 *
 * Returns:
 *   1 if a valid-looking program was captured
 *   0 if no usable program was found
 *
 * Current validity heuristics:
 *   - reject all-0 bitstreams
 *   - reject all-1 bitstreams
 *   - reject programs that decode entirely to NOP
 *
 * This is intentionally simple and can be refined later if needed.
 */
static uint8_t TryLoadProgramFromPISO(void)
{
    uint8_t bits[PISO_BIT_COUNT] = {0};
    Cmd temp[MAX_CMDS];

    /* Read raw bits from the chalkboard/PISO interface */
    PISO_ReadBits(bits);

    /* Convert those bits into robot commands */
    PISO_DecodeBitsToProgram(bits, temp);

    printf("\r\n[APP] Button press -> reading PISO/chalkboard\r\n");
    printf("[APP] Raw bits: ");
    for (uint8_t i = 0; i < PISO_BIT_COUNT; i++) {
        printf("%u", (unsigned)bits[i]);
    }
    printf("\r\n");

    PrintProgram(temp);

    /* Reject obvious invalid captures */
    if (BitsAllZero(bits) || BitsAllOne(bits)) {
        printf("[APP] PISO read rejected: bitstream is all 0s or all 1s.\r\n");
        return 0u;
    }

    if (!ProgramHasAnyOpcode(temp)) {
        printf("[APP] PISO read rejected: decoded program is all NOPs.\r\n");
        return 0u;
    }

    /* Store the newly captured program */
    for (uint8_t i = 0; i < MAX_CMDS; i++) {
        program_buf[i] = temp[i];
    }

    /*
     * Hand the new program to the executor so that when ACTION starts,
     * the executor runs the latest stored command sequence.
     */
    Executor_Load(program_buf, MAX_CMDS);

    printf("[APP] Program captured successfully.\r\n");
    return 1u;
}

/* Public API */

/*
 * App_Init()
 *
 * Initializes all application-level modules and software state.
 *
 * This function is called once from main.c after low-level hardware
 * initialization is complete.
 */
void App_Init(void)
{
    Actuators_Init();
    Executor_Reset();
    AppFSM_Init();

    /* Start with an empty stored program */
    for (uint8_t i = 0; i < MAX_CMDS; i++) {
        program_buf[i].op = 0u;
        program_buf[i].param = 0u;
    }
    Executor_Load(program_buf, MAX_CMDS);

    last_action_btn_ms = HAL_GetTick();
    last_tick_ms = HAL_GetTick();

    printf("\r\n[APP] Final robot mode enabled.\r\n");
    printf("[APP] Combined button : PA0\r\n");
    printf("[APP] PISO interface  : PC1 data, PA10 clock, PB3 SH/LD\r\n");
    printf("[APP] Button behavior :\r\n");
    printf("       - if valid chalkboard data is present, store a new program\r\n");
    printf("       - otherwise, run the currently stored program\r\n");

    /*
     * The FSM begins in ST_INIT.
     * Post EV_INIT_DONE so the FSM can move into its normal idle state.
     */
    PostEventFromISR(EV_INIT_DONE);
}

/*
 * App_Start()
 *
 * Reserved for any post-initialization startup behavior.
 *
 * In the final PISO-based design, there is no UART receive path to start,
 * so this function is intentionally empty for now.
 */
void App_Start(void)
{
    /* No UART IR receive path in the final PISO-based design */
}

/*
 * App_Task()
 *
 * Main application task function.
 *
 * This is called repeatedly from the superloop in main.c.
 *
 * Responsibilities:
 *   - keep ULN2003 stepping service alive
 *   - handle deferred button requests
 *   - periodically advance the executor while in ACTION state
 *   - dispatch queued events to the FSM
 */
void App_Task(void)
{
    const uint32_t now = HAL_GetTick();

    /*
     * Always service the dual ULN2003 motor driver task.
     * This keeps the motor phases advancing while motion commands are active.
     */
    ULN2003_Task();
    
    /*
    * Service actuator-side timed effects, mainly RGB blinking/flashing logic.
    */
    Actuators_Task();

    /*
     * Handle the button request in normal main-loop context instead of inside
     * the interrupt callback.
     */
    if (action_btn_request) {
        RobotState_t st;

        action_btn_request = 0u;
        st = AppFSM_GetState();

        /* Ignore presses while already executing a program */
        if (st == ST_ACTION) {
            printf("[APP] Button press ignored during ACTION.\r\n");
        } else {
            uint8_t got_program = TryLoadProgramFromPISO();

            if (got_program) {
                /*
                 * We are still reusing the old event name EV_UART_ACTIVITY
                 * for compatibility with the FSM, even though the source is
                 * now PISO/chalkboard activity rather than UART.
                 */
                if (st == ST_ERROR) {
                    /*
                     * If the robot is currently in ERROR, reset back to INIT
                     * before retrying the program load sequence.
                     */
                    PostEventFromISR(EV_RESET);
                    PostEventFromISR(EV_INIT_DONE);
                }

                PostEventFromISR(EV_UART_ACTIVITY);
                PostEventFromISR(EV_PROGRAM_OK);
            } else if (st == ST_IDLE_PROGRAMMED) {
                /*
                 * No new valid program was found, so if one is already stored,
                 * pressing the button means "run the stored program."
                 */
                printf("[APP] No new valid program detected; executing stored program.\r\n");
                PostEventFromISR(EV_ACTION_BUTTON);
            } else {
                /*
                * No new program was found and nothing useful is already stored.
                * Show a temporary red warning flash so the user gets immediate feedback.
                */
                printf("[APP] No valid program detected and no stored program to run.\r\n");
                Actuators_NotifyNoProgramFlash();
            }
        }
    }

    /*
     * Periodic 10 ms task timing.
     *
     * While in ACTION state, the executor advances the currently loaded
     * command sequence every 10 ms. When it finishes, it returns 1 so
     * we can post EV_ACTION_DONE to the FSM.
     */
    if ((uint32_t)(now - last_tick_ms) >= APP_TICK_MS) {
        last_tick_ms += APP_TICK_MS;

        if (AppFSM_GetState() == ST_ACTION) {
            if (Executor_Tick10ms()) {
                PostEventFromISR(EV_ACTION_DONE);
            }
        }
    }

    /* Dispatch all queued FSM events */
    {
        FsmEvent_t ev;
        while (PopEvent(&ev)) {
            AppFSM_Dispatch(ev);
        }
    }
}

/* HAL callbacks */

/*
 * HAL_GPIO_EXTI_Callback()
 *
 * Called by the HAL when an enabled external interrupt fires.
 *
 * In the final robot, this is only used for the single combined button on PA0.
 * The callback only records a debounced request; the real logic is handled
 * later in App_Task().
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    uint32_t now = HAL_GetTick();

    if (GPIO_Pin == ACTION_BTN_Pin) {
        if ((uint32_t)(now - last_action_btn_ms) >= BUTTON_DEBOUNCE_MS &&
            ButtonIsPressed(ACTION_BTN_GPIO_Port, ACTION_BTN_Pin, ACTION_BTN_ACTIVE_LOW)) {
            last_action_btn_ms = now;
            action_btn_request = 1u;
        }
    }
}

/*
 * HAL_TIM_PeriodElapsedCallback()
 *
 * Retained only as a compatibility hook.
 *
 * The final ULN2003-based robot does not use the old STEP/DIR timer-update
 * path, so this callback currently does nothing.
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    (void)htim;
}