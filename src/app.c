#include "app.h"

#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_usart.h"
#include "stm32f4xx_ll_usart.h"
#include "timers.h"
#include "board_pins.h"

#include "app_fsm.h"
#include "ir_proto.h"
#include "executor.h"
#include "actuators.h"
#include "stepper.h"

// Tunables 
#define APP_TICK_MS               10u
#define IR_DISCONNECT_MS         600u
#define BUTTON_DEBOUNCE_MS        50u

// RX ring buffer for UART bytes (ISR writes, main reads)
#define RX_RING_SIZE              128u

// Event queue (ISR can post, main consumes)
#define EVT_Q_SIZE                16u

// -------------------- Module state --------------------
static volatile uint8_t  rx_ring[RX_RING_SIZE];
static volatile uint16_t rx_w = 0;
static volatile uint16_t rx_r = 0;

static volatile FsmEvent_t evt_q[EVT_Q_SIZE];
static volatile uint8_t evt_w = 0;
static volatile uint8_t evt_r = 0;

static volatile uint32_t last_uart_ms = 0;
static volatile uint32_t last_btn_ms  = 0;

static uint32_t last_tick_ms = 0;

static uint8_t rx_byte_isr = 0;

// latest decoded program
static Cmd program_buf[MAX_CMDS];

// -------------------- Helpers --------------------
static void PostEventFromISR(FsmEvent_t ev)
{
    uint8_t next = (uint8_t)((evt_w + 1u) % EVT_Q_SIZE);
    if (next == evt_r) return; // full
    evt_q[evt_w] = ev;
    evt_w = next;
}

static int PopEvent(FsmEvent_t *out)
{
    if (evt_r == evt_w) return 0;
    *out = evt_q[evt_r];
    evt_r = (uint8_t)((evt_r + 1u) % EVT_Q_SIZE);
    return 1;
}

static void RxPushFromISR(uint8_t b)
{
    uint16_t next = (uint16_t)((rx_w + 1u) % RX_RING_SIZE);
    if (next == rx_r) return; // overflow drop
    rx_ring[rx_w] = b;
    rx_w = next;
}

static int RxPop(uint8_t *out)
{
    if (rx_r == rx_w) return 0;
    *out = rx_ring[rx_r];
    rx_r = (uint16_t)((rx_r + 1u) % RX_RING_SIZE);
    return 1;
}

// -------------------- Public API --------------------
void App_Init(void)
{
    Actuators_Init();
    Executor_Reset();
    IRProto_Reset();

    AppFSM_Init();

    // clear program buffer
    for (int i = 0; i < MAX_CMDS; i++) {
        program_buf[i].op = 0;
        program_buf[i].param = 0;
    }
    Executor_Load(program_buf, MAX_CMDS);

    last_uart_ms = HAL_GetTick();
    last_btn_ms  = HAL_GetTick();
    last_tick_ms = HAL_GetTick();

    // Finish init immediately (state exists mostly for conceptual clarity)
    PostEventFromISR(EV_INIT_DONE);
}

void App_Start(void)
{
    // Start UART6 RX interrupt (1 byte at a time)
    (void)HAL_UART_Receive_IT(&huart6, &rx_byte_isr, 1);
}

void App_Task(void)
{
    const uint32_t now = HAL_GetTick();

    // 1) Drain UART bytes and feed parser (main context)
    uint8_t b;
    while (RxPop(&b)) {
        int r = IRProto_FeedByte(b);
        if (r == 1) {
            IRProto_GetProgram(program_buf);
            Executor_Load(program_buf, MAX_CMDS);
            PostEventFromISR(EV_PROGRAM_OK);
        } else if (r < 0) {
            PostEventFromISR(EV_PROGRAM_FAIL);
        }
    }

    // 2) Periodic 10ms tick: disconnect detect + executor progress
    if ((uint32_t)(now - last_tick_ms) >= APP_TICK_MS) {
        last_tick_ms += APP_TICK_MS;

        // If we are in PROGRAMMING, detect IR disconnect by lack of UART activity
        if (AppFSM_GetState() == ST_PROGRAMMING) {
            if ((uint32_t)(now - last_uart_ms) > IR_DISCONNECT_MS) {
                PostEventFromISR(EV_IR_DISCONNECT);
            }
        }

        // Run executor only in ACTION
        if (AppFSM_GetState() == ST_ACTION) {
            if (Executor_Tick10ms()) {
                PostEventFromISR(EV_ACTION_DONE);
            }
        }
    }

    // 3) Dispatch events to FSM
    FsmEvent_t ev;
    while (PopEvent(&ev)) {
        AppFSM_Dispatch(ev);
    }
}

// -------------------- HAL callbacks --------------------
// Put these in ONE place in your project (this file), so you don't get duplicate symbol errors.

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart6) {
        last_uart_ms = HAL_GetTick();

        RxPushFromISR(rx_byte_isr);
        PostEventFromISR(EV_UART_ACTIVITY);

        (void)HAL_UART_Receive_IT(&huart6, &rx_byte_isr, 1);
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == ACTION_BTN_Pin) {
        uint32_t now = HAL_GetTick();
        if ((uint32_t)(now - last_btn_ms) >= BUTTON_DEBOUNCE_MS) {
            last_btn_ms = now;
            PostEventFromISR(EV_ACTION_BUTTON);
        }
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    // Used by stepper pulse counting (TIM1 update)
    Stepper_OnTimerUpdate(htim);
}