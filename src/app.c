#include "app.h"

#include <stdio.h>
#include "stm32f4xx_hal.h"
// #include "stm32f4xx_hal_usart.h"
// #include "stm32f4xx_ll_usart.h"
// #include "Uart.h"              /* for huart6 */
#include "board_pins.h"

#include "app_fsm.h"
#include "ir_proto.h"
#include "executor.h"
#include "actuators.h"
#include "stepper.h"

#if !ROBOT_TESTBENCH
#include "stm32f4xx_hal_usart.h"
#include "stm32f4xx_ll_usart.h"
#include "Uart.h"
#endif

/* Tunables */
#define APP_TICK_MS               10u
#define IR_DISCONNECT_MS         600u
#define BUTTON_DEBOUNCE_MS        50u

/* RX ring buffer for UART bytes (ISR writes, main reads) */
#define RX_RING_SIZE              128u

/* Event queue (ISR can post, main consumes) */
#define EVT_Q_SIZE                16u

/* -------------------- Module state -------------------- */
static volatile uint8_t  rx_ring[RX_RING_SIZE];
static volatile uint16_t rx_w = 0;
static volatile uint16_t rx_r = 0;

static volatile FsmEvent_t evt_q[EVT_Q_SIZE];
static volatile uint8_t evt_w = 0;
static volatile uint8_t evt_r = 0;

static volatile uint32_t last_uart_ms = 0;
static volatile uint32_t last_action_btn_ms = 0;
static volatile uint32_t last_program_btn_ms = 0;

static uint32_t last_tick_ms = 0;

static uint8_t rx_byte_isr = 0;

/* latest decoded program */
static Cmd program_buf[MAX_CMDS];

#if ROBOT_TESTBENCH
static volatile uint8_t tb_program_request = 0;
static uint32_t tb_rng = 0x13579BDFu;
#endif

/* -------------------- Helpers -------------------- */
static void PostEventFromISR(FsmEvent_t ev)
{
    uint8_t next = (uint8_t)((evt_w + 1u) % EVT_Q_SIZE);
    if (next == evt_r) return; /* full */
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
    if (next == rx_r) return; /* overflow drop */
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

static int ButtonIsPressed(GPIO_TypeDef *port, uint16_t pin, uint8_t active_low)
{
    GPIO_PinState s = HAL_GPIO_ReadPin(port, pin);
    return active_low ? (s == GPIO_PIN_RESET) : (s == GPIO_PIN_SET);
}

#if ROBOT_TESTBENCH
static uint32_t TbRand32(void)
{
    /* xorshift32 */
    uint32_t x = tb_rng;
    if (x == 0u) x = 0xA341316Cu;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    tb_rng = x;
    return x;
}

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

static void BuildBenchProgram(Cmd out[MAX_CMDS])
{
    uint8_t i;

    for (i = 0; i < MAX_CMDS; i++) {
        out[i].op = 0u;
        out[i].param = 0u;
    }

#if TESTBENCH_RANDOM_PROGRAM
    {
        uint8_t n = (uint8_t)((TbRand32() % MAX_CMDS) + 1u); /* 1..16 real commands */
        for (i = 0; i < n; i++) {
            out[i].op = (uint8_t)((TbRand32() % 7u) + 1u);   /* 1..7, avoid NOP */
            out[i].param = (uint8_t)((TbRand32() % 4u) + 1u);/* small visible placeholder scale */
        }
    }
#else
    /* Fixed canned program for easier first bring-up */
    out[0].op = 5; out[0].param = 2; /* LED_A */
    out[1].op = 6; out[1].param = 3; /* BEEP */
    out[2].op = 1; out[2].param = 1; /* FORWARD */
    out[3].op = 2; out[3].param = 1; /* LEFT */
    out[4].op = 7; out[4].param = 2; /* LED_B */
#endif
}

static void PrintProgram(const Cmd cmds[MAX_CMDS])
{
    printf("[TB] Loaded program slots:\r\n");
    for (uint8_t i = 0; i < MAX_CMDS; i++) {
        printf("  [%02u] op=%u (%s), param=%u\r\n",
               (unsigned)i,
               (unsigned)cmds[i].op,
               CmdName(cmds[i].op),
               (unsigned)cmds[i].param);
    }
}

static void BuildProgramPacket(const Cmd cmds[MAX_CMDS], uint8_t *pkt, uint8_t *len_out)
{
    uint8_t idx = 0;
    uint8_t cksum = 0;
    uint8_t ver = 1u;
    uint8_t count = MAX_CMDS;

    pkt[idx++] = 0x55u;
    pkt[idx++] = 0x55u;
    pkt[idx++] = 0x55u;
    pkt[idx++] = 0x7Eu;

    pkt[idx++] = ver;
    cksum ^= ver;

    pkt[idx++] = count;
    cksum ^= count;

    for (uint8_t i = 0; i < MAX_CMDS; i++) {
        uint8_t b = (uint8_t)(((cmds[i].param & 0x1Fu) << 3) | (cmds[i].op & 0x07u));
        pkt[idx++] = b;
        cksum ^= b;
    }

    pkt[idx++] = cksum;
    pkt[idx++] = 0x7Fu;

    *len_out = idx;
}

static void InjectBenchProgram(void)
{
    uint8_t pkt[3 + 1 + 1 + 1 + MAX_CMDS + 1 + 1];
    uint8_t pkt_len = 0u;
    Cmd temp[MAX_CMDS];

    if (AppFSM_GetState() == ST_ACTION) {
        printf("[TB] PROGRAM press ignored during ACTION.\r\n");
        return;
    }

    BuildBenchProgram(temp);
    BuildProgramPacket(temp, pkt, &pkt_len);

    printf("\r\n[TB] PROGRAM button pressed -> injecting valid packet\r\n");
    PrintProgram(temp);

    last_uart_ms = HAL_GetTick();
    IRProto_Reset();

    /* Mimic the same high-level flow as the real UART path. */
    PostEventFromISR(EV_UART_ACTIVITY);

    for (uint8_t i = 0; i < pkt_len; i++) {
        int r = IRProto_FeedByte(pkt[i]);
        if (r == 1) {
            IRProto_GetProgram(program_buf);
            Executor_Load(program_buf, MAX_CMDS);
            PostEventFromISR(EV_PROGRAM_OK);
            printf("[TB] Packet accepted. Robot should now be programmed.\r\n");
            return;
        }
        if (r < 0) {
            PostEventFromISR(EV_PROGRAM_FAIL);
            printf("[TB] Packet rejected by parser.\r\n");
            return;
        }
    }

    PostEventFromISR(EV_PROGRAM_FAIL);
    printf("[TB] Packet ended without a valid parse completion.\r\n");
}
#endif

/* -------------------- Public API -------------------- */
void App_Init(void)
{
    Actuators_Init();
    Executor_Reset();
    IRProto_Reset();

    AppFSM_Init();

    /* clear program buffer */
    for (int i = 0; i < MAX_CMDS; i++) {
        program_buf[i].op = 0;
        program_buf[i].param = 0;
    }
    Executor_Load(program_buf, MAX_CMDS);

    last_uart_ms = HAL_GetTick();
    last_action_btn_ms = HAL_GetTick();
    last_program_btn_ms = HAL_GetTick();
    last_tick_ms = HAL_GetTick();

#if ROBOT_TESTBENCH
    tb_rng ^= HAL_GetTick();
    tb_rng ^= 0x9E3779B9u;
    printf("\r\n[TB] Robot test-bench mode enabled.\r\n");
    printf("[TB] ACTION button  : PA0 / CN8 A0\r\n");
    printf("[TB] PROGRAM button : PA1 / CN8 A1\r\n");
    printf("[TB] Start should do nothing until a program is injected.\r\n");
#endif

    /* Finish init immediately (state exists mostly for conceptual clarity) */
    PostEventFromISR(EV_INIT_DONE);
}

void App_Start(void)
{
  #if !ROBOT_TESTBENCH
    (void)HAL_UART_Receive_IT(&huart6, &rx_byte_isr, 1);
#endif
}

void App_Task(void)
{
    const uint32_t now = HAL_GetTick();

#if ROBOT_TESTBENCH
    if (tb_program_request) {
        tb_program_request = 0u;
        InjectBenchProgram();
    }
#endif

    /* 1) Drain UART bytes and feed parser (main context) */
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

    /* 2) Periodic 10ms tick: disconnect detect + executor progress */
    if ((uint32_t)(now - last_tick_ms) >= APP_TICK_MS) {
        last_tick_ms += APP_TICK_MS;

        /* If we are in PROGRAMMING, detect IR disconnect by lack of UART activity */
        if (AppFSM_GetState() == ST_PROGRAMMING) {
            if ((uint32_t)(now - last_uart_ms) > IR_DISCONNECT_MS) {
                PostEventFromISR(EV_IR_DISCONNECT);
            }
        }

        /* Run executor only in ACTION */
        if (AppFSM_GetState() == ST_ACTION) {
            if (Executor_Tick10ms()) {
                PostEventFromISR(EV_ACTION_DONE);
            }
        }
    }

    /* 3) Dispatch events to FSM */
    FsmEvent_t ev;
    while (PopEvent(&ev)) {
        AppFSM_Dispatch(ev);
    }
}

/* -------------------- HAL callbacks -------------------- */
/* Put these in ONE place in your project (this file), so you don't get duplicate symbol errors. */

#if !ROBOT_TESTBENCH
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart6) {
        last_uart_ms = HAL_GetTick();

        RxPushFromISR(rx_byte_isr);
        PostEventFromISR(EV_UART_ACTIVITY);

        (void)HAL_UART_Receive_IT(&huart6, &rx_byte_isr, 1);
    }
}
#endif

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    uint32_t now = HAL_GetTick();

    if (GPIO_Pin == ACTION_BTN_Pin) {
        if ((uint32_t)(now - last_action_btn_ms) >= BUTTON_DEBOUNCE_MS &&
            ButtonIsPressed(ACTION_BTN_GPIO_Port, ACTION_BTN_Pin, ACTION_BTN_ACTIVE_LOW)) {
            last_action_btn_ms = now;
            PostEventFromISR(EV_ACTION_BUTTON);
        }
        return;
    }

    if (GPIO_Pin == PROGRAM_BTN_Pin) {
        if ((uint32_t)(now - last_program_btn_ms) >= BUTTON_DEBOUNCE_MS &&
            ButtonIsPressed(PROGRAM_BTN_GPIO_Port, PROGRAM_BTN_Pin, PROGRAM_BTN_ACTIVE_LOW)) {
            last_program_btn_ms = now;
#if ROBOT_TESTBENCH
            tb_program_request = 1u;
#else
            /* In the real build, this button may later initiate an IR docking/programming sequence. */
            PostEventFromISR(EV_UART_ACTIVITY);
#endif
        }
        return;
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
#if !ROBOT_TESTBENCH
    /* Used by stepper pulse counting (TIM1 update) in the real hardware path. */
    Stepper_OnTimerUpdate(htim);
#else
    (void)htim;
#endif
}
