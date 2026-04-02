#include "actuators.h"
#include "board_pins.h"
#include <stdio.h>

#if !ROBOT_TESTBENCH
#include "stepper.h"
#include "timers.h"
#endif

static uint8_t s_motion_active = 0u;
static RobotState_t s_last_state = ST_INIT;

static void Led1_Write(GPIO_PinState s)
{
    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, s);
}

static void Led1_Toggle(void)
{
    HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
}

static void RGB_ChannelWrite(GPIO_TypeDef *port, uint16_t pin, uint8_t on)
{
#if RGB_LED_COMMON_ANODE
    HAL_GPIO_WritePin(port, pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
#else
    HAL_GPIO_WritePin(port, pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
#endif
}

static void RGB_Set(uint8_t r, uint8_t g, uint8_t b)
{
    RGB_ChannelWrite(RGB_R_GPIO_Port, RGB_R_Pin, r);
    RGB_ChannelWrite(RGB_G_GPIO_Port, RGB_G_Pin, g);
    RGB_ChannelWrite(RGB_B_GPIO_Port, RGB_B_Pin, b);
}

void Actuators_RestoreStateColor(void)
{
    switch (s_last_state) {
        case ST_INIT:
            RGB_Set(1,1,1);   // white
            break;
        case ST_IDLE_EMPTY:
            RGB_Set(0,0,0);   // off
            break;
        case ST_PROGRAMMING:
            RGB_Set(0,0,1);   // blue
            break;
        case ST_IDLE_PROGRAMMED:
            RGB_Set(0,1,0);   // green
            break;
        case ST_ACTION:
            RGB_Set(0,1,1);   // cyan
            break;
        case ST_ERROR:
            RGB_Set(1,0,0);   // red
            break;
        default:
            RGB_Set(0,0,0);
            break;
    }
}

void Actuators_SetCommandColor(uint8_t opcode)
{
    switch (opcode) {
        case 1: RGB_Set(1,1,0); break; // forward = yellow
        case 2: RGB_Set(1,0,1); break; // left = magenta
        case 3: RGB_Set(1,1,0); break; // right = yellow/orange-ish
        case 4: RGB_Set(1,0,1); break; // spin = purple
        case 5: RGB_Set(0,1,0); break; // LED_A = green
        case 6: RGB_Set(1,0,0); break; // beep = red
        case 7: RGB_Set(0,0,1); break; // LED_B = blue
        default: Actuators_RestoreStateColor(); break;
    }
}

void Actuators_ShowOpcode(uint8_t opcode)
{
    if (opcode == 0 || opcode > 7) return;

    for (uint8_t i = 0; i < opcode; i++) {
        Led1_Write(GPIO_PIN_SET);
        HAL_Delay(180);
        Led1_Write(GPIO_PIN_RESET);
        HAL_Delay(220);
    }
}

void Actuators_Init(void)
{
#if !ROBOT_TESTBENCH
    Stepper_Init(&htim1, TIM_CHANNEL_1, TIM_CHANNEL_2);
    Stepper_SetStepFreqHz(800);
#endif

    Led1_Write(GPIO_PIN_RESET);
    s_motion_active = 0u;
    s_last_state = ST_INIT;
    Actuators_RestoreStateColor();
}

void Actuators_SetIndicator(RobotState_t st)
{
    s_last_state = st;
    Actuators_RestoreStateColor();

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
#if ROBOT_TESTBENCH
    if (s_motion_active) {
        s_motion_active = 0u;
        printf("[ACT] motion complete\r\n");
        Actuators_RestoreStateColor();
    }
#else
    Stepper_Stop();
#endif
}

void Actuators_Forward(uint32_t steps)
{
#if ROBOT_TESTBENCH
    s_motion_active = 1u;
    Actuators_SetCommandColor(1);
    printf("[ACT] FORWARD placeholder, scale=%lu\r\n", (unsigned long)steps);
#else
    Stepper_Move(steps, 0, 0);
#endif
}

void Actuators_TurnLeft90(uint32_t steps)
{
#if ROBOT_TESTBENCH
    s_motion_active = 1u;
    Actuators_SetCommandColor(2);
    printf("[ACT] TURN LEFT placeholder, scale=%lu\r\n", (unsigned long)steps);
#else
    Stepper_Move(steps, 1, 0);
#endif
}

void Actuators_TurnRight90(uint32_t steps)
{
#if ROBOT_TESTBENCH
    s_motion_active = 1u;
    Actuators_SetCommandColor(3);
    printf("[ACT] TURN RIGHT placeholder, scale=%lu\r\n", (unsigned long)steps);
#else
    Stepper_Move(steps, 0, 1);
#endif
}

void Actuators_Spin(uint32_t steps)
{
#if ROBOT_TESTBENCH
    s_motion_active = 1u;
    Actuators_SetCommandColor(4);
    printf("[ACT] SPIN placeholder, scale=%lu\r\n", (unsigned long)steps);
#else
    Stepper_Move(steps, 0, 1);
#endif
}

void Actuators_LedPatternA(uint8_t param)
{
    (void)param;
    Actuators_SetCommandColor(5);
    printf("[ACT] LED pattern A\r\n");
}

void Actuators_LedPatternB(uint8_t param)
{
    (void)param;
    Actuators_SetCommandColor(7);
    printf("[ACT] LED pattern B\r\n");
}

void Actuators_BeepStart(uint8_t param)
{
#if ROBOT_TESTBENCH
    Actuators_SetCommandColor(6);
    printf("[ACT] BEEP placeholder, param=%u\r\n", (unsigned)param);
#else
    uint32_t hz = (param == 0) ? 2000u : (800u + (uint32_t)param * 50u);
    Speaker_SetToneHz(hz);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
#endif
}

void Actuators_BeepStop(void)
{
#if ROBOT_TESTBENCH
    Actuators_RestoreStateColor();
#else
    HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_1);
#endif
}