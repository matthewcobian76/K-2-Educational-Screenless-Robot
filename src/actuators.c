#include "actuators.h"
#include "board_pins.h"
#include "stepper.h"
#include "timers.h"   // CubeMX-generated: provides htim1, htim4

// ---------- Speaker PWM helpers (TIM4 CH1) ----------
static void Speaker_SetToneHz(uint32_t hz)
{
    if (hz < 50) hz = 50;
    if (hz > 10000) hz = 10000;

    // similar trick: make TIM4 tick at 1 MHz
    uint32_t pclk = HAL_RCC_GetPCLK1Freq();
    uint32_t cfgr = RCC->CFGR;
    uint32_t ppre1 = (cfgr >> RCC_CFGR_PPRE1_Pos) & 0x7u;
    uint32_t tim_clk = (ppre1 >= 4) ? (pclk * 2u) : pclk;

    uint32_t psc = (tim_clk / 1000000u);
    if (psc == 0) psc = 1;
    psc -= 1;

    uint32_t arr = (1000000u / hz);
    if (arr == 0) arr = 1;
    arr -= 1;

    __HAL_TIM_DISABLE(&htim4);
    __HAL_TIM_SET_PRESCALER(&htim4, (uint16_t)psc);
    __HAL_TIM_SET_AUTORELOAD(&htim4, (uint32_t)arr);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, (arr + 1u) / 2u);
    __HAL_TIM_SET_COUNTER(&htim4, 0);
    __HAL_TIM_ENABLE(&htim4);
}

void Actuators_Init(void)
{
    // Stepper uses TIM1 CH1/CH2 on PA8/PA9
    Stepper_Init(&htim1, TIM_CHANNEL_1, TIM_CHANNEL_2);
    Stepper_SetStepFreqHz(800);

    // Default outputs
    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);
}

void Actuators_SetIndicator(RobotState_t st)
{
    // Simple indicator scheme (adjust however you like)
    switch (st) {
        case ST_IDLE_EMPTY:
            HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);
            break;

        case ST_PROGRAMMING:
            HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
            HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);
            break;

        case ST_IDLE_PROGRAMMED:
            HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);
            break;

        case ST_ACTION:
            HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
            break;

        case ST_ERROR:
            HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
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
    Stepper_Stop();
}

void Actuators_Forward(uint32_t steps)
{
    // both forward
    Stepper_Move(steps, 0, 0);
}

void Actuators_TurnLeft90(uint32_t steps)
{
    // tank turn: left reverse, right forward
    Stepper_Move(steps, 1, 0);
}

void Actuators_TurnRight90(uint32_t steps)
{
    // tank turn: left forward, right reverse
    Stepper_Move(steps, 0, 1);
}

void Actuators_Spin(uint32_t steps)
{
    // spin in place (same as tank turn but you can choose direction)
    Stepper_Move(steps, 0, 1);
}

void Actuators_LedPatternA(uint8_t param)
{
    (void)param;
    HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
}

void Actuators_LedPatternB(uint8_t param)
{
    (void)param;
    HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
}

void Actuators_BeepStart(uint8_t param)
{
    // map param -> tone frequency (you can tune)
    uint32_t hz = (param == 0) ? 2000u : (800u + (uint32_t)param * 50u);

    Speaker_SetToneHz(hz);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
}

void Actuators_BeepStop(void)
{
    HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_1);
}