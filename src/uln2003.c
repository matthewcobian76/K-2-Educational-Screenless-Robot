#include "uln2003.h"
#include "board_pins.h"
#include "stm32f4xx_hal.h"

static uint8_t s_running = 0;
static int8_t s_dir = 1;                 // +1 = CW, -1 = CCW
static uint8_t s_phase = 0;
static uint32_t s_last_ms = 0;
static const uint32_t s_step_interval_ms = 2;   // slow/safe starting point

// 8-step half-step sequence for common 28BYJ-48 + ULN2003 boards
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

static void write_phase(uint8_t idx)
{
    HAL_GPIO_WritePin(ULN2003_IN1_GPIO_Port, ULN2003_IN1_Pin, seq[idx][0] ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ULN2003_IN2_GPIO_Port, ULN2003_IN2_Pin, seq[idx][1] ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ULN2003_IN3_GPIO_Port, ULN2003_IN3_Pin, seq[idx][2] ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ULN2003_IN4_GPIO_Port, ULN2003_IN4_Pin, seq[idx][3] ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void ULN2003_Init(void)
{
    s_running = 0;
    s_dir = 1;
    s_phase = 0;
    s_last_ms = HAL_GetTick();
    write_phase(0);
    ULN2003_Stop();
}

void ULN2003_StartCW(void)
{
    s_dir = 1;
    s_running = 1;
    s_last_ms = HAL_GetTick();
    write_phase(s_phase);
}

void ULN2003_StartCCW(void)
{
    s_dir = -1;
    s_running = 1;
    s_last_ms = HAL_GetTick();
    write_phase(s_phase);
}

void ULN2003_Stop(void)
{
    s_running = 0;

    HAL_GPIO_WritePin(ULN2003_IN1_GPIO_Port, ULN2003_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ULN2003_IN2_GPIO_Port, ULN2003_IN2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ULN2003_IN3_GPIO_Port, ULN2003_IN3_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ULN2003_IN4_GPIO_Port, ULN2003_IN4_Pin, GPIO_PIN_RESET);
}

void ULN2003_Task(void)
{
    if (!s_running) return;

    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - s_last_ms) < s_step_interval_ms) return;
    s_last_ms = now;

    if (s_dir > 0) {
        s_phase = (uint8_t)((s_phase + 1u) & 0x07u);
    } else {
        s_phase = (uint8_t)((s_phase + 7u) & 0x07u);
    }

    write_phase(s_phase);
}