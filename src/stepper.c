#include "stepper.h"
#include "board_pins.h"

static TIM_HandleTypeDef *s_htim = NULL;
static uint32_t s_chL = 0, s_chR = 0;

static volatile uint8_t  s_busy = 0;
static volatile uint32_t s_target_steps = 0; // 0 means continuous
static volatile uint32_t s_steps = 0;

static uint32_t s_freq_hz = 800; // default step rate

static void Stepper_EnableDriver(uint8_t enable)
{
#if STEPPER_EN_ACTIVE_LOW
    HAL_GPIO_WritePin(STEPPER_EN_GPIO_Port, STEPPER_EN_Pin, enable ? GPIO_PIN_RESET : GPIO_PIN_SET);
#else
    HAL_GPIO_WritePin(STEPPER_EN_GPIO_Port, STEPPER_EN_Pin, enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
#endif
}

static void Stepper_SetDir(uint8_t dir_left, uint8_t dir_right)
{
    HAL_GPIO_WritePin(STEPPER_DIR_L_GPIO_Port, STEPPER_DIR_L_Pin, dir_left ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(STEPPER_DIR_R_GPIO_Port, STEPPER_DIR_R_Pin, dir_right ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void ConfigureTimerForHz(uint32_t hz)
{
    if (!s_htim) return;
    if (hz < 1) hz = 1;
    if (hz > 20000) hz = 20000; // keep reasonable for first bringup

    // Choose a 1 MHz timer tick (easy math)
    // tim_clk depends on APB2 clock. We'll compute it safely.
    uint32_t pclk = HAL_RCC_GetPCLK2Freq();

    // If APB2 prescaler != 1, timer clock = 2 * PCLK2
    // (STM32 timer clock doubling rule)
    uint32_t cfgr = RCC->CFGR;
    uint32_t ppre2 = (cfgr >> RCC_CFGR_PPRE2_Pos) & 0x7u;
    uint32_t tim_clk = (ppre2 >= 4) ? (pclk * 2u) : pclk;

    uint32_t psc = (tim_clk / 1000000u);
    if (psc == 0) psc = 1;
    psc -= 1;

    uint32_t arr = (1000000u / hz);
    if (arr == 0) arr = 1;
    arr -= 1;

    __HAL_TIM_DISABLE(s_htim);

    __HAL_TIM_SET_PRESCALER(s_htim, (uint16_t)psc);
    __HAL_TIM_SET_AUTORELOAD(s_htim, (uint32_t)arr);

    // 50% duty STEP pulses
    __HAL_TIM_SET_COMPARE(s_htim, s_chL, (arr + 1u) / 2u);
    __HAL_TIM_SET_COMPARE(s_htim, s_chR, (arr + 1u) / 2u);

    __HAL_TIM_SET_COUNTER(s_htim, 0);

    __HAL_TIM_CLEAR_FLAG(s_htim, TIM_FLAG_UPDATE);
    __HAL_TIM_ENABLE(s_htim);
}

void Stepper_Init(TIM_HandleTypeDef *htim, uint32_t ch_left, uint32_t ch_right)
{
    s_htim = htim;
    s_chL = ch_left;
    s_chR = ch_right;

    s_busy = 0;
    s_target_steps = 0;
    s_steps = 0;

    Stepper_EnableDriver(0);
}

void Stepper_SetStepFreqHz(uint32_t hz)
{
    s_freq_hz = hz;
    // we only apply it when starting a move (or you can call ConfigureTimerForHz here)
}

void Stepper_Move(uint32_t steps, uint8_t dir_left, uint8_t dir_right)
{
    if (!s_htim) return;

    Stepper_SetDir(dir_left, dir_right);
    Stepper_EnableDriver(1);

    s_steps = 0;
    s_target_steps = steps; // 0 => continuous
    s_busy = 1;

    ConfigureTimerForHz(s_freq_hz);

    // Start PWM outputs on both channels
    HAL_TIM_PWM_Start(s_htim, s_chL);
    HAL_TIM_PWM_Start(s_htim, s_chR);

    // Enable update interrupt so we can count steps
    __HAL_TIM_CLEAR_FLAG(s_htim, TIM_FLAG_UPDATE);
    __HAL_TIM_ENABLE_IT(s_htim, TIM_IT_UPDATE);
}

void Stepper_Stop(void)
{
    if (!s_htim) return;

    __HAL_TIM_DISABLE_IT(s_htim, TIM_IT_UPDATE);

    HAL_TIM_PWM_Stop(s_htim, s_chL);
    HAL_TIM_PWM_Stop(s_htim, s_chR);

    Stepper_EnableDriver(0);

    s_busy = 0;
    s_target_steps = 0;
    s_steps = 0;
}

uint8_t Stepper_IsBusy(void)
{
    return s_busy;
}

void Stepper_OnTimerUpdate(TIM_HandleTypeDef *htim)
{
    if (!s_busy) return;
    if (htim != s_htim) return;

    // Each update event corresponds to one PWM period => one STEP pulse period.
    s_steps++;

    if (s_target_steps != 0 && s_steps >= s_target_steps) {
        Stepper_Stop();
    }
}