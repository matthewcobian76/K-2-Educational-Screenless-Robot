#include "piso_program.h"
#include "board_pins.h"
#include "stm32f4xx_hal.h"
#include "Adc.h"
#include <stdio.h>

/* If you already have ADC1 in your project, use that handle here */
extern ADC_HandleTypeDef hadc1;

static void piso_clk_pulse(void)
{
    HAL_GPIO_WritePin(PISO_CLK_GPIO_Port, PISO_CLK_Pin, GPIO_PIN_RESET);
    HAL_Delay(20);
    HAL_GPIO_WritePin(PISO_CLK_GPIO_Port, PISO_CLK_Pin, GPIO_PIN_SET);
    HAL_Delay(20);
    HAL_GPIO_WritePin(PISO_CLK_GPIO_Port, PISO_CLK_Pin, GPIO_PIN_RESET);
    HAL_Delay(20);
}

uint16_t PISO_ReadIRRaw(void)
{
    return ADC_Read(ADC_3);   /* PC1 / ADC_CHANNEL_11 */
}

static uint16_t piso_sample_avg(void)
{
    uint32_t acc = 0;
    for (int i = 0; i < 4; i++) {
        acc += PISO_ReadIRRaw();
        HAL_Delay(1);
    }
    return (uint16_t)(acc / 4u);
}

static uint8_t piso_sample_bit_from_avg(uint16_t avg)
{
    return (avg < PISO_ADC_THRESHOLD) ? 1u : 0u;
}

void PISO_ReadBits(uint8_t bits[PISO_BIT_COUNT])
{
    /* 1) Load parallel inputs into the shift register */
    HAL_GPIO_WritePin(PISO_SHLD_GPIO_Port, PISO_SHLD_Pin, GPIO_PIN_RESET);
    HAL_Delay(1);

    /* Required load clock pulse while SH/LD is low */
    piso_clk_pulse();
    HAL_Delay(1);

    /* 2) Enter shift mode */
    HAL_GPIO_WritePin(PISO_SHLD_GPIO_Port, PISO_SHLD_Pin, GPIO_PIN_SET);
    HAL_Delay(1);

    /* 3) Read current serial output, then shift to next bit */
    for (uint8_t i = 0; i < PISO_BIT_COUNT; i++) {
        uint16_t avg = piso_sample_avg();
        bits[i] = piso_sample_bit_from_avg(avg);

        printf("[PISO] bit[%u] avg=%u -> %u\r\n",
               (unsigned)i,
               (unsigned)avg,
               (unsigned)bits[i]);

        piso_clk_pulse();
    }
}

void PISO_DecodeBitsToProgram(const uint8_t bits[PISO_BIT_COUNT], Cmd out[MAX_CMDS])
{
    /* Clear everything to NOP */
    for (int i = 0; i < MAX_CMDS; i++) {
        out[i].op = 0;
        out[i].param = 0;
    }

    /* 16 bits -> 5 full 3-bit commands, 1 leftover bit ignored */
    for (int cmd = 0; cmd < 5; cmd++) {
        uint8_t b0 = bits[cmd * 3 + 0];
        uint8_t b1 = bits[cmd * 3 + 1];
        uint8_t b2 = bits[cmd * 3 + 2];

        out[cmd].op = (uint8_t)((b0 << 2) | (b1 << 1) | b2);
        out[cmd].param = 1;  /* placeholder scale for now */
    }
}