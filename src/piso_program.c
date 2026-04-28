#include "piso_program.h"
#include "board_pins.h"
#include "stm32f4xx_hal.h"
#include "Adc.h"
#include <stdio.h>
#include <stdint.h>

/*
 * piso_program.c
 *
 * This file implements the robot's chalkboard/PISO program capture path.
 *
 * Hardware model:
 *   - The robot drives the PISO control signals:
 *       PISO_CLK   -> clock line
 *       PISO_SHLD  -> shift/load select
 *
 *   - The chalkboard/PISO system returns serial data through an IR emitter.
 *
 *   - The robot reads that returned signal through its IR receiver path on PC1,
 *     which is currently treated as an analog input sampled by the ADC.
 *
 * High-level job of this file:
 *   1. Tell the PISO hardware to load its parallel inputs
 *   2. Clock the serial data out one bit at a time
 *   3. Sample the IR receiver signal for each bit
 *   4. Threshold each sample into 0 or 1
 *   5. Decode the bitstream into Cmd entries for the robot program
 *
 * Important final-design note:
 * This is NOT a UART parser path.
 * The robot is synchronously reading a bitstream using explicit clock pulses.
 */

/*
 * piso_clk_pulse()
 *
 * Generates one clock pulse on the PISO clock line.
 *
 * Current pulse shape:
 *   low -> high -> low
 *
 * Small delays are inserted so the external chalkboard/PISO hardware has time
 * to settle before the next stage. These timings can be tuned later if needed.
 */
static void piso_clk_pulse(void)
{
    HAL_GPIO_WritePin(PISO_CLK_GPIO_Port, PISO_CLK_Pin, GPIO_PIN_RESET);
    HAL_Delay(1);

    HAL_GPIO_WritePin(PISO_CLK_GPIO_Port, PISO_CLK_Pin, GPIO_PIN_SET);
    HAL_Delay(1);

    HAL_GPIO_WritePin(PISO_CLK_GPIO_Port, PISO_CLK_Pin, GPIO_PIN_RESET);
    HAL_Delay(1);
}

/*
 * PISO_ReadIRRaw()
 *
 * Reads the raw analog value from the IR receiver path.
 *
 * Final hardware currently uses PC1 as the analog input for the returned
 * PISO/chalkboard data signal. In the existing ADC library, that is read
 * through ADC_Read(ADC_3).
 *
 * If the ADC library/channel mapping changes later, this is the one place
 * that likely needs to be updated.
 */
uint16_t PISO_ReadIRRaw(void)
{
    /* PC1 analog input path */
    return ADC_Read(ADC_3);
}

/*
 * piso_sample_avg()
 *
 * Takes a few quick ADC samples and averages them.
 *
 * This helps reduce noise and makes the bit decision more stable than using
 * a single raw ADC read.
 */
static uint16_t piso_sample_avg(void)
{
    uint32_t acc = 0u;

    for (uint8_t i = 0; i < 4u; i++) {
        acc += PISO_ReadIRRaw();
        HAL_Delay(1);
    }

    return (uint16_t)(acc / 4u);
}

/*
 * piso_sample_bit_from_avg()
 *
 * Converts an averaged ADC reading into a logic bit.
 *
 * If the reading is above PISO_ADC_THRESHOLD, treat it as a 1.
 * Otherwise treat it as a 0.
 *
 * This threshold will likely need final tuning on the real robot hardware.
 */
static uint8_t piso_sample_bit_from_avg(uint16_t avg)
{
    return (avg > PISO_ADC_THRESHOLD) ? 1u : 0u;
}

/*
 * PISO_ReadBits()
 *
 * Captures the full serial bitstream from the chalkboard/PISO interface.
 *
 * Sequence used here:
 *   1. Drive SH/LD low to load the current parallel input state
 *   2. Pulse the clock once while SH/LD is low
 *   3. Drive SH/LD high to enter shift mode
 *   4. Repeatedly:
 *        - sample the current data bit
 *        - pulse the clock to shift the next bit out
 *
 * This matches the sequence described in the PISO breadboard notes.
 */
void PISO_ReadBits(uint8_t bits[PISO_BIT_COUNT])
{
    /* 1) Load the parallel inputs into the shift-register chain */
    HAL_GPIO_WritePin(PISO_SHLD_GPIO_Port, PISO_SHLD_Pin, GPIO_PIN_RESET);
    HAL_Delay(1);

    /*
     * The breadboard/PISO notes indicated:
     *   SH/LD = 0
     *   pulse clock
     *   SH/LD = 1
     */
    piso_clk_pulse();
    HAL_Delay(1);

    /* 2) Enter shift mode so serial data can be clocked out */
    HAL_GPIO_WritePin(PISO_SHLD_GPIO_Port, PISO_SHLD_Pin, GPIO_PIN_SET);
    HAL_Delay(1);

    /*
     * 3) Read each current bit, then shift the next bit out.
     *
     * The current bit is sampled before the next clock pulse so the code
     * captures the present serial output state.
     */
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

/*
 * PISO_DecodeBitsToProgram()
 *
 * Converts the raw captured bitstream into the robot's Cmd array.
 *
 * Current encoding rule:
 *   - 16 raw bits are grouped into 3-bit command chunks
 *   - each 3-bit chunk becomes one opcode
 *   - param is currently assigned a placeholder value of 1
 *
 * With 16 bits total:
 *   - 5 full commands can be decoded (15 bits used)
 *   - 1 leftover bit is ignored
 *
 * Any unused command slots are cleared to NOP.
 */
void PISO_DecodeBitsToProgram(const uint8_t bits[PISO_BIT_COUNT], Cmd out[MAX_CMDS])
{
    /* Clear the whole output program to NOP by default */
    for (uint8_t i = 0; i < MAX_CMDS; i++) {
        out[i].op = 0u;
        out[i].param = 0u;
    }

    /*
     * Decode 5 complete 3-bit command values from the 16-bit capture.
     * Bit order is preserved the same way as the earlier bench logic.
     */
    for (uint8_t cmd = 0; cmd < 5u; cmd++) {
        uint8_t b0 = bits[cmd * 3u + 0u];
        uint8_t b1 = bits[cmd * 3u + 1u];
        uint8_t b2 = bits[cmd * 3u + 2u];

        out[cmd].op = (uint8_t)((b0 << 2) | (b1 << 1) | b2);
        out[cmd].param = 1u;   /* placeholder scale for now */
    }
}