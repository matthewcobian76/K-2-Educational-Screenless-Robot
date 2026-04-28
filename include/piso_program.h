#pragma once
#include <stdint.h>
#include "ir_proto.h"
#include "board_pins.h"

/*
 * piso_program.h
 *
 * Reads the chalkboard/PISO interface and converts the captured bitstream
 * into the robot's internal Cmd array.
 *
 * Hardware model:
 *   - MCU drives PISO_CLK
 *   - MCU drives PISO_SH/LD
 *   - MCU samples PISO_DATA through the IR receiver path on PC1
 */

void PISO_ReadBits(uint8_t bits[PISO_BIT_COUNT]);
void PISO_DecodeBitsToProgram(const uint8_t bits[PISO_BIT_COUNT], Cmd out[MAX_CMDS]);
uint16_t PISO_ReadIRRaw(void);