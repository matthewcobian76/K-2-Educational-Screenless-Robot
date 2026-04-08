#pragma once
#include <stdint.h>
#include "ir_proto.h"
#include "board_pins.h"

void PISO_ReadBits(uint8_t bits[PISO_BIT_COUNT]);
void PISO_DecodeBitsToProgram(const uint8_t bits[PISO_BIT_COUNT], Cmd out[MAX_CMDS]);
uint16_t PISO_ReadIRRaw(void);