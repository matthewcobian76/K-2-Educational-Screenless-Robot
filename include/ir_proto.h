#pragma once
#include <stdint.h>

/*
 * UART-over-IR packet format (Chalkboard -> Robot):
 *
 *   0x55 0x55 0x55   preamble
 *   0x7E             start
 *   ver              version
 *   0x10             count (16)
 *   payload[16]      16 bytes, each byte: (param<<3) | opcode
 *   checksum         XOR of ver, count, payload bytes
 *   0x7F             end
 *
 * opcode = bits[2:0] (0..7)
 * param  = bits[7:3] (0..31)
 */

typedef struct {
    uint8_t op;
    uint8_t param;
} Cmd;

#define MAX_CMDS 16

void IRProto_Reset(void);

/*
 * Returns:
 *   0  = still parsing / no complete packet yet
 *   1  = complete valid program received
 *  -1  = detected an error (checksum, framing, wrong count)
 */
int IRProto_FeedByte(uint8_t b);

void IRProto_GetProgram(Cmd out[MAX_CMDS]);