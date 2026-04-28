#pragma once
#include <stdint.h>

/*
 * ir_proto.h
 *
 * Legacy UART-over-IR packet definitions.
 *
 * In the current final robot direction, the UART parser path is no longer
 * the main programming method. This header is being kept temporarily
 * because it still defines:
 *   - Cmd
 *   - MAX_CMDS
 *
 * Once the project is stable, move Cmd and MAX_CMDS into a dedicated
 * commands.h file and retire ir_proto.* entirely if no UART parser remains.
 */

typedef struct {
    uint8_t op;
    uint8_t param;
} Cmd;

#define MAX_CMDS 16

void IRProto_Reset(void);
int IRProto_FeedByte(uint8_t b);
void IRProto_GetProgram(Cmd out[MAX_CMDS]);