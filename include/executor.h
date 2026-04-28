#pragma once
#include <stdint.h>
#include "ir_proto.h"

/*
 * executor.h
 *
 * Runs the stored command program while the robot is in ACTION state.
 *
 * Final execution model:
 *   - commands are stored as Cmd entries
 *   - motion commands are time-based
 *   - non-motion commands are also time-based
 *   - Executor_Tick10ms() is called from app.c every 10 ms
 *
 * Note:
 *   This header still includes ir_proto.h only because Cmd and MAX_CMDS
 *   currently live there. Later, those shared definitions should move into
 *   a small dedicated commands.h file.
 */

void Executor_Reset(void);
void Executor_Load(const Cmd *cmds, uint8_t n);
void Executor_Start(void);

/* Called every 10 ms while in ACTION; returns 1 when the program is finished */
int Executor_Tick10ms(void);