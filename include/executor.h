#pragma once
#include <stdint.h>
#include "ir_proto.h"

/*
 * executor.c runs the stored 16-command program while in ACTION state.
 *
 * Motion commands are STEP-COUNT based (better for 90-degree turns).
 * Non-motion commands (LED/sound) are time-based.
 */

void Executor_Reset(void);
void Executor_Load(const Cmd *cmds, uint8_t n);
void Executor_Start(void);

// called every 10ms in ACTION state; returns 1 when finished
int  Executor_Tick10ms(void);