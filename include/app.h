#pragma once
#include <stdint.h>

/*
 * app.h / app.c
 * --------------
 * This is the "application layer entry point".
 *
 * main.c calls:
 *   App_Init()  - initialize software state (FSM, parser, executor, drivers)
 *   App_Start() - start interrupts (USART6 RX, etc.)
 *   App_Task()  - run forever in main loop:
 *                - parse incoming UART bytes (from ring buffer)
 *                - detect disconnects (no UART activity)
 *                - dispatch events to the FSM
 *                - tick the ACTION executor (10ms)
 */

void App_Init(void);
void App_Start(void);
void App_Task(void);