#pragma once
#include <stdint.h>

/*
 * app.h
 *
 * Top-level application layer entry point.
 *
 * main.c calls:
 *   App_Init()  - initialize software state and modules
 *   App_Start() - start any runtime services that need a post-init hook
 *   App_Task()  - run forever in the main loop
 *
 * Final robot behavior:
 *   - one combined button on PA0
 *   - PISO/chalkboard read path is the programming source
 *   - no UART-over-IR packet parser in the final design
 *   - executor advances command playback every 10 ms
 */

void App_Init(void);
void App_Start(void);
void App_Task(void);