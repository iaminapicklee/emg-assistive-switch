/*
 * app.h - EMG assistive switch, FreeRTOS application layer
 * ECED 4402 final project
 *
 * Call App_Init() once, after the CubeMX peripheral init and before the
 * scheduler starts (freertos.c, USER CODE BEGIN RTOS_THREADS).
 */
#ifndef APP_H
#define APP_H

#include "main.h"

void App_Init(void);

#endif /* APP_H */
