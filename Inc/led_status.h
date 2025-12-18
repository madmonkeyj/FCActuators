/**
  ******************************************************************************
  * @file    led_status.h
  * @brief   LED Status Indicator Module
  ******************************************************************************
  * LED Assignments:
  *   LED1 (PC12): Heartbeat - toggles at 1Hz when system running
  *   LED2 (PD2):  TVC Link  - on when receiving commands, off on timeout
  *   LED3 (PB3):  Recording - on when flight data recording active
  ******************************************************************************
  */

#ifndef LED_STATUS_H
#define LED_STATUS_H

#include "main.h"
#include <stdbool.h>

/**
 * @brief Initialize LED status module
 * @return true if successful
 */
bool LEDStatus_Init(void);

/**
 * @brief Update LED states (call from main loop)
 * @note Non-blocking, manages its own timing
 */
void LEDStatus_Update(void);

#endif /* LED_STATUS_H */
