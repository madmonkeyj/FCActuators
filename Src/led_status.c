/**
  ******************************************************************************
  * @file    led_status.c
  * @brief   LED Status Indicator Module Implementation
  ******************************************************************************
  */

#include "led_status.h"
#include "tvc_receiver.h"
#include "flight_data_logger.h"

/* Update interval */
#define LED_UPDATE_INTERVAL_MS    100    /* 10Hz update rate */
#define HEARTBEAT_INTERVAL_MS     500    /* 1Hz toggle (500ms on, 500ms off) */

/* Module state */
static bool led_initialized = false;
static uint32_t last_update = 0;
static uint32_t last_heartbeat_toggle = 0;
static bool heartbeat_state = false;

/**
 * @brief Initialize LED status module
 */
bool LEDStatus_Init(void) {
    /* Turn all LEDs off initially */
    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_RESET);

    last_update = HAL_GetTick();
    last_heartbeat_toggle = HAL_GetTick();
    heartbeat_state = false;
    led_initialized = true;

    return true;
}

/**
 * @brief Update LED states
 */
void LEDStatus_Update(void) {
    if (!led_initialized) {
        return;
    }

    uint32_t current_time = HAL_GetTick();

    /* Rate limit updates */
    if (current_time - last_update < LED_UPDATE_INTERVAL_MS) {
        return;
    }
    last_update = current_time;

    /* LED1: Heartbeat - toggle at 1Hz */
    if (current_time - last_heartbeat_toggle >= HEARTBEAT_INTERVAL_MS) {
        heartbeat_state = !heartbeat_state;
        HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin,
                          heartbeat_state ? GPIO_PIN_SET : GPIO_PIN_RESET);
        last_heartbeat_toggle = current_time;
    }

    /* LED2: TVC Link Status */
    if (TVC_Receiver_IsHealthy()) {
        HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);
    }

    /* LED3: Recording Status */
    FlightLogState_t log_state = FlightLog_GetState();
    if (log_state == LOG_STATE_RECORDING) {
        HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_RESET);
    }
}
