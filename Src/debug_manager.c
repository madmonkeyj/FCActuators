/**
  ******************************************************************************
  * @file    debug_manager.c
  * @brief   Non-blocking debug output manager implementation
  ******************************************************************************
  */

#include "debug_manager.h"
#include "usbd_cdc_if.h"
#include <stdio.h>
#include <string.h>

/* Debug queue configuration */
#define DEBUG_QUEUE_SIZE        4096
#define DEBUG_TX_BUFFER_SIZE    256
#define DEBUG_UPDATE_INTERVAL_MS 10  /* 100Hz max USB update rate */

/* Debug queue structure */
typedef struct {
    char buffer[DEBUG_QUEUE_SIZE];
    volatile uint32_t head;
    volatile uint32_t tail;
} DebugQueue_t;

/* Module state */
static DebugQueue_t debug_queue = {0};
static uint32_t last_usb_tx_time = 0;
static bool debug_initialized = false;
static uint8_t usb_tx_buffer[DEBUG_TX_BUFFER_SIZE];

/* Statistics */
static uint32_t messages_queued = 0;
static uint32_t messages_sent = 0;
static uint32_t messages_dropped = 0;

/* Private functions */
static void FlushDebugQueue(void);
static bool AddToQueue(const char *data, uint32_t length);

/**
 * @brief Initialize debug manager
 */
bool DebugManager_Init(void) {
    /* Clear queue */
    memset(&debug_queue, 0, sizeof(debug_queue));
    debug_queue.head = 0;
    debug_queue.tail = 0;

    /* Reset statistics */
    messages_queued = 0;
    messages_sent = 0;
    messages_dropped = 0;

    /* Initialize timing */
    last_usb_tx_time = HAL_GetTick();

    debug_initialized = true;
    return true;
}

/**
 * @brief Update debug manager - call from main loop
 */
void DebugManager_Update(void) {
    if (!debug_initialized) {
        return;
    }

    uint32_t current_time = HAL_GetTick();

    /* Flush debug queue at controlled rate */
    if (current_time - last_usb_tx_time >= DEBUG_UPDATE_INTERVAL_MS) {
        FlushDebugQueue();
        last_usb_tx_time = current_time;
    }
}

/**
 * @brief Non-blocking debug print with formatting
 */
void DebugPrint(const char *format, ...) {
    if (!debug_initialized) {
        return;
    }

    char temp_buffer[256];
    va_list args;

    va_start(args, format);
    int len = vsnprintf(temp_buffer, sizeof(temp_buffer), format, args);
    va_end(args);

    /* Ensure null termination */
    if (len >= sizeof(temp_buffer)) {
        len = sizeof(temp_buffer) - 1;
    }

    /* Add to queue */
    if (!AddToQueue(temp_buffer, len)) {
        messages_dropped++;
    } else {
        messages_queued++;
    }
}

/**
 * @brief Direct debug print (for critical errors only)
 */
void DebugPrintDirect(const char *str) {
    /* Bypass queue for critical messages */
    CDC_Transmit_FS((uint8_t*)str, strlen(str));
    /* Note: This may block briefly, use only for critical errors */
}

/**
 * @brief Add data to debug queue
 */
static bool AddToQueue(const char *data, uint32_t length) {
    if (!data || length == 0) {
        return false;
    }

    /* Disable interrupts for thread safety */
    __disable_irq();

    bool success = true;
    for (uint32_t i = 0; i < length; i++) {
        uint32_t next_head = (debug_queue.head + 1) % DEBUG_QUEUE_SIZE;

        if (next_head == debug_queue.tail) {
            /* Queue full - drop message */
            success = false;
            break;
        }

        debug_queue.buffer[debug_queue.head] = data[i];
        debug_queue.head = next_head;
    }

    __enable_irq();
    return success;
}

/**
 * @brief Flush debug queue to USB
 */
static void FlushDebugQueue(void) {
    uint32_t count = 0;

    /* Check if queue has data */
    if (debug_queue.tail == debug_queue.head) {
        return;  /* Queue empty */
    }

    /* Extract data from queue */
    __disable_irq();

    while ((debug_queue.tail != debug_queue.head) &&
           (count < DEBUG_TX_BUFFER_SIZE)) {
        usb_tx_buffer[count++] = debug_queue.buffer[debug_queue.tail];
        debug_queue.tail = (debug_queue.tail + 1) % DEBUG_QUEUE_SIZE;
    }

    __enable_irq();

    /* Send via USB if we have data */
    if (count > 0) {
        if (CDC_Transmit_FS(usb_tx_buffer, count) == USBD_OK) {
            messages_sent++;
        }
        /* If USB is busy, data stays in queue for next attempt */
    }
}
