/**
  ******************************************************************************
  * @file    flight_data_logger.h
  * @brief   High-Speed RAM-Buffered Flight Data Logger
  * @version 1.0
  ******************************************************************************
  * @description
  * Non-blocking data logger with RAM buffering strategy:
  * 1. Record phase: Fast RAM writes (~1µs, non-blocking)
  * 2. Flush phase: Transfer RAM to QSPI flash (blocking, post-operation)
  * 3. Download phase: Export as CSV via USB CDC
  *
  * Buffer capacity: 32KB / 22 bytes = ~1450 entries = 14.5s @ 100Hz
  ******************************************************************************
  */

#ifndef FLIGHT_DATA_LOGGER_H
#define FLIGHT_DATA_LOGGER_H

#include <stdint.h>
#include <stdbool.h>

/* ============================================================================
   CONFIGURATION
   ========================================================================= */

#define FLIGHT_LOG_BUFFER_SIZE      32768   /* 32KB RAM buffer */
#define FLIGHT_LOG_FLASH_BASE_ADDR  0x000000 /* QSPI flash start address */
#define FLIGHT_LOG_FLASH_SIZE       0x100000 /* 1MB reserved for logs */

/* ============================================================================
   DATA STRUCTURES
   ========================================================================= */

/**
 * @brief Flight log entry structure (22 bytes, packed)
 */
typedef struct __attribute__((packed)) {
    uint32_t timestamp_ms;        /* System timestamp */
    float pitch_cmd_rad;          /* Commanded pitch angle */
    float roll_cmd_rad;           /* Commanded roll angle */
    float pitch_actual_rad;       /* Actual pitch angle */
    float roll_actual_rad;        /* Actual roll angle */
    uint8_t control_mode;         /* Control mode byte */
    uint8_t fault_flags;          /* Fault/status flags */
} FlightLogEntry_t;

/**
 * @brief Logger states
 */
typedef enum {
    LOG_STATE_UNINITIALIZED = 0,
    LOG_STATE_IDLE,              /* Ready to record */
    LOG_STATE_RECORDING,         /* Active RAM capture */
    LOG_STATE_STOPPED,           /* Recording stopped, data in RAM */
    LOG_STATE_FLUSHING,          /* Writing RAM to flash */
    LOG_STATE_READY_DOWNLOAD,    /* Flash data ready for download */
    LOG_STATE_ERROR
} FlightLogState_t;

/**
 * @brief Logger statistics
 */
typedef struct {
    uint32_t total_entries_logged;      /* Total entries written to RAM */
    uint32_t total_entries_flushed;     /* Total entries written to flash */
    uint32_t buffer_overruns;           /* Times buffer was full */
    uint32_t flash_write_errors;        /* Flash write failures */
    uint32_t recording_duration_ms;     /* Duration of last recording */
    uint32_t flush_duration_ms;         /* Duration of last flush */
    uint32_t entries_in_buffer;         /* Current RAM entries */
    uint32_t entries_in_flash;          /* Current flash entries */
    float buffer_usage_percent;         /* RAM buffer utilization */
} FlightLogStats_t;

/**
 * @brief Logger configuration
 */
typedef struct {
    uint32_t ram_buffer_size;           /* RAM buffer size in bytes */
    uint32_t flash_base_address;        /* QSPI flash start address */
    uint32_t flash_reserved_size;       /* Flash space reserved for logs */
    bool auto_flush_on_stop;            /* Auto-flush when stopping */
} FlightLogConfig_t;

/* ============================================================================
   PUBLIC API
   ========================================================================= */

/**
 * @brief Initialize flight data logger
 * @param config: Logger configuration (NULL for defaults)
 * @return true if successful
 */
bool FlightLog_Init(const FlightLogConfig_t *config);

/**
 * @brief Start RAM recording (non-blocking)
 * @return true if recording started
 */
bool FlightLog_StartRecording(void);

/**
 * @brief Add entry to RAM buffer (FAST - call from control loop)
 * @param entry: Log entry to add
 * @return true if entry added successfully
 * @note Takes ~1µs, non-blocking
 */
bool FlightLog_AddEntry(const FlightLogEntry_t *entry);

/**
 * @brief Stop recording (keeps data in RAM)
 * @return true if stopped successfully
 */
bool FlightLog_StopRecording(void);

/**
 * @brief Flush RAM buffer to QSPI flash (BLOCKING)
 * @return true if flush successful
 * @note Call only when blocking is acceptable (after critical phase)
 */
bool FlightLog_FlushToFlash(void);

/**
 * @brief Download flash data as CSV via USB
 * @return true if download started
 * @note Non-blocking, streams data
 */
bool FlightLog_DownloadViaUSB(void);

/**
 * @brief Clear all logged data (RAM and flash)
 * @return true if cleared
 */
bool FlightLog_Clear(void);

/**
 * @brief Get logger statistics
 * @param stats: Pointer to stats structure
 * @return true if successful
 */
bool FlightLog_GetStats(FlightLogStats_t *stats);

/**
 * @brief Get current logger state
 * @return Current state
 */
FlightLogState_t FlightLog_GetState(void);

/**
 * @brief Get state as string
 * @param state: Logger state
 * @return State name string
 */
const char* FlightLog_GetStateString(FlightLogState_t state);

/**
 * @brief Update logger (call from main loop)
 * @note Handles USB download streaming
 */
void FlightLog_Update(void);

/**
 * @brief Process USB command
 * @param command: Command string (e.g., "START", "STOP", "FLUSH", "DOWNLOAD")
 * @return true if command processed
 */
bool FlightLog_ProcessCommand(const char *command);

/* ============================================================================
   HELPER MACROS
   ========================================================================= */

#define FLIGHT_LOG_MAX_ENTRIES  (FLIGHT_LOG_BUFFER_SIZE / sizeof(FlightLogEntry_t))

#endif /* FLIGHT_DATA_LOGGER_H */
