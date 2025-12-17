/**
  ******************************************************************************
  * @file    flight_data_logger.c
  * @brief   High-Speed RAM-Buffered Flight Data Logger Implementation
  ******************************************************************************
  */

#include "flight_data_logger.h"
#include "quadspi.h"
#include "debug_manager.h"
#include "tvc_receiver.h"
#include "servo_control.h"
#include <string.h>
#include <stdio.h>

/* ============================================================================
   PRIVATE DEFINITIONS
   ========================================================================= */

#define LOG_UPDATE_INTERVAL_MS      100     /* Download streaming rate */
#define LOG_CAPTURE_INTERVAL_MS     10      /* 100Hz data capture rate */
#define CSV_CHUNK_SIZE              512     /* USB transfer chunk size */

/* ============================================================================
   PRIVATE VARIABLES
   ========================================================================= */

/* Logger state */
static FlightLogState_t logger_state = LOG_STATE_UNINITIALIZED;
static FlightLogConfig_t logger_config = {0};
static FlightLogStats_t logger_stats = {0};

/* RAM buffer */
static uint8_t *ram_buffer = NULL;
static uint32_t ram_write_index = 0;
static uint32_t ram_entry_count = 0;

/* Flash management */
static uint32_t flash_write_address = 0;
static uint32_t flash_entry_count = 0;

/* Recording timing */
static uint32_t recording_start_time = 0;

/* Download state */
static uint32_t download_entry_index = 0;
static uint32_t last_update_time = 0;
static uint32_t last_capture_time = 0;
static bool download_active = false;

/* Statically allocated RAM buffer */
static uint8_t static_ram_buffer[FLIGHT_LOG_BUFFER_SIZE] __attribute__((aligned(4)));

uint32_t getter_failures = 0;


/* ============================================================================
   PRIVATE FUNCTION PROTOTYPES
   ========================================================================= */

static bool ValidateConfiguration(const FlightLogConfig_t *config);
static void UpdateStatistics(void);
static bool ReadEntryFromFlash(uint32_t index, FlightLogEntry_t *entry);
static void StreamCSVChunk(void);
static void FormatCSVHeader(char *buffer, size_t size);
static void FormatCSVEntry(const FlightLogEntry_t *entry, char *buffer, size_t size);
static void CollectFlightData(void);

/* ============================================================================
   PUBLIC API IMPLEMENTATION
   ========================================================================= */

/**
 * @brief Initialize flight data logger
 */
bool FlightLog_Init(const FlightLogConfig_t *config) {
    /* Use default config if NULL */
    if (config == NULL) {
        logger_config.ram_buffer_size = FLIGHT_LOG_BUFFER_SIZE;
        logger_config.flash_base_address = FLIGHT_LOG_FLASH_BASE_ADDR;
        logger_config.flash_reserved_size = FLIGHT_LOG_FLASH_SIZE;
        logger_config.auto_flush_on_stop = false;
    } else {
        if (!ValidateConfiguration(config)) {
            return false;
        }
        logger_config = *config;
    }

    /* Initialize RAM buffer (use static allocation) */
    ram_buffer = static_ram_buffer;
    memset(ram_buffer, 0, logger_config.ram_buffer_size);

    /* Reset state */
    ram_write_index = 0;
    ram_entry_count = 0;
    flash_write_address = logger_config.flash_base_address;
    flash_entry_count = 0;
    download_entry_index = 0;
    download_active = false;

    /* Clear statistics */
    memset(&logger_stats, 0, sizeof(logger_stats));

    /* Set state */
    logger_state = LOG_STATE_IDLE;
    last_update_time = HAL_GetTick();

    DebugPrint("FlightLog: Initialized (Buffer=%lu bytes, Max=%lu entries)\r\n",
               logger_config.ram_buffer_size, FLIGHT_LOG_MAX_ENTRIES);

    return true;
}

/**
 * @brief Start RAM recording
 */
bool FlightLog_StartRecording(void) {
    if (logger_state != LOG_STATE_IDLE) {
        return false;
    }

    /* Clear RAM buffer */
    ram_write_index = 0;
    ram_entry_count = 0;

    /* Record start time */
    recording_start_time = HAL_GetTick();

    /* Change state */
    logger_state = LOG_STATE_RECORDING;

    DebugPrint("FlightLog: Recording STARTED\r\n");
    return true;
}

/**
 * @brief Add entry to RAM buffer (ULTRA-FAST)
 */
bool FlightLog_AddEntry(const FlightLogEntry_t *entry) {
    if (logger_state != LOG_STATE_RECORDING || entry == NULL) {
        return false;
    }

    /* Check buffer space */
    uint32_t entry_size = sizeof(FlightLogEntry_t);
    if (ram_write_index + entry_size > logger_config.ram_buffer_size) {
        logger_stats.buffer_overruns++;
        return false;
    }

    /* Fast memcpy to RAM (~1µs on STM32G4 @ 170MHz) */
    memcpy(&ram_buffer[ram_write_index], entry, entry_size);

    ram_write_index += entry_size;
    ram_entry_count++;
    logger_stats.total_entries_logged++;

    return true;
}

/**
 * @brief Stop recording
 */
bool FlightLog_StopRecording(void) {
    if (logger_state != LOG_STATE_RECORDING) {
        return false;
    }

    /* Calculate recording duration */
    logger_stats.recording_duration_ms = HAL_GetTick() - recording_start_time;
    logger_stats.entries_in_buffer = ram_entry_count;

    /* Change state */
    logger_state = LOG_STATE_STOPPED;

    DebugPrint("FlightLog: Recording STOPPED (%lu entries, %lu ms)\r\n",
               ram_entry_count, logger_stats.recording_duration_ms);

    /* Auto-flush if configured */
    if (logger_config.auto_flush_on_stop) {
        return FlightLog_FlushToFlash();
    }

    return true;
}

/**
 * @brief Flush RAM buffer to QSPI flash (BLOCKING)
 */
bool FlightLog_FlushToFlash(void) {
    if (logger_state != LOG_STATE_STOPPED) {
        return false;
    }

    if (ram_entry_count == 0) {
        DebugPrint("FlightLog: No data to flush\r\n");
        return true;
    }

    logger_state = LOG_STATE_FLUSHING;
    uint32_t flush_start = HAL_GetTick();

    /* Calculate flash requirements */
    uint32_t total_bytes = ram_entry_count * sizeof(FlightLogEntry_t);
    uint32_t sectors_needed = (total_bytes + 4095) / 4096;  /* 4KB sectors */

    /* Erase required sectors */
    for (uint32_t i = 0; i < sectors_needed; i++) {
        uint32_t sector_addr = logger_config.flash_base_address + (i * 4096);
        if (QSPI_Simple_Erase(sector_addr) != HAL_OK) {
            logger_stats.flash_write_errors++;
            logger_state = LOG_STATE_ERROR;
            return false;
        }
    }

    /* Write data to flash */
    if (QSPI_Quad_Write(ram_buffer, logger_config.flash_base_address, total_bytes) != HAL_OK) {
        logger_stats.flash_write_errors++;
        logger_state = LOG_STATE_ERROR;
        return false;
    }

    /* Update statistics */
    flash_entry_count = ram_entry_count;
    logger_stats.total_entries_flushed = flash_entry_count;
    logger_stats.entries_in_flash = flash_entry_count;
    logger_stats.flush_duration_ms = HAL_GetTick() - flush_start;

    /* Change state */
    logger_state = LOG_STATE_READY_DOWNLOAD;

    return true;
}

/**
 * @brief Download flash data as CSV via USB
 */
bool FlightLog_DownloadViaUSB(void) {
    if (logger_state != LOG_STATE_READY_DOWNLOAD) {
        // DebugPrint("FlightLog: No data ready...\r\n");  // REMOVE THIS
        return false;
    }

    download_entry_index = 0;
    download_active = true;

    // Output CSV header - USE DebugPrint here, it's before streaming
    char header[256];
    FormatCSVHeader(header, sizeof(header));
    DebugPrint("%s", header);

    // DebugPrint("FlightLog: Starting CSV download...\r\n");  // REMOVE THIS
    return true;
}

/**
 * @brief Clear all logged data
 */
bool FlightLog_Clear(void) {
    if (logger_state == LOG_STATE_RECORDING || logger_state == LOG_STATE_FLUSHING) {
        return false;
    }

    /* Clear RAM */
    ram_write_index = 0;
    ram_entry_count = 0;
    memset(ram_buffer, 0, logger_config.ram_buffer_size);

    /* Clear flash tracking */
    flash_entry_count = 0;
    download_entry_index = 0;
    download_active = false;

    /* Reset some statistics */
    logger_stats.entries_in_buffer = 0;
    logger_stats.entries_in_flash = 0;

    logger_state = LOG_STATE_IDLE;

    DebugPrint("FlightLog: Cleared\r\n");
    return true;
}

/**
 * @brief Get logger statistics
 */
bool FlightLog_GetStats(FlightLogStats_t *stats) {
    if (stats == NULL) {
        return false;
    }

    UpdateStatistics();
    *stats = logger_stats;
    return true;
}

/**
 * @brief Get current logger state
 */
FlightLogState_t FlightLog_GetState(void) {
    return logger_state;
}

/**
 * @brief Get state as string
 */
const char* FlightLog_GetStateString(FlightLogState_t state) {
    switch (state) {
        case LOG_STATE_UNINITIALIZED: return "UNINITIALIZED";
        case LOG_STATE_IDLE:          return "IDLE";
        case LOG_STATE_RECORDING:     return "RECORDING";
        case LOG_STATE_STOPPED:       return "STOPPED";
        case LOG_STATE_FLUSHING:      return "FLUSHING";
        case LOG_STATE_READY_DOWNLOAD: return "READY_DOWNLOAD";
        case LOG_STATE_ERROR:         return "ERROR";
        default:                      return "UNKNOWN";
    }
}

/**
 * @brief Update logger (call from main loop)
 */
void FlightLog_Update(void) {
    uint32_t current_time = HAL_GetTick();

    /* High priority: Collect flight data at 100Hz when recording */
    if (current_time - last_capture_time >= LOG_CAPTURE_INTERVAL_MS) {
        CollectFlightData();
        last_capture_time = current_time;
    }

    /* Medium priority: Handle CSV download streaming */
    if (download_active && (current_time - last_update_time >= LOG_UPDATE_INTERVAL_MS)) {
        StreamCSVChunk();
        last_update_time = current_time;
    }

    /* Low priority: Update statistics */
    if (current_time - last_update_time >= 1000) {
        UpdateStatistics();
    }
}

/**
 * @brief Process USB command
 */
bool FlightLog_ProcessCommand(const char *command) {
    if (command == NULL) {
        return false;
    }

    if (strcmp(command, "START") == 0 || strcmp(command, "start") == 0) {
        return FlightLog_StartRecording();
    }
    else if (strcmp(command, "STOP") == 0 || strcmp(command, "stop") == 0) {
        return FlightLog_StopRecording();
    }
    else if (strcmp(command, "FLUSH") == 0 || strcmp(command, "flush") == 0) {
        return FlightLog_FlushToFlash();
    }
    else if (strcmp(command, "DOWNLOAD") == 0 || strcmp(command, "download") == 0) {
        return FlightLog_DownloadViaUSB();
    }
    else if (strcmp(command, "CLEAR") == 0 || strcmp(command, "clear") == 0) {
        return FlightLog_Clear();
    }
    else if (strcmp(command, "STATS") == 0 || strcmp(command, "stats") == 0) {
        FlightLogStats_t stats;
        if (FlightLog_GetStats(&stats)) {
            DebugPrint("=== Flight Log Statistics ===\r\n");
            DebugPrint("State: %s\r\n", FlightLog_GetStateString(logger_state));
            DebugPrint("Total Logged: %lu entries\r\n", stats.total_entries_logged);
            DebugPrint("Total Flushed: %lu entries\r\n", stats.total_entries_flushed);
            DebugPrint("In Buffer: %lu entries\r\n", stats.entries_in_buffer);
            DebugPrint("In Flash: %lu entries\r\n", stats.entries_in_flash);
            DebugPrint("Buffer Usage: %.1f%%\r\n", stats.buffer_usage_percent);
            DebugPrint("Overruns: %lu\r\n", stats.buffer_overruns);
            DebugPrint("Flash Errors: %lu\r\n", stats.flash_write_errors);
            DebugPrint("Last Recording: %lu ms\r\n", stats.recording_duration_ms);
            DebugPrint("Last Flush: %lu ms\r\n", stats.flush_duration_ms);
            return true;
        }
        return false;
    }

    return false;
}

/* ============================================================================
   PRIVATE HELPER FUNCTIONS
   ========================================================================= */

/**
 * @brief Validate configuration
 */
static bool ValidateConfiguration(const FlightLogConfig_t *config) {
    if (config->ram_buffer_size == 0 || config->ram_buffer_size > FLIGHT_LOG_BUFFER_SIZE) {
        return false;
    }
    if (config->flash_reserved_size == 0) {
        return false;
    }
    return true;
}

/**
 * @brief Update statistics
 */
static void UpdateStatistics(void) {
    logger_stats.entries_in_buffer = ram_entry_count;

    uint32_t max_entries = logger_config.ram_buffer_size / sizeof(FlightLogEntry_t);
    logger_stats.buffer_usage_percent = (float)ram_entry_count / max_entries * 100.0f;
}

/**
 * @brief Collect flight data from system modules
 */
static void CollectFlightData(void) {
    if (logger_state != LOG_STATE_RECORDING) {
        return;
    }

    FlightLogEntry_t entry = {0};
    entry.timestamp_ms = HAL_GetTick();

    TVC_CommandPacket_t tvc_packet;
    if (TVC_Receiver_GetLastPacket(&tvc_packet)) {
        entry.pitch_cmd_rad = tvc_packet.pitch_command_rad;
        entry.roll_cmd_rad = tvc_packet.roll_command_rad;
        entry.control_mode = tvc_packet.control_mode;
        entry.fault_flags = tvc_packet.fault_flags;
    } else {
        getter_failures++;  // Add this line
        entry.pitch_cmd_rad = 0.0f;
        entry.roll_cmd_rad = 0.0f;
        entry.control_mode = 0;
        entry.fault_flags = 0;
    }

    /* Get actual servo positions */
    ServoStatus_t servo_status;
    if (Servo_GetStatus(&servo_status)) {
        entry.pitch_actual_rad = servo_status.pitch_angle_rad;
        entry.roll_actual_rad = servo_status.roll_angle_rad;
    } else {
        /* No valid servo data - use zeros */
        entry.pitch_actual_rad = 0.0f;
        entry.roll_actual_rad = 0.0f;
    }

    /* Add entry to RAM buffer */
    FlightLog_AddEntry(&entry);
}

/**
 * @brief Stream CSV chunk via USB
 */
static void StreamCSVChunk(void) {
    if (!download_active || download_entry_index >= flash_entry_count) {
        if (download_active) {
            DebugPrint("\r\nFlightLog: Download complete\r\n");
            download_active = false;
        }
        return;
    }

    /* Read and format entries in chunks */
    FlightLogEntry_t entry;
    char csv_line[128];
    uint32_t entries_this_chunk = 0;

    while (download_entry_index < flash_entry_count && entries_this_chunk < 10) {
        if (ReadEntryFromFlash(download_entry_index, &entry)) {
            FormatCSVEntry(&entry, csv_line, sizeof(csv_line));
            DebugPrint("%s", csv_line);
            download_entry_index++;
            entries_this_chunk++;
        } else {
            break;
        }
    }
}

/**
 * @brief Read entry from flash
 */
static bool ReadEntryFromFlash(uint32_t index, FlightLogEntry_t *entry) {
    if (entry == NULL || index >= flash_entry_count) {
        return false;
    }

    uint32_t address = logger_config.flash_base_address + (index * sizeof(FlightLogEntry_t));

    if (QSPI_Quad_Read((uint8_t*)entry, address, sizeof(FlightLogEntry_t)) != HAL_OK) {
        return false;
    }

    return true;
}

/**
 * @brief Format CSV header
 */
static void FormatCSVHeader(char *buffer, size_t size) {
    snprintf(buffer, size,
             "\r\n=== FLIGHT DATA LOG ===\r\n"
             "timestamp_ms,pitch_cmd_rad,roll_cmd_rad,pitch_actual_rad,roll_actual_rad,mode,faults\r\n");
}

/**
 * @brief Format CSV entry
 */
static void FormatCSVEntry(const FlightLogEntry_t *entry, char *buffer, size_t size) {
    snprintf(buffer, size, "%lu,%.6f,%.6f,%.6f,%.6f,%u,%u\r\n",
             entry->timestamp_ms,
             entry->pitch_cmd_rad,
             entry->roll_cmd_rad,
             entry->pitch_actual_rad,
             entry->roll_actual_rad,
             entry->control_mode,
             entry->fault_flags);
}
