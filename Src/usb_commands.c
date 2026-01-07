/**
  ******************************************************************************
  * @file    usb_commands.c
  * @brief   USB Command Interface - Integrated with FlightLog
  ******************************************************************************
  */

#include "usb_commands.h"
#include "flight_data_logger.h"  // Changed from data_logger.h
#include "tvc_receiver.h"
#include "servo_control.h"
#include "usbd_cdc_if.h"
#include "quadspi.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

/* Private constants */
#define USB_CMD_BUFFER_SIZE     64
#define USB_RESPONSE_BUFFER_SIZE 256
#define USB_RX_BUFFER_SIZE      128

/* Private variables */
static bool usb_commands_initialized = false;
static USBCommandCallback_t custom_callback = NULL;

/* Command processing */
static char usb_command_buffer[USB_CMD_BUFFER_SIZE];
static volatile bool usb_command_ready = false;

/* USB receive buffer */
static char usb_rx_buffer[USB_RX_BUFFER_SIZE];
static uint16_t usb_rx_index = 0;

/* Response handling */
static char response_buffer[USB_RESPONSE_BUFFER_SIZE];

/* Private function prototypes */
static USBCommandStatus_t ProcessBuiltinCommand(const char* command, char* response, size_t response_size);
static void ConvertToLowercase(char* str);

/**
 * @brief Initialize USB command interface
 */
bool USBCommands_Init(void) {
    // Clear all buffers
    memset(usb_command_buffer, 0, sizeof(usb_command_buffer));
    memset(usb_rx_buffer, 0, sizeof(usb_rx_buffer));
    memset(response_buffer, 0, sizeof(response_buffer));

    // Reset state
    usb_command_ready = false;
    usb_rx_index = 0;
    custom_callback = NULL;

    usb_commands_initialized = true;
    return true;
}

/**
 * @brief Update USB command interface
 */
void USBCommands_Update(void) {
    if (!usb_commands_initialized) {
        return;
    }

    // Process pending command
    if (usb_command_ready) {
        // Clear response buffer
        memset(response_buffer, 0, sizeof(response_buffer));

        // Try built-in commands first
        USBCommandStatus_t status = ProcessBuiltinCommand(usb_command_buffer, response_buffer, sizeof(response_buffer));

        // If not a built-in command, try custom callback
        if (status == USB_CMD_INVALID && custom_callback) {
            status = custom_callback(usb_command_buffer, response_buffer, sizeof(response_buffer));
        }

        // Send response
        if (strlen(response_buffer) > 0) {
            USBCommands_SendResponse(response_buffer);
        } else {
            // Default response for unhandled commands
            USBCommands_SendResponse("Unknown command");
        }

        // Clear command
        usb_command_ready = false;
        memset(usb_command_buffer, 0, sizeof(usb_command_buffer));
    }
}

/**
 * @brief Register custom command callback
 */
void USBCommands_RegisterCallback(USBCommandCallback_t callback) {
    custom_callback = callback;
}

/**
 * @brief Process received USB data
 */
void USBCommands_ProcessReceivedData(uint8_t* data, uint32_t length) {
    if (!usb_commands_initialized || !data) {
        return;
    }

    // Process each received byte
    for (uint32_t i = 0; i < length; i++) {
        char ch = (char)data[i];

        // Check for command termination
        if (ch == '\r' || ch == '\n') {
            if (usb_rx_index > 0) {
                // Null terminate
                usb_rx_buffer[usb_rx_index] = '\0';

                // Copy to command buffer if not already processing a command
                if (!usb_command_ready) {
                    strncpy(usb_command_buffer, usb_rx_buffer, sizeof(usb_command_buffer) - 1);
                    usb_command_buffer[sizeof(usb_command_buffer) - 1] = '\0';
                    usb_command_ready = true;
                }

                // Reset receive buffer
                usb_rx_index = 0;
                memset(usb_rx_buffer, 0, sizeof(usb_rx_buffer));
            }
        }
        // Add printable characters to buffer
        else if (ch >= 32 && ch <= 126 && usb_rx_index < sizeof(usb_rx_buffer) - 1) {
            usb_rx_buffer[usb_rx_index++] = ch;
        }
    }
}

/**
 * @brief Send response via USB
 */
bool USBCommands_SendResponse(const char* response) {
    if (!usb_commands_initialized || !response) {
        return false;
    }

    // Send via USB CDC without extra formatting
    uint8_t result = CDC_Transmit_FS((uint8_t*)response, strlen(response));

    // Add newline
    CDC_Transmit_FS((uint8_t*)"\r\n", 2);

    return (result == USBD_OK);
}

/**
 * @brief Check if USB command interface is ready
 */
bool USBCommands_IsReady(void) {
    return usb_commands_initialized;
}

/**
 * @brief Process built-in commands - FlightLog Integration
 */
static USBCommandStatus_t ProcessBuiltinCommand(const char* command, char* response, size_t response_size) {
    if (!command || !response) {
        return USB_CMD_ERROR;
    }

    // Convert to lowercase for comparison
    char cmd_lower[USB_CMD_BUFFER_SIZE];
    strncpy(cmd_lower, command, sizeof(cmd_lower) - 1);
    cmd_lower[sizeof(cmd_lower) - 1] = '\0';
    ConvertToLowercase(cmd_lower);

    // === HELP COMMAND ===
    if (strcmp(cmd_lower, "help") == 0) {
        snprintf(response, response_size,
                "Commands: help, status, stats, live, start, stop, flush, clear, download");
        return USB_CMD_OK;
    }

    // === STATUS COMMAND ===
    if (strcmp(cmd_lower, "status") == 0) {
        FlightLogState_t state = FlightLog_GetState();
        snprintf(response, response_size, "State: %s", FlightLog_GetStateString(state));
        return USB_CMD_OK;
    }

    // === STATS COMMAND ===
    if (strcmp(cmd_lower, "stats") == 0) {
        FlightLogStats_t stats;
        if (!FlightLog_GetStats(&stats)) {
            snprintf(response, response_size, "ERROR: Cannot get stats");
            return USB_CMD_OK;
        }

        extern uint32_t getter_failures;  // Add this

        snprintf(response, response_size,
                "Logged: %lu | Buffer: %lu (%.1f%%) | Flash: %lu | Overruns: %lu | GetterFails: %lu | State: %s",
                stats.total_entries_logged,
                stats.entries_in_buffer,
                stats.buffer_usage_percent,
                stats.entries_in_flash,
                stats.buffer_overruns,
                getter_failures,  // Add this
                FlightLog_GetStateString(FlightLog_GetState()));
        return USB_CMD_OK;
    }

    // === START COMMAND ===
    if (strcmp(cmd_lower, "start") == 0) {
        if (FlightLog_StartRecording()) {
            snprintf(response, response_size, "Recording started (100Hz RAM capture)");
        } else {
            snprintf(response, response_size, "Failed to start (state: %s)",
                    FlightLog_GetStateString(FlightLog_GetState()));
        }
        return USB_CMD_OK;
    }

    // === STOP COMMAND ===
    if (strcmp(cmd_lower, "stop") == 0) {
        if (FlightLog_StopRecording()) {
            FlightLogStats_t stats;
            FlightLog_GetStats(&stats);
            snprintf(response, response_size, "Stopped (%lu entries in RAM, %lu ms)",
                    stats.entries_in_buffer, stats.recording_duration_ms);
        } else {
            snprintf(response, response_size, "Failed to stop");
        }
        return USB_CMD_OK;
    }

    // === FLUSH COMMAND ===
    if (strcmp(cmd_lower, "flush") == 0) {
        FlightLogState_t state = FlightLog_GetState();

        if (state != LOG_STATE_STOPPED) {
            snprintf(response, response_size, "Cannot flush (state: %s)",
                    FlightLog_GetStateString(state));
            return USB_CMD_OK;
        }

        snprintf(response, response_size, "Flushing to flash...");
        USBCommands_SendResponse(response);

        if (FlightLog_FlushToFlash()) {
            FlightLogStats_t stats;
            FlightLog_GetStats(&stats);
            snprintf(response, response_size, "Flush complete (%lu entries, %lu ms)",
                    stats.entries_in_flash, stats.flush_duration_ms);
        } else {
            snprintf(response, response_size, "Flush FAILED");
        }
        return USB_CMD_OK;
    }

    // === CLEAR COMMAND ===
    if (strcmp(cmd_lower, "clear") == 0) {
        if (FlightLog_Clear()) {
            snprintf(response, response_size, "Cleared all data");
        } else {
            snprintf(response, response_size, "Cannot clear (recording or flushing)");
        }
        return USB_CMD_OK;
    }

    // === DOWNLOAD COMMAND ===
    if (strcmp(cmd_lower, "download") == 0) {
        FlightLogState_t state = FlightLog_GetState();

        if (state != LOG_STATE_READY_DOWNLOAD) {
            snprintf(response, response_size, "No data ready (state: %s)",
                    FlightLog_GetStateString(state));
            return USB_CMD_OK;
        }

        if (FlightLog_DownloadViaUSB()) {
            snprintf(response, response_size, "Download started (CSV format)");
        } else {
            snprintf(response, response_size, "Download failed");
        }
        return USB_CMD_OK;
    }

    // === LIVE COMMAND - Real-time TVC telemetry ===
    if (strcmp(cmd_lower, "live") == 0) {
        // Get TVC receiver status
        TVC_RxStats_t tvc_stats;
        TVC_Receiver_GetStats(&tvc_stats);

        // Get last received command
        TVC_CommandPacket_t last_cmd;
        bool has_cmd = TVC_Receiver_GetLastCommand(&last_cmd);

        // Get servo status
        ServoStatus_t servo_status;
        Servo_GetStatus(&servo_status);

        // Convert radians to degrees for display
        float pitch_deg = 0.0f, roll_deg = 0.0f;
        if (has_cmd) {
            pitch_deg = last_cmd.pitch_command_rad * (180.0f / 3.14159f);
            roll_deg = last_cmd.roll_command_rad * (180.0f / 3.14159f);
        }

        float servo_pitch_deg = servo_status.pitch_angle_rad * (180.0f / 3.14159f);
        float servo_roll_deg = servo_status.roll_angle_rad * (180.0f / 3.14159f);

        snprintf(response, response_size,
                "TVC:%s | Cmd P:%.1f R:%.1f deg | Servo P:%d(%+.1f) R:%d(%+.1f)us | Pkts:%lu Err:%lu",
                TVC_Receiver_IsHealthy() ? "OK" : "NO",
                pitch_deg, roll_deg,
                servo_status.pitch_us, servo_pitch_deg,
                servo_status.roll_us, servo_roll_deg,
                tvc_stats.valid_packets,
                tvc_stats.crc_errors);
        return USB_CMD_OK;
    }

    // Command not recognized
    return USB_CMD_INVALID;
}

/**
 * @brief Convert string to lowercase
 */
static void ConvertToLowercase(char* str) {
    if (!str) return;

    for (int i = 0; str[i]; i++) {
        if (str[i] >= 'A' && str[i] <= 'Z') {
            str[i] = str[i] + 32;
        }
    }
}
