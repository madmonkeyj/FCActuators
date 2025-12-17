/**
  ******************************************************************************
  * @file    tvc_receiver.c
  * @brief   TVC Packet Receiver Module - Non-blocking implementation
  ******************************************************************************
  */

#include "tvc_receiver.h"
#include "usart.h"
#include "debug_manager.h"
#include "servo_control.h"
#include <string.h>
#include <math.h>

/* CRC16 Polynomial */
#define CRC16_POLYNOMIAL 0x1021

/* Timing intervals */
#define TVC_STATS_UPDATE_INTERVAL_MS    100   /* 10Hz stats update */
#define TVC_DEBUG_OUTPUT_INTERVAL_MS    500   /* 2Hz debug output */
#define TVC_HEALTH_CHECK_INTERVAL_MS    1000  /* 1Hz health check */

/* Processing limits */
#define MAX_BYTES_PER_UPDATE            100   /* Prevent CPU hogging */

/* Module state */
static bool receiver_initialized = false;
static TVC_RxState_t rx_state = RX_STATE_WAIT_SYNC1;
static uint8_t rx_packet_type = 0;
static uint8_t rx_packet_length = 0;
static uint8_t rx_packet_buffer[TVC_RX_BUFFER_SIZE];
static uint8_t rx_packet_index = 0;

/* Timing control */
static uint32_t last_stats_update = 0;
static uint32_t last_debug_output = 0;
static uint32_t last_health_check = 0;

/* Statistics */
static TVC_RxStats_t rx_stats = {0};

/* Last valid packet */
static TVC_CommandPacket_t last_valid_packet = {0};
static bool last_packet_valid = false;

/* Private function prototypes */
static void ProcessUARTBytes(void);
static void TVC_ProcessReceivedByte(uint8_t byte);
static void TVC_HandleTVCPacket(const uint8_t* data, uint8_t length);
static uint8_t TVC_CalculateXORChecksum(const uint8_t* data, uint16_t length);
static uint16_t TVC_CalculateCRC16(const uint8_t *data, size_t length);
static bool TVC_ValidatePacket(const TVC_CommandPacket_t *packet);
static void UpdateReceiverStats(void);
/*static void OutputDebugInfo(void);*/
static void CheckReceiverHealth(void);

/**
 * @brief Initialize TVC receiver module
 */
bool TVC_Receiver_Init(void) {
    /* Reset state */
    rx_state = RX_STATE_WAIT_SYNC1;
    rx_packet_index = 0;
    receiver_initialized = false;

    /* Clear statistics */
    memset(&rx_stats, 0, sizeof(rx_stats));
    rx_stats.last_rx_time_ms = HAL_GetTick();

    /* Clear buffers */
    memset(rx_packet_buffer, 0, sizeof(rx_packet_buffer));
    memset(&last_valid_packet, 0, sizeof(last_valid_packet));
    last_packet_valid = false;

    /* Initialize timing */
    uint32_t current_time = HAL_GetTick();
    last_stats_update = current_time;
    last_debug_output = current_time;
    last_health_check = current_time;

    receiver_initialized = true;

    DebugPrint("TVC Receiver: Initialized (USART3, 115200 baud)\r\n");
    return true;
}

/**
 * @brief Update TVC receiver - non-blocking main update
 */
void TVC_Receiver_Update(void) {
    if (!receiver_initialized) {
        return;
    }

    uint32_t current_time = HAL_GetTick();

    /* High priority: Process UART bytes every iteration */
    ProcessUARTBytes();

    /* Medium priority: Update statistics at 10Hz */
    if (current_time - last_stats_update >= TVC_STATS_UPDATE_INTERVAL_MS) {
        UpdateReceiverStats();
        last_stats_update = current_time;
    }

    /* Low priority: Debug output at 2Hz */
   /*if (current_time - last_debug_output >= TVC_DEBUG_OUTPUT_INTERVAL_MS) {
       OutputDebugInfo();
        last_debug_output = current_time;
    }*/

    /* Low priority: Health check at 1Hz */
    if (current_time - last_health_check >= TVC_HEALTH_CHECK_INTERVAL_MS) {
        CheckReceiverHealth();
        last_health_check = current_time;
    }
}

/**
 * @brief Process available UART bytes without blocking
 */
static void ProcessUARTBytes(void) {
    uint32_t bytes_this_update = 0;

    /* Clear any UART errors first */
    if (huart3.Instance->ISR & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_PE)) {
        if (huart3.Instance->ISR & USART_ISR_ORE) {
            rx_stats.uart_overruns++;
        }
        huart3.Instance->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_PECF;
    }

    /* Process available bytes with limit */
    while ((huart3.Instance->ISR & USART_ISR_RXNE) &&
           (bytes_this_update < MAX_BYTES_PER_UPDATE)) {
        uint8_t byte = (uint8_t)(huart3.Instance->RDR & 0xFF);
        TVC_ProcessReceivedByte(byte);
        bytes_this_update++;
        rx_stats.bytes_processed++;
    }
}

/**
 * @brief Process single received byte using state machine
 */
static void TVC_ProcessReceivedByte(uint8_t byte) {
    switch (rx_state) {
        case RX_STATE_WAIT_SYNC1:
            if (byte == TVC_SYNC_BYTE1) {
                rx_state = RX_STATE_WAIT_SYNC2;
            }
            break;

        case RX_STATE_WAIT_SYNC2:
            if (byte == TVC_SYNC_BYTE2) {
                rx_state = RX_STATE_WAIT_TYPE;
            } else {
                rx_state = RX_STATE_WAIT_SYNC1;
            }
            break;

        case RX_STATE_WAIT_TYPE:
            rx_packet_type = byte;
            rx_state = RX_STATE_WAIT_LENGTH;
            break;

        case RX_STATE_WAIT_LENGTH:
            rx_packet_length = byte;
            if (rx_packet_length > 0 && rx_packet_length <= TVC_RX_BUFFER_SIZE) {
                rx_packet_index = 0;
                rx_state = RX_STATE_RECEIVE_DATA;
            } else {
                rx_stats.protocol_errors++;
                rx_state = RX_STATE_WAIT_SYNC1;
            }
            break;

        case RX_STATE_RECEIVE_DATA:
            rx_packet_buffer[rx_packet_index++] = byte;
            if (rx_packet_index >= rx_packet_length) {
                rx_state = RX_STATE_WAIT_CHECKSUM;
            }
            break;

        case RX_STATE_WAIT_CHECKSUM:
            {
                uint8_t temp_buffer[TVC_RX_BUFFER_SIZE + 4];
                temp_buffer[0] = TVC_SYNC_BYTE1;
                temp_buffer[1] = TVC_SYNC_BYTE2;
                temp_buffer[2] = rx_packet_type;
                temp_buffer[3] = rx_packet_length;
                memcpy(&temp_buffer[4], rx_packet_buffer, rx_packet_length);

                uint8_t calculated_checksum = TVC_CalculateXORChecksum(temp_buffer, 4 + rx_packet_length);

                if (calculated_checksum == byte) {
                    rx_stats.packets_received++;
                    rx_stats.last_rx_time_ms = HAL_GetTick();

                    if (rx_packet_type == TVC_MSG_TYPE_TVC) {
                        TVC_HandleTVCPacket(rx_packet_buffer, rx_packet_length);
                    }
                } else {
                    rx_stats.checksum_errors++;
                }
            }
            rx_state = RX_STATE_WAIT_SYNC1;
            rx_packet_index = 0;
            break;
    }
}

/**
 * @brief Handle received TVC packet
 */
static void TVC_HandleTVCPacket(const uint8_t* data, uint8_t length) {
    if (length != sizeof(TVC_CommandPacket_t)) {
        rx_stats.protocol_errors++;
        return;
    }

    TVC_CommandPacket_t packet;
    memcpy(&packet, data, sizeof(packet));

    if (TVC_ValidatePacket(&packet)) {
        rx_stats.packets_valid++;

        /* Track sequence */
        if (rx_stats.packets_valid > 1) {
            uint16_t expected = (rx_stats.last_sequence + 1) % 65536;
            if (packet.sequence_number != expected) {
                uint16_t missed = (packet.sequence_number > expected) ?
                    (packet.sequence_number - expected) :
                    (65536 - expected + packet.sequence_number);
                rx_stats.missing_packets += missed;
            }
        }
        rx_stats.last_sequence = packet.sequence_number;

        /* Store last valid packet */
        last_valid_packet = packet;
        last_packet_valid = true;

        /* Apply servo commands */
        if (packet.control_mode == TVC_MODE_ATTITUDE_HOLD ||
            packet.control_mode == TVC_MODE_TEST) {
            Servo_SetBothPositions(packet.pitch_command_rad, packet.roll_command_rad);
        } else {
            Servo_SetBothPositions(0.0f, 0.0f);
        }

        /* Handle emergency */
        if (packet.fault_flags & TVC_FAULT_EMERGENCY) {
            Servo_Emergency_Center();
        }
    }
}

/**
 * @brief Update receiver statistics
 */
static void UpdateReceiverStats(void) {
    /* Calculate data rate, error rate, etc. */
    /* This runs at 10Hz */
}

/**
 * @brief Output debug information
 */
/*static void OutputDebugInfo(void) {
    /* Only output if we have valid data
    if (last_packet_valid) {
        DebugPrint("TVC: Seq=%u, P=%.3f, R=%.3f, Mode=%s\r\n",
            last_valid_packet.sequence_number,
            last_valid_packet.pitch_command_rad,
            last_valid_packet.roll_command_rad,
            TVC_Receiver_GetModeString(last_valid_packet.control_mode));
    }
}*/

/**
 * @brief Check receiver health
 */
static void CheckReceiverHealth(void) {
    uint32_t current_time = HAL_GetTick();
    uint32_t time_since_last_rx = current_time - rx_stats.last_rx_time_ms;

    if (time_since_last_rx > 2000) {
        /* No data for 2 seconds */
        static bool timeout_reported = false;
        if (!timeout_reported) {
            DebugPrint("TVC: WARNING - No data received for %lu ms\r\n", time_since_last_rx);
            timeout_reported = true;
        }
    }
}

/**
 * @brief Calculate XOR checksum
 */
static uint8_t TVC_CalculateXORChecksum(const uint8_t* data, uint16_t length) {
    uint8_t checksum = 0;
    for (uint16_t i = 0; i < length; i++) {
        checksum ^= data[i];
    }
    return checksum;
}

/**
 * @brief Calculate CRC16 checksum
 */
static uint16_t TVC_CalculateCRC16(const uint8_t *data, size_t length) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < length; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int j = 0; j < 8; j++) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ CRC16_POLYNOMIAL;
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

/**
 * @brief Validate TVC packet CRC
 */
static bool TVC_ValidatePacket(const TVC_CommandPacket_t *packet) {
    if (!packet || packet->magic != TVC_COMMAND_MAGIC) {
        return false;
    }

    uint8_t temp_buffer[22];
    memcpy(temp_buffer, packet, 18);
    memcpy(temp_buffer + 18, &packet->timestamp_ms, 4);

    uint16_t calculated_crc = TVC_CalculateCRC16(temp_buffer, 22);
    return (calculated_crc == packet->checksum);
}

/* Public interface functions */

bool TVC_Receiver_GetStats(TVC_RxStats_t *stats) {
    if (!receiver_initialized || !stats) {
        return false;
    }
    *stats = rx_stats;
    return true;
}

void TVC_Receiver_ResetStats(void) {
    if (!receiver_initialized) return;

    memset(&rx_stats, 0, sizeof(rx_stats));
    rx_stats.last_rx_time_ms = HAL_GetTick();
}

bool TVC_Receiver_IsHealthy(void) {
    if (!receiver_initialized) return false;

    uint32_t time_since_rx = HAL_GetTick() - rx_stats.last_rx_time_ms;
    return (time_since_rx < 2000);
}

bool TVC_Receiver_GetLastPacket(TVC_CommandPacket_t *packet) {
    if (!last_packet_valid || !packet) return false;
    *packet = last_valid_packet;
    return true;
}

const char* TVC_Receiver_GetModeString(uint8_t mode) {
    switch (mode) {
        case TVC_MODE_DISABLED:      return "DISABLED";
        case TVC_MODE_ATTITUDE_HOLD: return "ATT_HOLD";
        case TVC_MODE_SAFE:          return "SAFE";
        case TVC_MODE_TEST:          return "TEST";
        default:                     return "UNKNOWN";
    }
}

const char* TVC_Receiver_GetFaultString(uint8_t fault_flags) {
    if (fault_flags == TVC_FAULT_NONE) return "NONE";
    if (fault_flags & TVC_FAULT_EMERGENCY) return "EMERGENCY";
    if (fault_flags & TVC_FAULT_SENSOR_TIMEOUT) return "SENSOR_TMO";
    return "FAULT";
}
