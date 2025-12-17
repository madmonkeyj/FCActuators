/**
  ******************************************************************************
  * @file    tvc_receiver.h
  * @brief   TVC Packet Receiver Module Header - Non-blocking version
  ******************************************************************************
  */

#ifndef TVC_RECEIVER_H
#define TVC_RECEIVER_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* TVC Command Packet Structure (matches sender) */
typedef struct {
    uint16_t magic;
    uint16_t sequence_number;
    float pitch_command_rad;
    float roll_command_rad;
    float command_magnitude;
    uint8_t control_mode;
    uint8_t fault_flags;
    uint16_t checksum;
    uint32_t timestamp_ms;
} __attribute__((packed)) TVC_CommandPacket_t;

/* Protocol Constants */
#define TVC_SYNC_BYTE1          0xA5
#define TVC_SYNC_BYTE2          0x5A
#define TVC_MSG_TYPE_TVC        0x01
#define TVC_COMMAND_MAGIC       0xA5C3
#define TVC_RX_BUFFER_SIZE      64

/* Control Mode Definitions */
#define TVC_MODE_DISABLED       0
#define TVC_MODE_ATTITUDE_HOLD  1
#define TVC_MODE_SAFE           2
#define TVC_MODE_TEST           3

/* Fault Flag Definitions */
#define TVC_FAULT_NONE              0x00
#define TVC_FAULT_SENSOR_TIMEOUT    0x01
#define TVC_FAULT_SENSOR_INVALID    0x02
#define TVC_FAULT_COMPUTATION_OVERRUN 0x04
#define TVC_FAULT_LARGE_ERROR       0x08
#define TVC_FAULT_RATE_LIMIT        0x10
#define TVC_FAULT_QUATERNION_ERROR  0x20
#define TVC_FAULT_COMMUNICATION     0x40
#define TVC_FAULT_EMERGENCY         0x80

/* Reception Statistics */
typedef struct {
    uint32_t packets_received;
    uint32_t packets_valid;
    uint32_t protocol_errors;
    uint32_t checksum_errors;
    uint32_t uart_overruns;
    uint32_t bytes_processed;
    uint32_t last_rx_time_ms;
    uint16_t last_sequence;
    uint16_t missing_packets;
} TVC_RxStats_t;

/* Reception State */
typedef enum {
    RX_STATE_WAIT_SYNC1 = 0,
    RX_STATE_WAIT_SYNC2,
    RX_STATE_WAIT_TYPE,
    RX_STATE_WAIT_LENGTH,
    RX_STATE_RECEIVE_DATA,
    RX_STATE_WAIT_CHECKSUM
} TVC_RxState_t;

/* Public Function Prototypes */
bool TVC_Receiver_Init(void);
void TVC_Receiver_Update(void);
bool TVC_Receiver_GetStats(TVC_RxStats_t *stats);
void TVC_Receiver_ResetStats(void);
bool TVC_Receiver_IsHealthy(void);
bool TVC_Receiver_GetLastPacket(TVC_CommandPacket_t *packet);

/* Utility Functions */
const char* TVC_Receiver_GetModeString(uint8_t mode);
const char* TVC_Receiver_GetFaultString(uint8_t fault_flags);

#endif /* TVC_RECEIVER_H */
