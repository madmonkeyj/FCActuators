/**
  ******************************************************************************
  * @file    servo_control.h
  * @brief   Servo Control Module for TVC Actuator MCU
  ******************************************************************************
  */

#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* Servo channels */
typedef enum {
    SERVO_PITCH = 0,
    SERVO_ROLL = 1
} ServoChannel_t;

/* Servo status */
typedef struct {
    uint16_t pitch_us;
    uint16_t roll_us;
    float pitch_angle_rad;
    float roll_angle_rad;
    bool enabled;
    uint32_t update_count;
    uint32_t last_update_ms;
} ServoStatus_t;

/* Public functions */
bool Servo_Init(void);
bool Servo_SetPosition(ServoChannel_t channel, float angle_rad);
bool Servo_SetBothPositions(float pitch_rad, float roll_rad);
void Servo_Emergency_Center(void);
bool Servo_GetStatus(ServoStatus_t *status);
void Servo_Enable(bool enable);
void Servo_Update(void);

#endif /* SERVO_CONTROL_H */
