/**
  ******************************************************************************
  * @file    servo_control.c
  * @brief   Servo Control Module - Non-blocking implementation
  ******************************************************************************
  */

#include "servo_control.h"
#include "tim.h"
#include "debug_manager.h"
#include <math.h>
#include <string.h>

/* Servo configuration */
#define SERVO_PWM_FREQUENCY_HZ      50
#define SERVO_PWM_PERIOD_US         20000
#define SERVO_CENTER_US             1500
#define SERVO_MIN_US                1000
#define SERVO_MAX_US                2000

/* TVC mechanical limits */
#define TVC_MAX_DEFLECTION_RAD      0.2618f
#define TVC_MAX_DEFLECTION_DEG      15.0f

/* Timer configuration */
#define PITCH_SERVO_TIMER           htim1
#define PITCH_SERVO_CHANNEL         TIM_CHANNEL_3
#define ROLL_SERVO_TIMER            htim3
#define ROLL_SERVO_CHANNEL          TIM_CHANNEL_4

/* Update rates */
#define SERVO_UPDATE_INTERVAL_MS    10     /* 100Hz servo update */
#define SERVO_DEBUG_INTERVAL_MS     1000   /* 1Hz debug output */

/* Smoothing */
#define SERVO_SMOOTHING_RATE        0.2f

/* Module state */
static bool servo_initialized = false;
static bool servo_enabled = false;
static ServoStatus_t servo_status = {0};

/* Smoothing variables */
static float current_pitch_rad = 0.0f;
static float current_roll_rad = 0.0f;
static float target_pitch_rad = 0.0f;
static float target_roll_rad = 0.0f;

/* Timing control */
static uint32_t last_servo_update = 0;
static uint32_t last_debug_output = 0;

/* Private functions */
static uint16_t RadiansToMicroseconds(float angle_rad);
static void UpdateServoPWM(void);
/*static void OutputServoDebug(void);*/

/**
 * @brief Initialize servo control module
 */
bool Servo_Init(void) {
    /* Clear status */
    memset(&servo_status, 0, sizeof(servo_status));
    servo_status.pitch_us = SERVO_CENTER_US;
    servo_status.roll_us = SERVO_CENTER_US;

    /* Initialize timing */
    uint32_t current_time = HAL_GetTick();
    last_servo_update = current_time;
    last_debug_output = current_time;

    /* Start PWM generation */
    if (HAL_TIM_PWM_Start(&PITCH_SERVO_TIMER, PITCH_SERVO_CHANNEL) != HAL_OK) {
        DebugPrint("Servo: Failed to start pitch PWM\r\n");
        return false;
    }

    if (HAL_TIM_PWM_Start(&ROLL_SERVO_TIMER, ROLL_SERVO_CHANNEL) != HAL_OK) {
        DebugPrint("Servo: Failed to start roll PWM\r\n");
        return false;
    }

    /* Center servos */
    __HAL_TIM_SET_COMPARE(&PITCH_SERVO_TIMER, PITCH_SERVO_CHANNEL, SERVO_CENTER_US);
    __HAL_TIM_SET_COMPARE(&ROLL_SERVO_TIMER, ROLL_SERVO_CHANNEL, SERVO_CENTER_US);

    servo_initialized = true;
    servo_enabled = true;
    servo_status.enabled = true;

    DebugPrint("Servo: Initialized (50Hz PWM, centered)\r\n");
    return true;
}

/**
 * @brief Update servo control - non-blocking
 */
void Servo_Update(void) {
    if (!servo_initialized) {
        return;
    }

    uint32_t current_time = HAL_GetTick();

    /* High priority: Servo PWM update at 100Hz */
    if (current_time - last_servo_update >= SERVO_UPDATE_INTERVAL_MS) {
        UpdateServoPWM();
        last_servo_update = current_time;
    }

    /* Low priority: Debug output at 1Hz */
    /*if (current_time - last_debug_output >= SERVO_DEBUG_INTERVAL_MS) {
        OutputServoDebug();
        last_debug_output = current_time;
    }*/
}

/**
 * @brief Set servo position targets
 */
bool Servo_SetBothPositions(float pitch_rad, float roll_rad) {
    if (!servo_initialized || !servo_enabled) {
        return false;
    }

    /* Limit to mechanical range */
    if (pitch_rad > TVC_MAX_DEFLECTION_RAD) pitch_rad = TVC_MAX_DEFLECTION_RAD;
    if (pitch_rad < -TVC_MAX_DEFLECTION_RAD) pitch_rad = -TVC_MAX_DEFLECTION_RAD;
    if (roll_rad > TVC_MAX_DEFLECTION_RAD) roll_rad = TVC_MAX_DEFLECTION_RAD;
    if (roll_rad < -TVC_MAX_DEFLECTION_RAD) roll_rad = -TVC_MAX_DEFLECTION_RAD;

    /* Set targets (actual movement happens in UpdateServoPWM) */
    target_pitch_rad = pitch_rad;
    target_roll_rad = roll_rad;

    servo_status.update_count++;
    return true;
}

/**
 * @brief Update servo PWM with smoothing
 */
static void UpdateServoPWM(void) {
    if (!servo_enabled) {
        return;
    }

    /* Apply smoothing */
    float pitch_error = target_pitch_rad - current_pitch_rad;
    current_pitch_rad += pitch_error * SERVO_SMOOTHING_RATE;

    float roll_error = target_roll_rad - current_roll_rad;
    current_roll_rad += roll_error * SERVO_SMOOTHING_RATE;

    /* Convert to microseconds */
    uint16_t pitch_us = RadiansToMicroseconds(current_pitch_rad);
    uint16_t roll_us = RadiansToMicroseconds(current_roll_rad);

    /* Update PWM outputs */
    __HAL_TIM_SET_COMPARE(&PITCH_SERVO_TIMER, PITCH_SERVO_CHANNEL, pitch_us);
    __HAL_TIM_SET_COMPARE(&ROLL_SERVO_TIMER, ROLL_SERVO_CHANNEL, roll_us);

    /* Update status */
    servo_status.pitch_us = pitch_us;
    servo_status.roll_us = roll_us;
    servo_status.pitch_angle_rad = current_pitch_rad;
    servo_status.roll_angle_rad = current_roll_rad;
    servo_status.last_update_ms = HAL_GetTick();
}

/**
 * @brief Output servo debug information
 */
/*static void OutputServoDebug(void) {
    int pitch_deg = (int)(current_pitch_rad * 180.0f / M_PI);
    int roll_deg = (int)(current_roll_rad * 180.0f / M_PI);

    DebugPrint("Servo: P=%d° (%dus), R=%d° (%dus), Updates=%lu\r\n",
        pitch_deg, servo_status.pitch_us,
        roll_deg, servo_status.roll_us,
        servo_status.update_count);
}*/

/**
 * @brief Convert radians to servo microseconds
 */
static uint16_t RadiansToMicroseconds(float angle_rad) {
    float normalized = angle_rad / TVC_MAX_DEFLECTION_RAD;
    int16_t offset = (int16_t)(normalized * 500.0f);
    uint16_t pulse_us = SERVO_CENTER_US + offset;

    if (pulse_us < SERVO_MIN_US) pulse_us = SERVO_MIN_US;
    if (pulse_us > SERVO_MAX_US) pulse_us = SERVO_MAX_US;

    return pulse_us;
}

/**
 * @brief Emergency center all servos
 */
void Servo_Emergency_Center(void) {
    if (!servo_initialized) return;

    /* Force immediate center */
    __HAL_TIM_SET_COMPARE(&PITCH_SERVO_TIMER, PITCH_SERVO_CHANNEL, SERVO_CENTER_US);
    __HAL_TIM_SET_COMPARE(&ROLL_SERVO_TIMER, ROLL_SERVO_CHANNEL, SERVO_CENTER_US);

    /* Reset all positions */
    current_pitch_rad = 0.0f;
    current_roll_rad = 0.0f;
    target_pitch_rad = 0.0f;
    target_roll_rad = 0.0f;
    servo_status.pitch_us = SERVO_CENTER_US;
    servo_status.roll_us = SERVO_CENTER_US;
    servo_status.pitch_angle_rad = 0.0f;
    servo_status.roll_angle_rad = 0.0f;

    servo_enabled = false;
    servo_status.enabled = false;

    DebugPrint("Servo: EMERGENCY CENTER\r\n");
}

/**
 * @brief Get servo status
 */
bool Servo_GetStatus(ServoStatus_t *status) {
    if (!servo_initialized || !status) return false;
    *status = servo_status;
    return true;
}

/**
 * @brief Enable/disable servo control
 */
void Servo_Enable(bool enable) {
    servo_enabled = enable;
    servo_status.enabled = enable;

    if (!enable) {
        target_pitch_rad = 0.0f;
        target_roll_rad = 0.0f;
        DebugPrint("Servo: Disabled\r\n");
    } else {
        DebugPrint("Servo: Enabled\r\n");
    }
}

/**
 * @brief Set single servo position
 */
bool Servo_SetPosition(ServoChannel_t channel, float angle_rad) {
    if (channel == SERVO_PITCH) {
        return Servo_SetBothPositions(angle_rad, target_roll_rad);
    } else if (channel == SERVO_ROLL) {
        return Servo_SetBothPositions(target_pitch_rad, angle_rad);
    }
    return false;
}
