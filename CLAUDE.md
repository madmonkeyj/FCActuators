# CLAUDE.md - FCActuators Project Guide

## Project Overview

**FCActuators** is embedded firmware for an STM32G4xx microcontroller implementing a **TVC (Thrust Vector Control) Receiver and Servo Actuator system**. It receives flight control commands via UART, actuates servos for thrust vectoring, and provides high-speed flight data logging with USB debugging capabilities.

**Target Hardware:** STM32G4xx (ARM Cortex-M4, 170MHz boost mode)

**Key Features:**
- Non-blocking cooperative multitasking architecture
- Real-time servo control (100Hz update rate)
- Binary protocol command reception via UART
- High-speed flight data logging to QSPI flash
- USB CDC debug interface with command processing

---

## Repository Structure

```
FCActuators/
├── Inc/                    # Header files
│   ├── main.h              # Main entry definitions
│   ├── tvc_receiver.h      # TVC command packet reception
│   ├── servo_control.h     # Servo PWM control
│   ├── flight_data_logger.h # High-speed data logging
│   ├── usb_commands.h      # USB CDC command interface
│   ├── debug_manager.h     # Non-blocking debug output
│   ├── led_status.h        # LED status indicators
│   ├── quadspi.h           # QSPI flash driver
│   ├── stm32g4xx_hal_conf.h # HAL configuration
│   └── [peripheral headers] # ADC, I2C, UART, Timer, GPIO, DMA, etc.
│
├── Src/                    # Implementation files
│   ├── main.c              # Application entry & main loop
│   ├── tvc_receiver.c      # UART packet reception
│   ├── servo_control.c     # Servo actuation
│   ├── flight_data_logger.c # Data logging
│   ├── usb_commands.c      # USB commands
│   ├── debug_manager.c     # Debug output
│   ├── led_status.c        # LED status indicators
│   ├── quadspi.c           # Flash driver
│   └── [peripheral drivers] # HAL peripheral implementations
│
└── CLAUDE.md               # This file
```

---

## Architecture

### Non-Blocking Cooperative Multitasking

The firmware uses a cooperative main loop where each module manages its own timing:

```c
int main(void) {
    // Hardware and module initialization
    HAL_Init();
    SystemClock_Config();
    // ... peripheral init ...

    DebugManager_Init();
    TVC_Receiver_Init();
    Servo_Init();
    FlightLog_Init(NULL);
    USBCommands_Init();
    LEDStatus_Init();

    while (1) {
        TVC_Receiver_Update();   // High priority: UART processing
        Servo_Update();          // Medium priority: Servo control
        FlightLog_Update();      // Flight data logging
        USBCommands_Update();    // USB command processing
        LEDStatus_Update();      // LED status indicators
        DebugManager_Update();   // Low priority: Debug output
    }
}
```

### Module Pattern

Each module follows a consistent pattern:

```c
// Header file (Inc/module_name.h)
bool ModuleName_Init(void);           // Initialize module
void ModuleName_Update(void);         // Call from main loop (non-blocking)
bool ModuleName_GetStatus(...);       // Query current state
// Additional module-specific functions

// Implementation (Src/module_name.c)
static bool module_initialized = false;
static uint32_t last_update_time = 0;

bool ModuleName_Init(void) {
    // Initialize resources
    module_initialized = true;
    return true;
}

void ModuleName_Update(void) {
    if (!module_initialized) return;

    uint32_t current_time = HAL_GetTick();
    if (current_time - last_update_time >= UPDATE_INTERVAL_MS) {
        // Do work
        last_update_time = current_time;
    }
}
```

---

## Core Modules

### TVC Receiver (`tvc_receiver.h/c`)
- **Purpose:** Non-blocking UART packet reception
- **Protocol:** Binary packets with sync bytes (0xA5, 0x5A), CRC16 checksum
- **Update Rate:** 100Hz processing, 10Hz stats
- **Key Types:**
  - `TVC_CommandPacket_t` - Command packet structure (packed)
  - `TVC_RxStats_t` - Reception statistics
  - `TVC_RxState_t` - State machine states

### Servo Control (`servo_control.h/c`)
- **Purpose:** PWM servo actuation for pitch/roll
- **Hardware:** TIM1 CH3 (pitch), TIM3 CH4 (roll)
- **PWM:** 50Hz, 1000-2000us pulse width
- **Limits:** ±15° (0.2618 rad) deflection
- **Features:** Smoothing (0.2 rate), emergency center

### Flight Data Logger (`flight_data_logger.h/c`)
- **Purpose:** High-speed non-blocking data logging
- **Strategy:** RAM buffer (32KB) → QSPI flash (1MB)
- **Entry Rate:** 100Hz (22 bytes/entry packed)
- **States:** Idle → Recording → Stopped → Flushing → Ready for Download

### Debug Manager (`debug_manager.h/c`)
- **Purpose:** Non-blocking debug output via USB CDC
- **Queue:** 4KB circular buffer
- **API:** `DebugPrint(format, ...)` - printf-style

### USB Commands (`usb_commands.h/c`)
- **Commands:** start, stop, status, help, flush, download
- **Extension:** `USBCommands_RegisterCallback()` for custom commands

### LED Status (`led_status.h/c`)
- **Purpose:** Visual status indication without USB connection
- **LED1 (PC12):** Heartbeat - toggles at 1Hz when system running
- **LED2 (PD2):** TVC Link - on when receiving commands, off on timeout
- **LED3 (PB3):** Recording - on when flight data recording active

---

## Code Conventions

### Naming

| Element | Convention | Example |
|---------|------------|---------|
| Public functions | `ModuleName_FunctionName` | `TVC_Receiver_Init()` |
| Static functions | `lowercase_underscore` | `static void update_servo_pwm()` |
| Macros/defines | `UPPERCASE_UNDERSCORE` | `SERVO_CENTER_US` |
| Type definitions | `CamelCase_t` suffix | `TVC_CommandPacket_t` |
| Enum members | `UPPERCASE` | `RX_STATE_WAIT_SYNC1` |
| Static variables | Module-scoped, descriptive | `static bool servo_initialized` |

### Header File Structure

```c
/**
  * @file    module_name.h
  * @brief   Module description
  */

#ifndef MODULE_NAME_H
#define MODULE_NAME_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* Type definitions */
typedef struct {
    // fields
} __attribute__((packed)) ModuleData_t;

/* Constants */
#define MODULE_CONSTANT     0x1234

/* Public function prototypes */
bool Module_Init(void);
void Module_Update(void);

#endif /* MODULE_NAME_H */
```

### Documentation Style

```c
/**
 * @brief  Function purpose description
 * @param  parameter: Parameter description
 * @return Return value description
 * @note   Important timing/blocking notes
 */
```

### USER CODE Markers

The codebase uses STM32CubeMX-style markers. Place custom code within these blocks:

```c
/* USER CODE BEGIN Includes */
#include "custom_module.h"
/* USER CODE END Includes */
```

---

## Hardware Configuration

| Peripheral | Usage | Configuration |
|------------|-------|---------------|
| USART3 | TVC command reception | 115200 baud |
| USB CDC | Debug/commands | Virtual COM port |
| TIM1 CH3 | Pitch servo PWM | 50Hz |
| TIM3 CH4 | Roll servo PWM | 50Hz |
| QUADSPI | Flash storage | 4MB Winbond W25Q32 |
| LED1 (PC12) | Heartbeat indicator | 1Hz toggle |
| LED2 (PD2) | TVC link status | On when connected |
| LED3 (PB3) | Recording status | On when recording |
| SysTick | Timing | 1kHz (1ms resolution) |
| Core Clock | System | 170MHz (boost mode) |

---

## Key Protocols

### TVC Command Packet (22 bytes, packed)

```c
typedef struct {
    uint16_t magic;              // 0xA5C3
    uint16_t sequence_number;
    float pitch_command_rad;     // Pitch in radians
    float roll_command_rad;      // Roll in radians
    float command_magnitude;
    uint8_t control_mode;        // 0=Disabled, 1=Attitude, 2=Safe, 3=Test
    uint8_t fault_flags;         // Bitfield
    uint16_t checksum;           // CRC16
    uint32_t timestamp_ms;
} __attribute__((packed)) TVC_CommandPacket_t;
```

### Control Modes
- `TVC_MODE_DISABLED (0)` - Servos centered
- `TVC_MODE_ATTITUDE_HOLD (1)` - Active control
- `TVC_MODE_SAFE (2)` - Safety mode
- `TVC_MODE_TEST (3)` - Test mode

### Fault Flags (bitfield)
- `0x01` - Sensor timeout
- `0x02` - Invalid sensor data
- `0x04` - Computation overrun
- `0x08` - Large error
- `0x10` - Rate limited
- `0x20` - Quaternion error
- `0x40` - Communication fault
- `0x80` - Emergency

---

## Development Guidelines

### Adding a New Module

1. **Create header file** `Inc/new_module.h`:
   ```c
   #ifndef NEW_MODULE_H
   #define NEW_MODULE_H

   #include "main.h"
   #include <stdbool.h>

   bool NewModule_Init(void);
   void NewModule_Update(void);

   #endif
   ```

2. **Create implementation** `Src/new_module.c`:
   ```c
   #include "new_module.h"
   #include "debug_manager.h"

   #define UPDATE_INTERVAL_MS 100

   static bool initialized = false;
   static uint32_t last_update = 0;

   bool NewModule_Init(void) {
       last_update = HAL_GetTick();
       initialized = true;
       DebugPrint("NewModule: Initialized\r\n");
       return true;
   }

   void NewModule_Update(void) {
       if (!initialized) return;

       uint32_t now = HAL_GetTick();
       if (now - last_update >= UPDATE_INTERVAL_MS) {
           // Do work
           last_update = now;
       }
   }
   ```

3. **Integrate in main.c**:
   ```c
   #include "new_module.h"

   // In main() initialization
   if (!NewModule_Init()) {
       DebugPrint("NewModule init FAILED\r\n");
   }

   // In main loop
   NewModule_Update();
   ```

### Timing Best Practices

- Use `HAL_GetTick()` for timing (1ms resolution)
- Never use blocking delays in update functions
- Keep update cycles short to maintain responsiveness
- Use interval-based timing pattern:
  ```c
  if (current_time - last_update >= INTERVAL_MS) {
      // Work
      last_update = current_time;
  }
  ```

### Error Handling

- Return `bool` from init functions
- Use `Error_Handler()` only for unrecoverable failures
- Use `DebugPrint()` for warnings and status
- Modules should fail gracefully and independently

---

## Build System

This project is designed for **STM32CubeIDE** or compatible ARM toolchains:

- **Compiler:** ARM GCC (arm-none-eabi-gcc)
- **HAL Library:** STM32G4xx HAL
- **No Makefile/CMake:** Project uses IDE-managed build

To build:
1. Import project into STM32CubeIDE
2. Build configuration: Debug or Release
3. Flash via ST-Link or DFU

---

## USB Commands Reference

| Command | Description |
|---------|-------------|
| `help` | Show available commands |
| `status` | Show flight logger state |
| `stats` | Show detailed logging statistics |
| `live` | Real-time TVC telemetry (attitude + servo positions) |
| `start` | Begin flight data recording |
| `stop` | Stop recording |
| `flush` | Flush RAM buffer to flash |
| `clear` | Clear all logged data |
| `download` | Download logs as CSV |

### Live Telemetry Output Format
```
TVC:OK | Cmd P:5.2 R:-3.1 deg | Servo P:1526(+5.2) R:1469(-3.1)us | Pkts:1234 Err:0
```
- **TVC**: Connection status (OK/NO)
- **Cmd P/R**: Commanded pitch/roll angles in degrees
- **Servo P/R**: Pulse width in microseconds (angle in degrees)
- **Pkts**: Valid packets received
- **Err**: CRC errors

---

## Important Constants

```c
// Servo limits
#define SERVO_CENTER_US          1500    // Center position
#define SERVO_MIN_US             1000    // Min pulse width
#define SERVO_MAX_US             2000    // Max pulse width
#define TVC_MAX_DEFLECTION_RAD   0.2618f // ±15 degrees

// Update rates
#define SERVO_UPDATE_INTERVAL_MS 10      // 100Hz
#define TVC_UPDATE_INTERVAL_MS   10      // 100Hz

// Buffers
#define TVC_RX_BUFFER_SIZE       64
#define DEBUG_QUEUE_SIZE         4096
#define FLIGHT_LOG_BUFFER_SIZE   32768   // 32KB RAM buffer

// Flash
#define QSPI_FLASH_SIZE          0x400000 // 4MB
#define QSPI_SECTOR_SIZE         4096     // 4KB
```

---

## Debugging Tips

1. **Use DebugPrint()** for runtime output (non-blocking)
2. **Check stats:** `TVC_Receiver_GetStats()`, `Servo_GetStatus()`
3. **USB commands:** Connect via serial terminal at enumerated COM port
4. **Module health:** Each module provides health check functions

---

## Ground Testing

### Testing TVC + Mahony Filter Integration

1. **Hardware Setup:**
   - Mount sender MCU on tiltable platform or gimbal
   - Connect sender UART TX → receiver USART3 RX
   - Connect USB to receiver for monitoring
   - Power both boards

2. **Verify Communication:**
   - Open serial terminal (115200 baud) to receiver USB
   - Type `live` to see real-time telemetry
   - Check TVC status shows "OK"
   - Verify packet count incrementing, errors near zero

3. **Test Servo Response:**
   - Tilt sender board forward → pitch servo should deflect
   - Tilt sender board sideways → roll servo should deflect
   - Return to level → servos return to center (1500µs)
   - Watch `live` output to verify angles match

4. **Verify Correctness:**
   - Pitch forward should increase pitch angle (positive)
   - Roll right should increase roll angle (positive)
   - Deflection should be proportional to tilt
   - Maximum deflection ±15° at ±15° tilt

5. **Check for Issues:**
   - Jittery servos → check Mahony filter tuning
   - Wrong direction → check axis mapping on sender
   - No response → verify UART connection and baud rate
   - CRC errors → check wiring, reduce baud rate

---

## Safety Considerations

- **Emergency center:** `Servo_Emergency_Center()` immediately centers servos
- **Fault flags:** Monitor for sensor timeouts and communication faults
- **Mode checking:** Always verify control mode before actuation
- **CRC validation:** All packets validated before processing

---

## File Quick Reference

| File | Purpose |
|------|---------|
| `main.c` | Entry point, main loop |
| `tvc_receiver.c` | UART packet reception |
| `servo_control.c` | PWM servo control |
| `flight_data_logger.c` | Data logging to flash |
| `usb_commands.c` | USB command interface |
| `debug_manager.c` | Debug output queue |
| `led_status.c` | LED status indicators |
| `quadspi.c` | QSPI flash driver |
