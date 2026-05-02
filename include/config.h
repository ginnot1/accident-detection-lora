// config.h
// Central configuration. Change hardware here, not scattered through code.
// In production firmware this would be split into hardware_config.h
// and app_config.h — kept together here for clarity.

#pragma once
#include <Arduino.h>

// --- Pin assignments ---
#define PIN_SDA             21
#define PIN_SCL             22
#define PIN_GPS_RX          16      // ESP32 RX2 ← NEO-6M TX
#define PIN_GPS_TX          17      // ESP32 TX2 → NEO-6M RX
#define PIN_LORA_RX         18      // ESP32 RX1 ← RYLR998 TX
#define PIN_LORA_TX         19      // ESP32 TX1 → RYLR998 RX
#define PIN_BUTTON          4       // Active LOW with INPUT_PULLUP
#define PIN_LED             2       // Onboard LED, active HIGH

// --- Serial baud rates ---
#define BAUD_GPS            9600
#define BAUD_LORA           115200
#define BAUD_MONITOR        115200

// --- IMU / accident detection ---
#define IMU_SAMPLE_RATE_HZ  100
#define IMU_ADDR            0x68    // MPU6050 I2C address (AD0 low)
#define ACCEL_RANGE         0       // 0=±2g, 1=±4g, 2=±8g, 3=±16g
#define ACCEL_LSB_PER_G     16384.0f // LSB/g at ±2g range
#define CRASH_THRESHOLD_G   2.5f    // Resultant accel above this = crash
#define CRASH_DURATION_MS   50      // Must exceed threshold for this long
#define COOLDOWN_MS         30000   // Lockout after trigger (30 seconds)

// --- GPS ---
#define GPS_VALID_TIMEOUT_MS  5000  // How long to wait for valid GPS fix
#define GPS_STALE_THRESHOLD_MS 10000 // Consider GPS stale after this

// --- LoRa (RYLR998 AT commands) ---
#define LORA_NETWORK_ID     18      // Must match receiver gateway
#define LORA_ADDRESS        100     // This node's address
#define LORA_GATEWAY_ADDR   1       // Address of the receiving gateway
#define LORA_BAND           915000000  // 915 MHz (North America)
#define LORA_SF             9       // Spreading factor 7-12 (higher = longer range, slower)
#define LORA_POWER          22      // Tx power dBm (max for RYLR998)

// --- Node identity ---
#define NODE_ID             "node01"

// --- FreeRTOS stack sizes (words, not bytes) ---
#define STACK_IMU           2048
#define STACK_GPS           3072    // TinyGPS++ needs more stack
#define STACK_BUTTON        1024
#define STACK_ALERT         2048
#define STACK_LORA          2048

// --- Queue depths ---
#define QUEUE_ACCIDENT_DEPTH  4
#define QUEUE_EVENT_DEPTH     8
#define QUEUE_LORA_DEPTH      8