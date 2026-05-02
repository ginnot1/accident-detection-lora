// types.h
// Shared data types used across tasks.
// Defining these in a header avoids circular dependencies.

#pragma once
#include <Arduino.h>

// Event types posted to event_queue
typedef enum {
    EVT_ACCIDENT_AUTO = 0,  // Gyroscope triggered
    EVT_SOS_MANUAL    = 1,  // Button pressed
} event_type_t;

// GPS position snapshot
typedef struct {
    double    latitude;
    double    longitude;
    float     hdop;         // Horizontal dilution of precision (lower = better)
    uint32_t  timestamp;    // millis() when this fix was recorded
    bool      valid;        // False if no fix yet
} gps_data_t;

// IMU raw reading (accelerometer only for crash detection)
typedef struct {
    int16_t   ax, ay, az;  // Raw ADC values from MPU6050
    float     resultant_g; // Computed magnitude in g
    uint32_t  timestamp;
} imu_data_t;

// Message to LoRa task
typedef struct {
    event_type_t  type;
    gps_data_t    gps;
    char          payload[128]; // Pre-formatted LoRa string
} lora_message_t;