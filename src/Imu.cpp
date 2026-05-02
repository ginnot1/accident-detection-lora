// imu.cpp
// FreeRTOS task: reads MPU6050 at 100Hz, detects crash events,
// posts to accident_queue when threshold exceeded.
//
// Why raw I2C instead of a library?
// The Wire library works fine, but reading MPU6050 registers directly
// teaches you how I2C peripheral access actually works — the same
// pattern you'd use in ESP-IDF or bare metal C.

#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include "config.h"
#include "types.h"
#include <math.h>

// Queue handle — defined in main.cpp, declared extern here
extern QueueHandle_t accident_queue;

// --- MPU6050 register addresses ---
// These come from the MPU6050 register map datasheet.
// Every professional firmware engineer has read at least one register map.
#define MPU6050_PWR_MGMT_1   0x6B
#define MPU6050_ACCEL_CONFIG 0x1C
#define MPU6050_ACCEL_XOUT_H 0x3B
#define MPU6050_TEMP_OUT_H   0x41

static bool mpu_write_reg(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(IMU_ADDR);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;  // 0 = success
}

static bool mpu_read_accel(int16_t *ax, int16_t *ay, int16_t *az) {
    // Request 6 bytes starting at ACCEL_XOUT_H (X high, X low, Y high, Y low, Z high, Z low)
    Wire.beginTransmission(IMU_ADDR);
    Wire.write(MPU6050_ACCEL_XOUT_H);
    if (Wire.endTransmission(false) != 0) return false;  // false = repeated start

    Wire.requestFrom((uint8_t)IMU_ADDR, (uint8_t)6);
    if (Wire.available() < 6) return false;

    // Each axis is two's complement 16-bit: high byte first, then low byte
    *ax = (int16_t)(Wire.read() << 8 | Wire.read());
    *ay = (int16_t)(Wire.read() << 8 | Wire.read());
    *az = (int16_t)(Wire.read() << 8 | Wire.read());
    return true;
}

bool imu_init() {
    Wire.begin(PIN_SDA, PIN_SCL);

    // Wake the MPU6050 — it starts in sleep mode (register 0x6B bit 6 = 1)
    // Writing 0x00 clears sleep and selects internal 8MHz oscillator
    if (!mpu_write_reg(MPU6050_PWR_MGMT_1, 0x00)) {
        Serial.println("[IMU] ERROR: device not responding on I2C");
        return false;
    }

    // Set accelerometer range to ±2g (ACCEL_CONFIG bits [4:3] = 00)
    // ±2g gives 16384 LSB/g — maximum resolution for detecting subtle pre-crash motion
    mpu_write_reg(MPU6050_ACCEL_CONFIG, ACCEL_RANGE << 3);

    Serial.printf("[IMU] MPU6050 initialized at 0x%02X, range ±%dg\n",
                  IMU_ADDR, (int)(2 << ACCEL_RANGE));
    return true;
}

// FreeRTOS task function
// Convention: task functions are void, take void* parameter, never return
void imu_task(void *pvParameters) {
    const TickType_t sample_period = pdMS_TO_TICKS(1000 / IMU_SAMPLE_RATE_HZ);
    const float      threshold_raw = CRASH_THRESHOLD_G * ACCEL_LSB_PER_G;
    const uint32_t   crash_ticks   = CRASH_DURATION_MS;

    TickType_t       last_wake_time = xTaskGetTickCount();
    uint32_t         above_threshold_since = 0;
    bool             in_crash_window       = false;
    uint32_t         cooldown_until        = 0;

    imu_data_t reading;

    Serial.println("[IMU] Task started");

    for (;;) {
        // vTaskDelayUntil: sleeps until (last_wake_time + sample_period)
        // More accurate than vTaskDelay — compensates for execution time
        // This is the professional way to implement periodic tasks in FreeRTOS
        vTaskDelayUntil(&last_wake_time, sample_period);

        if (!mpu_read_accel(&reading.ax, &reading.ay, &reading.az)) {
            Serial.println("[IMU] Read failed");
            continue;
        }

        // Resultant acceleration magnitude: sqrt(ax² + ay² + az²)
        // At rest, this should read ~1g (gravity on the dominant axis)
        // A crash causes a spike well above that
        float magnitude = sqrtf(
            (float)reading.ax * reading.ax +
            (float)reading.ay * reading.ay +
            (float)reading.az * reading.az
        );
        reading.resultant_g = magnitude / ACCEL_LSB_PER_G;
        reading.timestamp   = millis();

        uint32_t now = millis();

        // Cooldown check: don't re-trigger within 30 seconds of last alert
        if (now < cooldown_until) continue;

        if (magnitude >= threshold_raw) {
            if (!in_crash_window) {
                // First sample above threshold — start timing
                above_threshold_since = now;
                in_crash_window = true;
            } else if ((now - above_threshold_since) >= crash_ticks) {
                // Sustained above threshold — genuine crash, not a speed bump
                Serial.printf("[IMU] CRASH DETECTED! Peak: %.2fg\n", reading.resultant_g);

                // Post to accident_queue (non-blocking — if queue full, drop)
                xQueueSend(accident_queue, &reading, 0);

                cooldown_until  = now + COOLDOWN_MS;
                in_crash_window = false;
            }
        } else {
            // Dropped below threshold — reset window
            in_crash_window = false;
        }
    }
}