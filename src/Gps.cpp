// gps.cpp
// FreeRTOS task: continuously parses NMEA sentences from NEO-6M GPS.
// Other tasks access GPS data through a mutex-protected getter function.
//
// Why a mutex here?
// gps_data is written by gps_task on Core 1 and read by alert_task on Core 0.
// Without a mutex, you can read a partially-written struct — latitude updated
// but longitude still from the previous fix. That's a race condition.
// Mutex ensures the read sees a consistent snapshot.

#include <HardwareSerial.h>
#include <TinyGPS++.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include "config.h"
#include "types.h"

// GPS serial port — ESP32 has 3 hardware UARTs
// UART2 = Serial2, which we remap to our pins
static HardwareSerial gps_serial(2);
static TinyGPSPlus    gps;
static gps_data_t     gps_data;
static SemaphoreHandle_t gps_mutex;

bool gps_init() {
    gps_serial.begin(BAUD_GPS, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);

    gps_mutex = xSemaphoreCreateMutex();
    if (gps_mutex == NULL) {
        Serial.println("[GPS] ERROR: Failed to create mutex");
        return false;
    }

    // Initialize with invalid state
    gps_data.valid = false;
    Serial.println("[GPS] NEO-6M initialized on UART2");
    return true;
}

// Thread-safe GPS data getter.
// Caller receives a copy of the struct — safe to use after function returns.
bool gps_get_position(gps_data_t *out) {
    if (xSemaphoreTake(gps_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return false;  // Couldn't acquire mutex within 100ms
    }
    *out = gps_data;   // Copy the struct
    xSemaphoreGive(gps_mutex);
    return true;
}

void gps_task(void *pvParameters) {
    Serial.println("[GPS] Task started");

    for (;;) {
        // Drain the UART buffer — TinyGPS++ processes one character at a time
        while (gps_serial.available() > 0) {
            char c = gps_serial.read();
            gps.encode(c);  // Feed to NMEA parser
        }

        // If we have a new valid fix, update shared struct
        if (gps.location.isValid() && gps.location.isUpdated()) {
            if (xSemaphoreTake(gps_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                gps_data.latitude  = gps.location.lat();
                gps_data.longitude = gps.location.lng();
                gps_data.hdop      = gps.hdop.isValid() ? (float)gps.hdop.value() / 100.0f : 99.9f;
                gps_data.timestamp = millis();
                gps_data.valid     = true;
                xSemaphoreGive(gps_mutex);
            }
        }

        // Yield for 10ms — GPS sends at 1Hz so we don't need to spin faster
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}