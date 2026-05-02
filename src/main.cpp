// main.cpp
// Entry point. Creates FreeRTOS queues, initializes hardware, launches tasks.
//
// ESP32 runs FreeRTOS natively. setup() runs on Core 1 before the scheduler.
// loop() is itself a FreeRTOS task (loopTask) — we leave it empty and let
// our own tasks do the work.
//
// Core affinity:
// Core 0: WiFi/BT stack (built-in), button_task, alert_task, lora_task
// Core 1: Time-critical tasks — imu_task, gps_task
// This prevents WiFi interrupts from affecting IMU timing.

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include "config.h"
#include "types.h"

// --- External task and init function declarations ---
extern bool imu_init();
extern bool gps_init();
extern bool lora_init();
extern void imu_task(void*);
extern void gps_task(void*);
extern void button_task(void*);
extern void alert_task(void*);
extern void lora_task(void*);

// --- Global queue handles ---
// Defined here, declared extern in files that use them
QueueHandle_t accident_queue;
QueueHandle_t event_queue;
QueueHandle_t lora_queue;

// Task handles — kept for potential runtime monitoring/debugging
TaskHandle_t h_imu    = NULL;
TaskHandle_t h_gps    = NULL;
TaskHandle_t h_button = NULL;
TaskHandle_t h_alert  = NULL;
TaskHandle_t h_lora   = NULL;

void setup() {
    Serial.begin(BAUD_MONITOR);
    delay(1000);
    Serial.println("\n=== Accident Detection System v2.0 ===");
    Serial.printf("Node ID: %s\n", NODE_ID);
    Serial.printf("Free heap at boot: %lu bytes\n", esp_get_free_heap_size());

    pinMode(PIN_LED, OUTPUT);
    digitalWrite(PIN_LED, LOW);

    // --- Create queues ---
    // Queue sizes are deliberately small — if they fill up, we have
    // a processing bottleneck, not a queue size problem
    accident_queue = xQueueCreate(QUEUE_ACCIDENT_DEPTH, sizeof(imu_data_t));
    event_queue    = xQueueCreate(QUEUE_EVENT_DEPTH,    sizeof(event_type_t));
    lora_queue     = xQueueCreate(QUEUE_LORA_DEPTH,     sizeof(lora_message_t));

    if (!accident_queue || !event_queue || !lora_queue) {
        Serial.println("FATAL: Queue creation failed — halting");
        while(1) { delay(1000); }
    }

    // --- Initialize hardware ---
    bool ok = true;
    ok &= imu_init();
    ok &= gps_init();
    ok &= lora_init();

    if (!ok) {
        Serial.println("WARNING: One or more modules failed init — system degraded");
        // Not fatal — we attempt to continue with available hardware
        // A real production system would enter a fault state and report via LoRa
    }

    // --- Launch FreeRTOS tasks ---
    // xTaskCreatePinnedToCore(function, name, stack_words, param, priority, handle, core)
    //
    // Priority scale: 0 (lowest) to configMAX_PRIORITIES-1 (highest)
    // Higher priority tasks preempt lower priority tasks when they're ready to run

    xTaskCreatePinnedToCore(imu_task,    "imu",    STACK_IMU,    NULL, 3, &h_imu,    1);
    xTaskCreatePinnedToCore(gps_task,    "gps",    STACK_GPS,    NULL, 2, &h_gps,    1);
    xTaskCreatePinnedToCore(button_task, "button", STACK_BUTTON, NULL, 2, &h_button, 0);
    xTaskCreatePinnedToCore(alert_task,  "alert",  STACK_ALERT,  NULL, 3, &h_alert,  0);
    xTaskCreatePinnedToCore(lora_task,   "lora",   STACK_LORA,   NULL, 1, &h_lora,   0);

    Serial.println("All tasks launched. Scheduler running.");
    Serial.printf("Free heap after init: %lu bytes\n\n", esp_get_free_heap_size());
}

void loop() {
    // Intentionally empty.
    // All work happens in FreeRTOS tasks.
    // The loopTask (this function) runs at priority 1 — lowest in our system.
    // Printing system stats here every 30 seconds is useful during development:
    static uint32_t last_print = 0;
    if (millis() - last_print > 30000) {
        last_print = millis();
        Serial.printf("[SYS] Heap: %lu bytes free | Tasks: %u running\n",
                      esp_get_free_heap_size(),
                      uxTaskGetNumberOfTasks());
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
}