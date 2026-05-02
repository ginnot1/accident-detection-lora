// button.cpp
// FreeRTOS task: polls the emergency button with hardware debounce logic.
// Posts EVT_SOS_MANUAL to event_queue on a clean press.
//
// Why polling instead of interrupts?
// Interrupts work but require careful ISR design (no blocking calls, no heap,
// careful with FreeRTOS API). Polling at 20ms is more than adequate for a
// button and avoids ISR complexity. This is a deliberate tradeoff.

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include "config.h"
#include "types.h"

extern QueueHandle_t event_queue;

void button_task(void *pvParameters) {
    pinMode(PIN_BUTTON, INPUT_PULLUP);

    // Debounce state machine
    bool     last_raw   = HIGH;
    bool     confirmed  = HIGH;
    uint8_t  stable_cnt = 0;
    const uint8_t STABLE_REQUIRED = 5;  // 5 × 20ms = 100ms stable for confirmation

    Serial.println("[Button] Task started");

    for (;;) {
        bool raw = digitalRead(PIN_BUTTON);

        if (raw == last_raw) {
            if (stable_cnt < STABLE_REQUIRED) stable_cnt++;
        } else {
            stable_cnt = 0;
        }
        last_raw = raw;

        if (stable_cnt >= STABLE_REQUIRED && raw != confirmed) {
            confirmed = raw;

            // LOW = pressed (INPUT_PULLUP, button connects to GND)
            if (confirmed == LOW) {
                Serial.println("[Button] SOS button pressed");
                event_type_t evt = EVT_SOS_MANUAL;
                xQueueSend(event_queue, &evt, 0);  // Non-blocking
            }
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}