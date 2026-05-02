// alert.cpp
// FreeRTOS task: consumes events from accident_queue and button events,
// assembles the LoRa payload with GPS coordinates, posts to lora_queue.
//
// This task is the "brain" — it decides what to do when something happens.
// It doesn't read sensors directly and doesn't talk to hardware directly.
// That separation is what makes each module testable independently.

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include "config.h"
#include "types.h"
#include "gps.h"

extern QueueHandle_t accident_queue;
extern QueueHandle_t event_queue;
extern QueueHandle_t lora_queue;

// Waits up to GPS_VALID_TIMEOUT_MS for a valid GPS fix
// Returns true if a valid fix was obtained
static bool wait_for_gps(gps_data_t *gps_out) {
    uint32_t start = millis();

    while ((millis() - start) < GPS_VALID_TIMEOUT_MS) {
        if (gps_get_position(gps_out) && gps_out->valid) {
            // Check that the fix isn't stale
            if ((millis() - gps_out->timestamp) < GPS_STALE_THRESHOLD_MS) {
                return true;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }

    Serial.println("[Alert] GPS fix timed out — sending without coordinates");
    return false;
}

static void build_payload(lora_message_t *msg) {
    const char type_char = (msg->type == EVT_ACCIDENT_AUTO) ? 'A' : 'M';

    if (msg->gps.valid) {
        snprintf(msg->payload, sizeof(msg->payload),
                 "%c,%s,%.6f,%.6f,%.1f,%lu",
                 type_char,
                 NODE_ID,
                 msg->gps.latitude,
                 msg->gps.longitude,
                 msg->gps.hdop,
                 (unsigned long)(millis() / 1000));
    } else {
        // No GPS fix — send alert anyway with placeholder coordinates
        // A partial alert with known node ID is better than no alert
        snprintf(msg->payload, sizeof(msg->payload),
                 "%c,%s,0.0,0.0,99.9,%lu",
                 type_char,
                 NODE_ID,
                 (unsigned long)(millis() / 1000));
    }
}

void alert_task(void *pvParameters) {
    imu_data_t    imu_event;
    event_type_t  manual_event;
    lora_message_t outgoing;

    Serial.println("[Alert] Task started");

    for (;;) {
        // Check both queues with a short timeout
        // Priority: automatic accident > manual SOS (both trigger same action,
        // but automatic is more time-critical)

        if (xQueueReceive(accident_queue, &imu_event, pdMS_TO_TICKS(10)) == pdTRUE) {
            Serial.printf("[Alert] Processing AUTO event — peak %.2fg\n",
                          imu_event.resultant_g);
            outgoing.type = EVT_ACCIDENT_AUTO;
            wait_for_gps(&outgoing.gps);
            build_payload(&outgoing);
            xQueueSend(lora_queue, &outgoing, pdMS_TO_TICKS(1000));
        }

        if (xQueueReceive(event_queue, &manual_event, pdMS_TO_TICKS(10)) == pdTRUE) {
            Serial.println("[Alert] Processing MANUAL SOS event");
            outgoing.type = EVT_SOS_MANUAL;
            wait_for_gps(&outgoing.gps);
            build_payload(&outgoing);
            xQueueSend(lora_queue, &outgoing, pdMS_TO_TICKS(1000));
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}