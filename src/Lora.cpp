// lora.cpp
// FreeRTOS task: manages RYLR998 LoRa module via AT commands.
// Receives formatted payloads from alert_task via lora_queue and transmits.
//
// AT command pattern:
// Send: "AT+SEND=<address>,<length>,<data>\r\n"
// Response: "+OK\r\n" on success, "+ERR=<code>\r\n" on failure
//
// This is the same AT command pattern you saw in the 2021 project with SIM900A.
// The concept is identical — serial text commands to a modem.
// Professional firmware wraps this in a state machine to handle timeouts.

#include <HardwareSerial.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include "config.h"
#include "types.h"

extern QueueHandle_t lora_queue;

static HardwareSerial lora_serial(1);  // UART1

// Reads response from RYLR998, returns true if "+OK" received within timeout_ms
static bool lora_wait_ok(uint32_t timeout_ms) {
    char     buf[64] = {0};
    uint8_t  idx     = 0;
    uint32_t start   = millis();

    while ((millis() - start) < timeout_ms) {
        while (lora_serial.available() && idx < sizeof(buf) - 1) {
            char c = lora_serial.read();
            buf[idx++] = c;
            buf[idx] = '\0';

            if (strstr(buf, "+OK")) return true;
            if (strstr(buf, "+ERR")) {
                Serial.printf("[LoRa] Error response: %s\n", buf);
                return false;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    Serial.println("[LoRa] Timeout waiting for response");
    return false;
}

static void lora_send_at(const char *cmd) {
    lora_serial.print(cmd);
    lora_serial.print("\r\n");
    Serial.printf("[LoRa] >> %s\n", cmd);
}

bool lora_init() {
    lora_serial.begin(BAUD_LORA, SERIAL_8N1, PIN_LORA_RX, PIN_LORA_TX);
    vTaskDelay(pdMS_TO_TICKS(1000));  // RYLR998 boot time

    char cmd[64];

    // Test comms
    lora_send_at("AT");
    if (!lora_wait_ok(2000)) {
        Serial.println("[LoRa] ERROR: RYLR998 not responding");
        return false;
    }

    // Set network ID — all nodes on the same network must match
    snprintf(cmd, sizeof(cmd), "AT+NETWORKID=%d", LORA_NETWORK_ID);
    lora_send_at(cmd);
    lora_wait_ok(2000);

    // Set this node's address
    snprintf(cmd, sizeof(cmd), "AT+ADDRESS=%d", LORA_ADDRESS);
    lora_send_at(cmd);
    lora_wait_ok(2000);

    // Set frequency band (915MHz for Canada/USA)
    snprintf(cmd, sizeof(cmd), "AT+BAND=%lu", (unsigned long)LORA_BAND);
    lora_send_at(cmd);
    lora_wait_ok(2000);

    // Set spreading factor and parameters
    // SF9 = good balance of range and data rate for this use case
    snprintf(cmd, sizeof(cmd), "AT+PARAMETER=%d,7,1,12", LORA_SF);
    lora_send_at(cmd);
    lora_wait_ok(2000);

    // Set Tx power
    snprintf(cmd, sizeof(cmd), "AT+CRFOP=%d", LORA_POWER);
    lora_send_at(cmd);
    lora_wait_ok(2000);

    Serial.println("[LoRa] RYLR998 initialized");
    return true;
}

void lora_task(void *pvParameters) {
    lora_message_t msg;
    char           at_cmd[160];

    Serial.println("[LoRa] Task started");

    for (;;) {
        // Block indefinitely until a message arrives in the queue
        if (xQueueReceive(lora_queue, &msg, portMAX_DELAY) == pdTRUE) {
            Serial.printf("[LoRa] Sending: %s\n", msg.payload);

            // AT+SEND=<gateway_addr>,<payload_length>,<payload>
            snprintf(at_cmd, sizeof(at_cmd),
                     "AT+SEND=%d,%d,%s",
                     LORA_GATEWAY_ADDR,
                     (int)strlen(msg.payload),
                     msg.payload);

            lora_send_at(at_cmd);

            if (lora_wait_ok(5000)) {
                Serial.println("[LoRa] Transmission successful");
                digitalWrite(PIN_LED, HIGH);
                vTaskDelay(pdMS_TO_TICKS(500));
                digitalWrite(PIN_LED, LOW);
            } else {
                Serial.println("[LoRa] Transmission FAILED — will retry once");
                vTaskDelay(pdMS_TO_TICKS(2000));
                lora_send_at(at_cmd);
                lora_wait_ok(5000);
            }
        }
    }
}