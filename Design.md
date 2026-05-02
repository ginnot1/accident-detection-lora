# Accident Detection and Emergency Messaging System
## Version 2.0 — ESP32 + LoRa

## Hardware

| Component     | Role                          | Interface |
|---------------|-------------------------------|-----------|
| ESP32         | Main MCU, FreeRTOS scheduler  | —         |
| MPU6050       | 6-axis IMU, accident detection| I2C       |
| NEO-6M GPS    | Position acquisition          | UART2     |
| RYLR998       | LoRa transceiver              | UART1     |
| Button        | Manual SOS trigger            | GPIO PIN4 |
| LED (red)     | Alert indicator               | GPIO PIN2 |

## Pin assignments

| ESP32 Pin | Connected to      |
|-----------|-------------------|
| GPIO 21   | MPU6050 SDA       |
| GPIO 22   | MPU6050 SCL       |
| GPIO 16   | GPS RX (NEO-6M TX)|
| GPIO 17   | GPS TX (NEO-6M RX)|
| GPIO 18   | LoRa RX (RYLR TX) |
| GPIO 19   | LoRa TX (RYLR RX) |
| GPIO 4    | Button (INPUT_PULLUP) |
| GPIO 2    | Red LED (onboard) |
| 3.3V      | MPU6050 VCC       |
| 5V        | NEO-6M VCC, RYLR VCC |
| GND       | All modules GND   |

## FreeRTOS task architecture

Task 1 — imu_task        (Core 1, priority 3): Reads MPU6050 at 100Hz.
                          Applies a threshold filter. Posts to accident_queue.
Task 2 — gps_task        (Core 1, priority 2): Parses NMEA from NEO-6M.
                          Updates gps_data_t struct protected by mutex.
Task 3 — button_task     (Core 0, priority 2): Polls button with debounce.
                          Posts MANUAL_SOS to event_queue on press.
Task 4 — alert_task      (Core 0, priority 3): Consumes accident_queue
                          and event_queue. Acquires GPS. Sends LoRa message.
Task 5 — lora_task       (Core 0, priority 1): Manages RYLR998.
                          Receives messages from alert_queue. Handles AT commands.

## Message format (LoRa payload)

TYPE,SENSOR_ID,LAT,LON,ACCURACY,TIMESTAMP
A,node01,45.5017,-73.5673,2.5,1705123456
M,node01,45.5017,-73.5673,2.5,1705123456

A = automatic (gyroscope-detected accident)
M = manual (button press)

## Accident detection algorithm

Threshold: resultant acceleration > 2.5g for > 50ms
Formula: sqrt(ax² + ay² + az²) > 24525 (raw units, 2g range = 16384 LSB/g)
Cooldown: 30 seconds after trigger before system re-arms

## Why LoRa over GSM

- No SIM card or carrier required
- 2-15km range (line of sight), 1-5km urban
- -148dBm receiver sensitivity
- 10-20 year battery life on AA cells (not relevant here, noted for context)
- The Things Network provides free community infrastructure in Canada