# Accident Detection and Emergency Messaging System
### ESP32 + LoRa + FreeRTOS — v2.0

An embedded IoT system that detects vehicle accidents using a 6-axis IMU and automatically transmits GPS coordinates over LoRa to emergency services. Supports both automatic (gyroscope-triggered) and manual (button-press) SOS modes.

Originally designed as a university final project (Arduino + GSM, 2021). This version is a complete professional rewrite using modern embedded systems practices: FreeRTOS multi-tasking, hardware UART mapping, mutex-protected shared data, and infrastructure-independent LoRa communication.

---

## Why LoRa over GSM

The original system used a SIM900A GSM module — functional, but dependent on a cellular carrier, a SIM contract, and network coverage. In rural Canada and mountain regions, cellular dead zones are exactly where accidents happen.

LoRa solves this directly:

| Feature | GSM/GPRS | LoRa (this system) |
|---|---|---|
| Infrastructure required | Carrier network + SIM | LoRa gateway (community or self-deployed) |
| Per-message cost | Yes | No |
| Rural coverage | Poor | 2–15 km range (line of sight) |
| Power consumption | High (800mA peak TX) | Low (120mA peak TX) |
| Canada coverage | Variable | The Things Network + Helium Network |

A single $100 LoRa gateway covers a 15 km radius. The Things Network provides free community infrastructure across most Canadian cities.

---

## Hardware

| Component | Role | Interface |
|---|---|---|
| ESP32 (DevKit v1) | Main MCU, FreeRTOS scheduler | — |
| MPU6050 (GY-521) | 6-axis IMU, accident detection | I2C |
| NEO-6M GPS | Position acquisition | UART2 |
| RYLR998 | LoRa transceiver (915 MHz) | UART1 |
| Push button | Manual SOS trigger | GPIO 4 |
| LED (onboard) | Alert confirmation indicator | GPIO 2 |

### Pin assignments

| ESP32 Pin | Module | Module Pin |
|---|---|---|
| GPIO 21 | MPU6050 | SDA |
| GPIO 22 | MPU6050 | SCL |
| GPIO 16 | NEO-6M | TX → ESP32 RX |
| GPIO 17 | NEO-6M | RX ← ESP32 TX |
| GPIO 18 | RYLR998 | TX → ESP32 RX |
| GPIO 19 | RYLR998 | RX ← ESP32 TX |
| GPIO 4 | Button | (INPUT_PULLUP, active LOW) |
| GPIO 2 | LED | Onboard |
| 3.3V | MPU6050 | VCC |
| 5V | NEO-6M, RYLR998 | VCC |
| GND | All modules | GND |

---

## Software architecture

The system runs five concurrent FreeRTOS tasks with explicit core affinity. Time-critical sensor tasks run on Core 1 to prevent interference from the ESP32's internal WiFi/BT stack on Core 0.

```
Core 1 (sensor tasks)           Core 0 (comms tasks)
─────────────────────           ────────────────────
imu_task    (priority 3)        alert_task  (priority 3)
gps_task    (priority 2)        button_task (priority 2)
                                lora_task   (priority 1)
```

### Inter-task communication

```
imu_task ──→ accident_queue ──→ alert_task ──→ lora_queue ──→ lora_task
                                    ↑
button_task ──→ event_queue ────────┘
                                    ↑
gps_task ──→ [mutex-protected] ─────┘
```

Tasks never share memory directly. All communication goes through FreeRTOS queues and mutexes. This prevents race conditions and makes each module independently testable.

### Task responsibilities

**`imu_task`** — Reads MPU6050 accelerometer at 100 Hz via raw I2C register access. Computes resultant acceleration magnitude using `sqrt(ax² + ay² + az²)`. Posts to `accident_queue` when magnitude exceeds 2.5g for more than 50ms continuously. Enforces a 30-second cooldown after each trigger.

**`gps_task`** — Continuously parses NMEA sentences from NEO-6M via TinyGPS++. Updates a shared `gps_data_t` struct protected by a FreeRTOS mutex. Exposes a thread-safe `gps_get_position()` getter that returns a copy of the struct.

**`button_task`** — Polls the emergency button every 20ms with a software debounce state machine (5 consecutive stable reads = confirmed press). Posts `EVT_SOS_MANUAL` to `event_queue` on a clean press.

**`alert_task`** — Consumes events from `accident_queue` and `event_queue`. For each event, waits up to 5 seconds for a valid GPS fix, builds the LoRa payload string, and posts to `lora_queue`. Sends an alert without coordinates if GPS is unavailable — a partial alert with a known node ID is better than no alert.

**`lora_task`** — Manages the RYLR998 via AT commands over UART1. Receives formatted payloads from `lora_queue` and transmits to the gateway. Implements a single retry on failure. Confirms successful transmission with a 500ms LED pulse.

---

## Accident detection algorithm

```
Resultant = sqrt(ax² + ay² + az²)

At rest:    ~1.0g  (gravity on dominant axis)
Speed bump: ~1.5g  (brief spike, filtered by duration check)
Crash:      >2.5g  sustained for >50ms  → TRIGGER
```

The duration requirement eliminates false positives from road bumps and potholes. The 30-second cooldown prevents repeated alerts from the same event.

Threshold values are defined in `include/config.h` and can be tuned without touching algorithm code.

---

## LoRa message format

```
TYPE,NODE_ID,LATITUDE,LONGITUDE,HDOP,TIMESTAMP
```

| Field | Description | Example |
|---|---|---|
| TYPE | `A` = automatic (crash), `M` = manual (SOS) | `A` |
| NODE_ID | Unique device identifier | `node01` |
| LATITUDE | Decimal degrees, 6 decimal places | `45.501700` |
| LONGITUDE | Decimal degrees, 6 decimal places | `-73.567300` |
| HDOP | GPS accuracy (lower = better, <2.0 = good) | `1.2` |
| TIMESTAMP | Seconds since boot | `3842` |

Example payload:
```
A,node01,45.501700,-73.567300,1.2,3842
M,node01,45.501700,-73.567300,1.4,5201
```

If no GPS fix is available within 5 seconds of an event, coordinates are sent as `0.0,0.0` with HDOP `99.9` so the receiving gateway can flag the message as position-unknown rather than silently discarding it.

---

## Project structure

```
accident-detection-lora/
├── include/
│   ├── config.h        # All pin assignments, thresholds, constants
│   └── types.h         # Shared data structures (gps_data_t, lora_message_t, etc.)
├── src/
│   ├── main.cpp        # FreeRTOS setup, queue creation, task launch
│   ├── imu.cpp         # MPU6050 driver + crash detection task
│   ├── gps.cpp         # NEO-6M parser + mutex-protected GPS task
│   ├── lora.cpp        # RYLR998 AT command driver + LoRa task
│   ├── alert.cpp       # Alert coordinator task
│   └── button.cpp      # Debounced button task
├── platformio.ini      # Build system configuration
├── DESIGN.md           # Architecture decisions and hardware spec
└── README.md           # This file
```

---

## Build and flash

This project uses [PlatformIO](https://platformio.org/) — the professional build system for embedded development. It handles toolchain installation, library management, and flashing automatically.

**Install PlatformIO:**
```bash
pip install platformio
# or use the VS Code PlatformIO extension
```

**Build:**
```bash
pio run
```

**Flash to ESP32:**
```bash
pio run --target upload
```

**Serial monitor (115200 baud):**
```bash
pio device monitor
```

Expected startup output:
```
=== Accident Detection System v2.0 ===
Node ID: node01
Free heap at boot: 298432 bytes
[IMU] MPU6050 initialized at 0x68, range ±2g
[GPS] NEO-6M initialized on UART2
[LoRa] >> AT
[LoRa] >> AT+NETWORKID=18
[LoRa] >> AT+ADDRESS=100
[LoRa] >> AT+BAND=915000000
[LoRa] RYLR998 initialized
All tasks launched. Scheduler running.
```

---

## Configuration

All tunable parameters are in `include/config.h`. No other file needs to change for hardware adjustments.

Key parameters:

```cpp
#define CRASH_THRESHOLD_G   2.5f    // Resultant g above this = crash candidate
#define CRASH_DURATION_MS   50      // Must exceed threshold for this long
#define COOLDOWN_MS         30000   // Lockout after trigger (ms)
#define GPS_VALID_TIMEOUT_MS 5000   // Max wait for GPS fix before sending anyway
#define LORA_SF             9       // Spreading factor: higher = longer range, slower
#define LORA_BAND           915000000  // 915 MHz (Canada/USA)
#define NODE_ID             "node01"
```

To deploy multiple nodes, change `NODE_ID` and `LORA_ADDRESS` per device.

---

## Git branch history

```
main
├── feature/imu-driver        IMU raw I2C driver + FreeRTOS crash detection task
├── feature/gps-lora          GPS mutex-protected task + LoRa AT command driver
├── feature/alert-button      Alert coordinator + debounced button handler
└── feature/main-and-build    FreeRTOS orchestration + PlatformIO config
```

---

## Comparison with v1.0 (2021)

| | v1.0 (Arduino + GSM) | v2.0 (ESP32 + LoRa) |
|---|---|---|
| MCU | ATmega328P (8-bit, 2KB RAM) | ESP32 (32-bit dual-core, 520KB RAM) |
| RTOS | None (single loop) | FreeRTOS with 5 tasks |
| Serial ports | 1 hardware + SoftwareSerial hacks | 3 hardware UARTs |
| Communication | GSM SMS (SIM card required) | LoRa (no SIM, no carrier) |
| Rural coverage | Poor (cellular dead zones) | 2–15 km per gateway |
| Cost per alert | Carrier SMS rate | Free |
| I2C access | Arduino Wire library | Raw register access |
| Concurrency | None | Queue + mutex inter-task comms |

---

## Possible extensions

- **Acknowledgement system:** Gateway sends LoRa ACK back to node; node retries until confirmed received
- **Additional sensors:** Shock sensor (SW-420), vehicle speed via OBD-II
- **Cancel window:** 10-second delay with button-press cancel before transmitting (reduces false SOS from minor impacts)
- **Deep sleep mode:** ESP32 light sleep between IMU polls for battery-powered deployment
- **Dashboard:** Node-RED or Grafana dashboard consuming gateway MQTT feed

---

## Libraries

- [TinyGPS++](https://github.com/mikalhart/TinyGPSPlus) — NMEA sentence parser
- ESP32 Arduino core — FreeRTOS, Wire, HardwareSerial (built-in)
- [PlatformIO](https://platformio.org/) — build system

---

## Author

Chouchene Bahaeddine  
B.Sc. Applied Computer Technology, ISET Beja (2021)  
Career transition: Embedded Systems / IoT Engineering  
Montreal, Quebec, Canada