# Architecture Decision Records

## ADR-1: Use an ESP32 as the tracking and control node

- **Status:** Accepted
- **Date:** 2026
- **Context:** The tracker must process GPS data, detect motion, evaluate a geofence, expose controls, drive local alerts, and operate without an internet connection.
- **Decision:** Use an ESP32 DevKit V1 (ESP32-WROOM-32) as the sole tracking controller.
- **Consequences:** Bluetooth, Wi-Fi, UART, I2C, SPI, PWM, flash storage, and a 80 MHz CPU clock are available. The ESP32 polls sensors and runs geofence logic locally. Wi-Fi and cloud hosting are not required.

## ADR-2: Transport live data over BLE GATT

- **Status:** Accepted
- **Date:** 2026
- **Context:** A nearby phone or laptop needs frequent location updates and commands. The system should remain low-cost and operate offline.
- **Decision:** Expose one custom BLE GATT service with separate read/notify and write characteristics. Publish location state about once per second and provide a BLE-to-UDP bridge for Node-RED.
- **Consequences:** The device supports one GATT client at a time. Short text values fit constrained notifications; the Python bridge reconstructs JSON. BLE range is approximately 10-30 m indoors and is not suitable for remote tracking.

## ADR-3: Keep geofence evaluation and alerts on the device

- **Status:** Accepted
- **Date:** 2026
- **Context:** Alerting must continue if the monitoring client disconnects or the internet is unavailable.
- **Decision:** Parse custom or phone-centred fences on the ESP32, calculate haversine distance every second, and control the buzzer locally.
- **Consequences:** A custom fence can be 20 m or larger. A 10 m hysteresis zone and three consecutive readings reduce GPS boundary churn. Crossing outside generates three alerts separated by one second; re-entry generates one alert.

## ADR-4: Sleep the GPS receiver after inactivity

- **Status:** Accepted
- **Date:** 2026
- **Context:** Continuous GPS operation is the main power load. The motion sensor can determine when location updates are likely to be needed.
- **Decision:** Poll the MPU6050 at 10 Hz and, after 30 s without motion, put the NEO-6M into stop-GNSS mode through its serial interface. Wake it on detected motion or find mode.
- **Consequences:** The existing GPS serial link is reused, avoiding an additional MOSFET and wiring. The receiver module and regulator remain powered, and the ESP32 remains awake. Battery estimates must be confirmed with current measurements.

## ADR-5: Require BLE pairing and encrypted connections

- **Status:** Accepted
- **Date:** 2026
- **Context:** Location and control characteristics expose sensitive state and allow fence changes.
- **Decision:** Enable LE Secure Connections "Just Works" pairing by default, encrypt characteristic access, and disconnect clients that remain unauthenticated for 30 s. Support passkey mode and an explicit unsecured mode for development.
- **Consequences:** Windows or a phone may need to pair before access. Just Works does not protect the pairing exchange from nearby interception. A static passkey mode is available in firmware but may have platform compatibility issues.

## ADR-6: Retain an event log in LittleFS

- **Status:** Accepted
- **Date:** 2026
- **Context:** Field failures such as GPS loss, BLE disconnection, sensor failure, resets, and fence crossings need post-incident evidence.
- **Decision:** Store timestamped event records in LittleFS, rotate the log at 64 KB, keep the newest six lines available over BLE, and expose full and recent logs over serial.
- **Consequences:** Log content survives power cycles. Flash wear is bounded by rotation, but the log is not cryptographically protected or intended as a tamper-evident audit trail.

## ADR-7: Use Node-RED and a local BLE bridge for monitoring

- **Status:** Accepted
- **Date:** 2026
- **Context:** The ESP32 cannot provide the required map UI directly, and Wi-Fi/cloud integration would increase power and attack surface.
- **Decision:** Run a Python `bleak` bridge on the host, exchange JSON over local UDP ports 5005/5006, and visualize and command the tracker through Node-RED.
- **Consequences:** Node-RED is an optional monitoring component. The USB/serial JSON interface is a fallback that does not require a Python bridge.
