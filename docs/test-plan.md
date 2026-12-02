# Test Plan

## 1. Scope

This plan covers firmware unit tests, hardware integration, BLE behavior, geofence behavior, power-saving behavior, failure recovery, monitoring, and reliability measurement.

## 2. Environment

- ESP32 DevKit V1 with NEO-6M GPS, MPU6050, passive buzzer, and SSD1306 OLED
- PlatformIO
- PC with Bluetooth Low Energy support
- USB serial connection
- nRF Connect or a compatible BLE client
- Node-RED with `node-red-contrib-web-worldmap`, optionally
- Python 3 with `bleak`

## 3. Automated Tests

Run the native suite:

```sh
pio test -e native
```

Expected tests:

| Test | Pass criterion |
|---|---|
| Same-point distance | Result is within 0.01 m of zero |
| One degree of latitude | Result is approximately 111,195 m |
| Paris to London | Result is within 1,000 m of approximately 343.5 km |
| Valid and newline-terminated fences | Coordinates and radius parse correctly |
| Radius classification | 185 m is outside 100 m and inside 200 m |

## 4. Hardware and Firmware Verification

| ID | Procedure | Expected result |
|---|---|---|
| HW-01 | Flash firmware, open serial at 115200 baud, and reset | Boot log appears; OLED initializes or firmware continues if OLED is unavailable |
| HW-02 | Take the tracker outdoors and wait for a fix | Serial/OLED/BLE report `FIX` and a satellite count |
| HW-03 | Verify GPS TX/RX, MPU6050 I2C, buzzer, and OLED wiring | No startup hardware fault; each subsystem responds |

## 5. BLE Verification

Pair and connect to `IoT-T09-GPS`. Confirm notifications for the sequence, latitude, longitude, status, fence state, alerts, find state, and log characteristics.

| ID | Procedure | Expected result |
|---|---|---|
| BLE-01 | Read and subscribe to location/status characteristics | Values refresh about once per second |
| BLE-02 | Open a second client while the first is connected | Tracker accepts at most one GATT connection |
| BLE-03 | Connect without pairing | Firmware drops unauthenticated connection after 30 s when security is enabled |
| BLE-04 | Reconnect after pairing | Protected characteristics work after encryption |
| BLE-05 | Disconnect and reconnect | Bridge reconnects automatically; last state resumes |

## 6. Geofence Verification

Write UTF-8 text, not hexadecimal, to the fence configuration characteristic.

| ID | Procedure | Expected result |
|---|---|---|
| GF-01 | Write `LAT,LON,50` | State becomes `INSIDE`; no alert |
| GF-02 | Write a point approximately 220 m north with radius 50 m | `OUTSIDE` state and three alert notifications; buzzer buzzes |
| GF-03 | Write the same fence with radius 500 m | State becomes `INSIDE`; no duplicate exit |
| GF-04 | Write `OFF` | Fence state becomes `NOT SET` |
| GF-05 | Write malformed values or radius below 20 m | Fence remains unchanged |
| GF-06 | Stand near the boundary for several minutes | Three-reading confirmation and 10 m hysteresis prevent repeated toggling |
| GF-07 | Write `PHONE,50`, then no phone position | State becomes `NO PHONE POS` |
| GF-08 | Write fresh `lat,lon` values | State is calculated relative to the phone position |
| GF-09 | Stop updates for more than 30 s | Phone position expires and state becomes `NO PHONE POS` |

## 7. Find, Buzzer, and Event Log

| ID | Procedure | Expected result |
|---|---|---|
| FN-01 | Write `1` to the find characteristic | 0.7 s on / 0.3 s off buzzer pattern and `ON` find state |
| FN-02 | Keep find mode active | Location is published every second |
| FN-03 | Write `0` or wait 120 s | Find mode stops and reports `OFF` |
| LOG-01 | Send `log` over serial | Timestamped events include boot and relevant state changes |
| LOG-02 | Power-cycle the board and read the log | Existing events remain in flash |
| LOG-03 | Send `clearlog` | Flash log is erased |

## 8. Power and Failure Tests

| ID | Procedure | Expected result |
|---|---|---|
| PW-01 | Leave the tracker stationary for 30 s | GPS enters sleep/SLEEP state and motion wake is armed |
| PW-02 | Move the tracker | GPS wakes and location resumes after the next valid fix |
| MP-01 | Disconnect or fail MPU6050 I2C | Firmware logs MPU loss and retries I2C every 2 s; GPS stays safe and on |
| MP-02 | Restore MPU6050 I2C | Firmware recovers and normal motion sampling resumes |
| GP-01 | Disconnect GPS TX or hide the antenna | `OFFLINE` appears after 5 s; alert/beep occurs after 10 s |
| GP-02 | Leave GPS offline | Serial restarts GPS every 30 s |
| GP-03 | Restore GPS data | `GPS BACK ONLINE` appears and a fresh fix resumes |

## 9. Node-RED Monitoring

| ID | Procedure | Expected result |
|---|---|---|
| NR-01 | Start the BLE bridge and Node-RED flow | UDP location JSON reaches the world map |
| NR-02 | Change custom or phone fence from Node-RED | Command reaches BLE and state updates |
| NR-03 | Send Find ON/OFF from Node-RED | Buzzer state changes |
| NR-04 | Stop the BLE bridge | Bridge records/displays disconnected state and reconnects when restarted |

## 10. Reliability Test

1. Start `ble_bridge.py` and retain its generated `reliability_*.csv`.
2. Run for at least 72 hours where practical, periodically verifying BLE and GPS status.
3. Run:

```sh
python node-red/reliability.py reliability_*.csv
```

4. Record received versus sequence-number-derived expected messages, gaps, BLE drops, restarts, GPS status share, and alert counts.
5. Compare unexpected gaps against the flash log.

Acceptance is target-based rather than fixed until field measurements are complete:

- No repeated geofence alerts from GPS noise at the boundary
- BLE reconnect succeeds automatically
- Location delivery rate is reported rather than inferred
- GPS and MPU failure modes produce logged evidence
- 72-hour result is recorded for review
