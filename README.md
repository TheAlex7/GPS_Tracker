# GPS Tracker (CS244P Project, Group 9)

A battery-powered GPS tracker built on an ESP32. It sends its location to a nearby phone or laptop over Bluetooth Low Energy (BLE), raises alerts and buzzes when it leaves a geofence, and can be found by making it buzz. When it isn't moving it switches its GPS off to save power.

Team: Alex Lopez, Areeba Rashid, Arthur Wei

---

## Overview

```
 GPS satellites ──> NEO-6M GPS ──UART──┐
                                       │
   MPU6050 accelerometer ────I2C────> ESP32 ──BLE──> phone (nRF Connect)
                                       │      └────> laptop: ble_bridge.py ──UDP──> Node-RED map
   passive buzzer <──PWM───────────────┤
   OLED display  <──SPI────────────────┘
```

**Features**

- **Live location over BLE.** Latitude, longitude, GPS status and satellite count are sent once a second. The last known position keeps going out when the fix drops.
- **Geofence**, in one of two modes:
  - **Custom:** a fixed point plus a radius, e.g. `33.6405,-117.8443,50`.
  - **Phone:** the center follows the phone's own position, which the phone writes to the tracker.

  Leaving the fence sends an alert 3 times and buzzes for about 3 s. Coming back sends `BACK INSIDE`.
- **Find-by-buzz.** The phone switches it on. The tracker buzzes in a repeating pattern and sends its position every second until switched off, or for at most 2 minutes.
- **Power saving.** After 30 s with no motion (from the MPU6050), the GPS is put to sleep with a u-blox command and the last position is kept. The first motion wakes it, and live coordinates resume once there's a fresh fix. The CPU runs at 80 MHz.
- **Edge-case handling:**
  - a 10 m buffer zone and 3-reading confirmation at the fence edge
  - a 20 m minimum radius
  - a "phone out of range" alert (with buzz) in phone mode
  - a GPS-offline alert with automatic restart
  - automatic I2C recovery if the MPU6050 stops responding
- **Event log** in flash (LittleFS), which survives power-offs. It's readable from the serial monitor or over BLE.
- **Monitoring tools:** optional JSON output on the serial port, plus a BLE-to-Node-RED bridge with a live map.

---

## File structure

```
GPS_Tracker/
├── README.md
├── platformio.ini
├── slides.py
├── src/
│   ├── main.cpp            # tracker firmware and feature logic
│   └── geofence.h          # parseFence() and distanceMeters()
├── include/
│   ├── iot_common.h
│   ├── iot_display.h       # OLED helpers
│   └── iot_pins.h          # board pin definitions
├── test/test_main/
│   └── test.cpp            # native geofence unit tests
├── node-red/
│   ├── ble_bridge.py       # Windows/macOS/Linux BLE <-> Node-RED bridge (Python + bleak)
│   ├── tracker_flow.json   # importable Node-RED map and command flow
│   └── reliability.py      # reliability CSV analysis
└── docs/
    ├── architecture-decision-records.md
    ├── test-plan.md
    ├── runbook.md
    └── bill-of-materials.md
```

`src/main.cpp` is organized into numbered sections:

| # | Section | Contents |
|---|---|---|
| 1 | Settings | All pins, timings and thresholds in one place |
| 2–3 | BLE identifiers, shared state | UUIDs and the variables shared between features |
| 4–5 | Helpers, event log | Text/JSON helpers, flash log, serial commands |
| 6–8 | Find mode, buzzer, alerts | Non-blocking buzzer, find-mode timer, alert sending |
| 9–10 | GPS, GPS power | NMEA parsing, status, UBX sleep/wake |
| 11 | Motion | MPU6050 reading, motion detection, I2C recovery |
| 12 | BLE write handlers | Fence, phone position, find mode and LED writes |
| 13–15 | setup(), once-a-second work, loop() | Fence check, connection/offline checks, publishing |

---

## Hardware

| Component | Purpose | Notes |
|---|---|---|
| ESP32 dev board | Main controller, BLE radio | Board with OLED and LED; pins in `iot_display.h` |
| u-blox NEO-6M GPS module | Position | 9600 baud NMEA; slept/woken over its serial line |
| MPU6050 (GY-521) | Motion detection | I2C address 0x68 (0x69 if AD0 is high) |
| Passive buzzer | Alerts, find-by-buzz | Driven with PWM at 400 Hz |
| OLED display (SPI) | Status on the device | Optional; the firmware runs without it |
| Battery, ~3000 mAh | Power | Value used in the power budget |
| *Recommended:* NPN transistor (2N2222) + 1 kΩ resistor, 100 µF + 0.1 µF capacitors | Drive the buzzer and steady the supply | Stops buzzer noise from disrupting the I2C bus |

### Wiring

| From | To (ESP32) |
|---|---|
| GPS TX | GPIO 35 |
| GPS RX | GPIO 33 |
| MPU6050 SDA | GPIO 21 |
| MPU6050 SCL | GPIO 22 |
| Buzzer + | GPIO 27 (preferably through the transistor) |
| Buzzer −, GPS GND, MPU6050 GND | GND |
| GPS VCC, MPU6050 VCC | 3.3 V |

Keep the buzzer wires away from SDA/SCL, and keep the I2C wires short.

---

## Software requirements

**Firmware**

- Arduino IDE 2.x or PlatformIO
- ESP32 board package (Espressif "esp32"), **core 2.x**
- Board: **ESP32 Dev Module**, with a partition scheme that includes a SPIFFS/LittleFS area (the default does)
- Libraries: `BLEDevice`, `Wire` and `LittleFS`, all included with the ESP32 core. Nothing else to install.

**Monitoring (optional)**

- [nRF Connect](https://www.nordicsemi.com/Products/Development-tools/nRF-Connect-for-mobile) (iOS/Android), for testing from a phone
- Node.js + Node-RED, with the palette node `node-red-contrib-web-worldmap`
- Python 3 with `pip install bleak`, for the BLE bridge

---

## Build and deploy the firmware

### Arduino IDE
1. Create a sketch folder named `gps_tracker`. Copy `main.cpp` into it as `gps_tracker.ino`, and put `geofence.h` and `iot_display.h` beside it.
2. Select **Tools → Board → ESP32 Dev Module** and the right **Port**.
3. Click **Upload**.
4. Open **Serial Monitor** at **115200 baud**.

### PlatformIO
1. Put `main.cpp` in `src/` and the two headers in `include/`.
2. Use `board = esp32dev` and `framework = arduino` in `platformio.ini`.
3. Run `pio run -t upload`, then `pio device monitor -b 115200`.

### Check that it booted
The serial monitor should show something like:
```
[0s --:--:--] BOOT
[0s --:--:--] MPU6050 ok
STATUS: OFFLINE
STATUS: NO FIX
STATUS: FIX
```
A first fix outdoors usually takes under a minute. Indoors it may never come.

---

## Configuration

All settings are `#define`s in section 1 of `main.cpp`. The ones you're most likely to change:

| Setting | Default | Meaning |
|---|---|---|
| `STILL_TIMEOUT_MS` | 30000 | Time without motion before the GPS sleeps |
| `MOTION_THRESHOLD_G` | 0.08 | Raise it if the tracker never sleeps; lower it if it misses gentle movement |
| `MIN_FENCE_RADIUS_M` | 20 | Smallest fence radius accepted |
| `FENCE_HYSTERESIS_M` | 10 | Buffer zone at the fence edge |
| `FENCE_CONFIRM_READINGS` | 3 | Readings in a row needed to change inside/outside |
| `OUTSIDE_ALERT_REPEATS` | 3 | How many times the "outside" alert is sent |
| `FIND_TIMEOUT_MS` | 120000 | Find mode switches itself off after this |
| `BUZZER_PIN` / `BUZZER_ACTIVE` / `BUZZER_TONE_HZ` | 27 / false / 400 | Buzzer pin, type and pitch |
| `PHONE_POS_MAX_AGE_MS` | 30000 | Phone mode: how long a phone position stays valid |

---

## BLE interface

Device name: `IoT-T09-GPS`. Service UUID: `71b12873-ad3c-4b5a-ad8a-f7139a8ef342`. Write all values as **text (UTF-8)**.

| Characteristic (UUID ends in) | Access | Value |
|---|---|---|
| `…0001` Latitude | read, notify | decimal degrees, `--` before the first fix |
| `…0002` Longitude | read, notify | decimal degrees |
| `…0003` GPS status | read, notify | e.g. `FIX SATS:7` |
| `…0004` Fence config | read, write | `lat,lon,radius` \| `PHONE,radius` \| `OFF` |
| `…0005` Fence state | read, notify | `INSIDE 12m`, `OUTSIDE 220m`, `NO FIX`, `NO PHONE POS`, `NOT SET` |
| `…0006` Alerts | read, notify | e.g. `ALERT: OUTSIDE FENCE 220m (1/3)` |
| `…0007` Phone position | write | `lat,lon` (phone mode, every few seconds) |
| `…0008` Find-by-buzz | read, write, notify | write `1`/`0`; while on: `ON lat,lon STATUS SATS:n` |
| `…0009` Recent log | read, notify | newest 6 log lines |
| `499306f5-…` LED | read, write | `1`/`0` |

The full UUIDs follow the pattern `83f1000N-8ca4-4c09-bb11-7357ac492601`.

**GPS status values:**
- `FIX`: live position
- `STALE`: last fix older than 3 s
- `LAST`: no fix now, showing the last position
- `NO FIX`: no position since power-up
- `SLEEP`: GPS off on purpose because the tracker isn't moving
- `OFFLINE`: no data from the GPS

The tracker accepts **one BLE connection at a time**: either nRF Connect or the Node-RED bridge.

### Serial monitor commands (115200 baud)
| Command | Does |
|---|---|
| `log` | Prints the full event log from flash |
| `clearlog` | Erases the log |
| `json on` / `json off` | Starts/stops one JSON line per second, plus JSON alerts and log events (for tools) |

---

## Testing

### 1. Basic BLE (nRF Connect)
1. Wait for `FIX` on the OLED or serial monitor. Go outside or near a window.
2. In nRF Connect, connect to `IoT-T09-GPS` and turn on notifications for `…0001`, `…0002`, `…0003`, `…0005` and `…0006`.
3. Latitude and longitude should update every second.

### 2. Geofence (custom mode)
Use your current coordinates as `LAT,LON`. Adding `0.002` to the latitude moves about 220 m.

| Step | Write to `…0004` | Expected |
|---|---|---|
| 1 | `LAT,LON,50` | `INSIDE` a few metres, no alert |
| 2 | `LAT+0.002,LON,50` | After ~3 s: `OUTSIDE ~220m`, 3 alerts `(1/3)…(3/3)`, ~3 s buzz |
| 3 | `LAT+0.002,LON,500` | `INSIDE`, no alert (new fence) |
| 4 | `OFF` | `NOT SET` |
| 5 | `hello`, `91,0,50`, `LAT,LON,10` | Rejected: reading `…0004` still shows the previous fence |

**Walking test:**
1. Outside, set a 30 m fence at your position.
2. Walk out and note the real distance when the alert fires, then walk back.
3. Stand on the edge for a minute to check for repeated alerts.

### 3. Phone mode
1. Write `PHONE,50` to `…0004`. The state shows `NO PHONE POS`.
2. Write your position to `…0007`. The state switches to `INSIDE` or `OUTSIDE`.
3. Stop writing for more than 30 s. It goes back to `NO PHONE POS`.
4. Disconnect for more than 10 s. You should hear a 3 s buzz and see `ALERT: PHONE OUT OF RANGE` in the log.

### 4. Find-by-buzz
1. Turn on notifications for `…0008` and write `1`.
2. You should get a 0.7 s on / 0.3 s off buzz, `FIND` on the OLED, and `ON lat,lon …` every second.
3. Write `0` to stop, or wait 2 minutes for it to stop by itself (it notifies `OFF`).

### 5. Power saving
1. Leave the tracker untouched for 30 s. You should see `GPS OFF (no motion)` and `STATUS: SLEEP`, and the GPS LED should stop blinking.
2. Pick it up. You should see `GPS ON (motion)`, then `STATUS: LAST`, then `STATUS: FIX`.

### 6. GPS offline
1. Unplug the GPS TX wire. After 5 s you'll see `STATUS: OFFLINE`.
2. After a further 10 s you'll get `ALERT: GPS OFFLINE` and one beep. Every 30 s it logs `GPS restart attempt`.
3. Reconnect it and you'll see `GPS BACK ONLINE`.

### 7. Event log
1. Type `log` in the serial monitor. You should see timestamped entries for every fence change, alert, find mode, GPS on/off and BLE connect.
2. Power-cycle the board and type `log` again. The entries should still be there.

---

## Node-RED live map (wireless)

Node-RED can't use the built-in Bluetooth on Windows, so `ble_bridge.py` connects to the tracker and forwards its data to Node-RED on the same computer, over UDP ports 5005 and 5006.

**One-time setup**
1. Install Node.js, then run `npm install -g --unsafe-perm node-red`.
2. Run `pip install bleak`.
3. Start Node-RED (`node-red`) and open http://localhost:1880.
4. Go to **☰ → Manage palette → Install** and install `node-red-contrib-web-worldmap`.
5. Go to **☰ → Import**, choose `node-red/tracker_flow.json`, then click **Import** and **Deploy**.

**Each session**
1. Close nRF Connect, since only one BLE connection is allowed.
2. Run `node-red` in one window and `python node-red/ble_bridge.py` in another.
3. Open http://localhost:1880/worldmap. You'll see the tracker marker, the fence circle, and red markers where the tracker left the fence.
4. Use the inject buttons in the flow:
   - **Find ON/OFF**
   - **Fence here (50 m)**
   - **Fence: edit me** (double-click to change the payload)
   - **Fence: phone mode**
   - **Fence OFF**
5. Alerts, log lines and bridge messages appear in the debug sidebar (the bug icon).

**Wired alternative:** with the tracker on USB, type `json on` and read the serial port with `node-red-node-serialport`. This needs no Python.

For field troubleshooting and recovery procedures, see the [runbook](docs/runbook.md).

Tip: if the map keeps moving, double-click the **Tracker map** node, set **Auto-pan** to false, and redeploy.

---

## Troubleshooting

| Symptom | Likely cause / fix |
|---|---|
| Distance hundreds of metres off | Fence coordinates rounded or mistyped, or a poor GPS fix. Copy all 6 decimals; test outdoors |
| `NO PHONE POS` | Fence is in phone mode and nothing is writing `…0007`. Write a custom fence to leave phone mode |
| Writes are ignored | nRF Connect is sending hex. Switch the write format to **Text/UTF-8** |
| `requestFrom(): i2cWriteReadNonStop returned Error -1` | MPU6050 knocked off the bus, often by buzzer noise. The firmware recovers by itself; add the transistor and capacitors to fix it for good |
| `ledc ... LEDC is not initialized` | Old firmware using `tone()`. Flash the current `main.cpp` |
| No `BOOT` line at startup | The board is running old firmware. Re-upload |
| Bridge keeps reconnecting | Old firmware without `…0009`, or nRF Connect is still connected |
| `localhost refused to connect` | Node-RED isn't running. Start `node-red` and leave its window open |
| GPS never sleeps | `MOTION_THRESHOLD_G` too low for your setup. Raise it to 0.12–0.15 |

---

## Known limitations

- **True ESP32 sleep isn't used.** Light sleep with an active BLE connection isn't practical in the Arduino core, and deep sleep would need the MPU6050 INT pin wired. Measured current will be higher than the 1.1 mA sleep figure in the power budget.
- **The GPS module's power LED still draws a few mA** while the GPS sleeps. A MOSFET switch on the GPS supply would remove this.
- **Default BLE pairing is "Just Works".** Connections are encrypted and characteristic access is protected, but the pairing exchange itself has no passkey; static-passkey mode is available but may not complete on every host.
- **Phone mode needs something to write the phone's position.** nRF Connect can only do this by hand.

## Project documentation

- [Architecture decision records](docs/architecture-decision-records.md)
- [Test plan](docs/test-plan.md)
- [Runbook](docs/runbook.md)
- [Bill of materials](docs/bill-of-materials.md)
