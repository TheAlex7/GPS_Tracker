# GPS Tracker Runbook

## 1. Scope

Operational procedure for building, deploying, monitoring, and recovering the ESP32 GPS tracker and optional Node-RED dashboard.

## 2. Normal Startup

1. Charge or connect the battery.
2. Power the ESP32.
3. Wait for `BOOT` and `MPU6050 ok` in the serial log.
4. Move or place the antenna outdoors; cold GPS acquisition may take up to a minute or longer indoors.
5. Pair a host using the BLE device name `IoT-T09-GPS`.
6. Confirm `FIX` or a defined fallback status (`STALE`, `LAST`, `NO FIX`, `SLEEP`, or `OFFLINE`).

## 3. Firmware Deployment

From the repository root:

```sh
pio run -e esp32dev
pio run -e esp32dev -t upload
pio device monitor -b 115200
```

Requirements:

- ESP32 board package/PlatformIO platform `espressif32@6.9.0`
- Arduino framework
- `huge_app.csv` partition
- Adafruit SSD1306 and GFX libraries

Run unit tests before hardware deployment:

```sh
pio test -e native
```

## 4. Serial Operations

Open serial at 115200 baud.

| Command | Action |
|---|---|
| `log` | Print the flash event log |
| `clearlog` | Erase the flash event log |
| `json on` | Start one JSON location line per second |
| `json off` | Stop JSON output |

Use `CTRL+C` to exit a PlatformIO serial monitor session.

## 5. BLE Operations

The BLE service UUID is `71b12873-ad3c-4b5a-ad8a-f7139a8ef342`. The characteristic prefix is `83f1000x-8ca4-4c09-bb11-7357ac492601`.

| Operation | Text payload |
|---|---|
| Set custom fence | `lat,lon,radius` |
| Set phone-centred fence | `PHONE,radius` |
| Disable fence | `OFF` |
| Update phone position | `lat,lon` |
| Start find mode | `1` |
| Stop find mode | `0` |

With BLE security enabled, pair before reading protected characteristics. Pairing may need to be completed in the host OS; no passkey is required in the default Just Works mode.

## 6. Node-RED Monitoring

Install prerequisites:

```sh
pip install bleak
npm install -g --unsafe-perm node-red
```

Install `node-red-contrib-web-worldmap` in the Node-RED palette.

Start:

```sh
node-red
python node-red/ble_bridge.py
```

Open `http://localhost:1880/worldmap`.

- UDP 5005 receives tracker JSON.
- UDP 5006 receives commands from Node-RED.
- The bridge creates `reliability_<timestamp>.csv` in its working directory.
- Only one BLE connection is expected.

Stop nRF Connect before starting the bridge.

## 7. Health Checks

Verify all of the following:

- Serial reports MPU6050 initialization.
- BLE advertises `IoT-T09-GPS`.
- GPS is outdoors/near a window and reports satellites.
- Fence state is `NOT SET`, `INSIDE`, `OUTSIDE`, or `NO PHONE POS` as configured.
- Bridge is connected and receiving one location message per second.
- Event log contains no unexpected repeated GPS restarts or I2C failures.

## 8. Incident Procedures

### BLE not found or bridge not connecting

1. Stop nRF Connect and other BLE clients.
2. Remove stale host pairing and pair again if necessary.
3. Restart the tracker.
4. Confirm security mode in firmware matches `TRACKER_REQUIRES_PAIRING` in `ble_bridge.py`.
5. Review serial logs for `BLE PAIRED`, disconnections, and dropped unauthenticated links.

### No GPS fix

1. Place the tracker outdoors or near a window.
2. Verify GPS TX is wired to ESP32 RX GPIO 35 and GPS RX to TX GPIO 33.
3. Confirm GPS baud is 9600.
4. If status is `OFFLINE`, inspect wiring and power.
5. Allow a cold-start fix to complete; use demo GPS only for indoor testing.

### GPS remains asleep

1. Verify MPU6050 I2C on SDA 21 and SCL 22.
2. Move the tracker to trigger motion.
3. Enable find mode to force wake.
4. Check for `MPU6050 lost` in the log.
5. Adjust `MOTION_THRESHOLD_G` only after reviewing false motion and still-state behavior.

### I2C or MPU6050 failure

1. Check SDA/SCL continuity and address `0x68` (or `0x69` if AD0 is high).
2. Keep buzzer wiring away from I2C and add the recommended transistor/capacitors if buzzer noise disrupts communication.
3. Firmware retries recovery every 2 s and logs recovery.
4. If failure remains, GPS remains safe and on rather than relying on a missing motion sensor.

### Repeated geofence alerts

1. Confirm the radius is at least 20 m.
2. Check coordinate precision.
3. Wait for three consecutive readings and observe the 10 m hysteresis.
4. Move to an open area to reduce multipath and GPS wandering.
5. Write `OFF` during diagnosis.

### Pairing or encryption failure

1. Remove stale bonds with `clearbonds` over serial.
2. Reboot and retry pairing.
3. For development only, set `BLE_SECURITY 0` and match `TRACKER_REQUIRES_PAIRING = False`.
4. Do not leave unsecured mode enabled for a deployed tracking device.

## 9. Recovery and Maintenance

- Backup event logs before clearing flash:

```text
log
```

- Reboot or reflash after isolating hardware faults.
- Inspect LittleFS log rotation automatically occurs at approximately 64 KB.
- Review reliability CSV gaps with the flash log to distinguish BLE loss, receiver pause, tracker reset, and GPS status changes.
- Inspect battery voltage and measure actual current rather than relying on estimated power budgets.

## 10. Shutdown

1. Stop find mode.
2. Write fence `OFF` if the tracker is not going to be monitored.
3. Disconnect BLE.
4. Disconnect or switch off power.
