# Bill of Materials

## Core Assembly

| Qty | Component | Repository use / specifications | Source | Estimated unit cost |
|---:|---|---|---|---:|
| 1 | ESP32 DevKit V1, ESP32-WROOM-32 | Main controller, BLE GATT server, 80 MHz CPU mode, UART/I2C/SPI/PWM | Course kit or supplier | TBD |
| 1 | u-blox NEO-6M GPS breakout | NMEA GPS input at 9600 baud; UART RX/TX and stop-GNSS mode | External module/supplier | TBD |
| 1 | MPU6050 GY-521 | 6-axis accelerometer/gyroscope at I2C address 0x68 or 0x69 | Course kit or supplier | TBD |
| 1 | SSD1306 OLED, 128x64, SPI | Device status display | Course kit or supplier | TBD |
| 1 | Passive buzzer | 400 Hz PWM alert/find tone on GPIO 27 | Course kit or supplier | TBD |
| 1 | Rechargeable battery, approximately 3000 mAh | Portable power | Project battery/supplier | TBD |
| 1 | USB cable or USB power supply | Firmware upload and development power | Project/supplier | TBD |

## Recommended Buzzer and Supply Parts

| Qty | Component | Purpose |
|---:|---|---|
| 1 | 2N2222 or equivalent NPN transistor | Isolate/drive passive buzzer from GPIO |
| 1 | 1 kOhm resistor | Base resistor for buzzer driver |
| 1 | 100 uF capacitor | Supply decoupling |
| 1 | 0.1 uF ceramic capacitor | High-frequency supply decoupling |

## Wiring and Interconnect

| Qty | Item | Specification |
|---:|---|---|
| 1 set | Breadboard jumper wires | Dupont M-F/M-M/F-F as required |
| 1 | Header/pin set | ESP32 and breakout connections |
| 1 | GPS antenna connection | NEO-6M antenna, active/passive according to breakout |
| 1 | 3.3 V supply bus | Shared GPS and MPU6050 power |
| 1 | Common ground bus | ESP32, GPS, MPU6050, buzzer circuit |

## Pin Connections

| Source | Destination | ESP32 signal |
|---|---|---|
| NEO-6M TX | ESP32 GPIO 35 | GPS RX |
| NEO-6M RX | ESP32 GPIO 33 | GPS TX |
| MPU6050 SDA | ESP32 GPIO 21 | I2C SDA |
| MPU6050 SCL | ESP32 GPIO 22 | I2C SCL |
| OLED | ESP32 GPIO 18/23/5/16/17 | SPI SCK/MOSI/CS/DC/RST |
| Passive buzzer | ESP32 GPIO 27 | PWM |

Do not connect to ESP32 flash pins GPIO 6-11.

## Software and Tooling

| Item | Purpose | Source |
|---|---|---|
| PlatformIO | Firmware build, upload, native tests | `platformio.ini` |
| Espressif32 Platform 6.9.0 | ESP32 Arduino toolchain | PlatformIO |
| Arduino framework | ESP32 firmware runtime | PlatformIO dependency |
| Adafruit SSD1306 2.5.13+ | OLED driver | PlatformIO dependency |
| Adafruit GFX | OLED graphics primitives | PlatformIO dependency |
| Python 3 | BLE bridge and reliability analysis | Host PC |
| `bleak` | BLE GATT bridge | Python package |
| Node-RED | Map, commands, and monitoring dashboard | Host PC |
| `node-red-contrib-web-worldmap` | Node-RED map UI | Node-RED palette |
| Unity test framework | Native C++ geofence tests | PlatformIO |

## Optional Monitoring and Test Equipment

| Qty | Item | Use |
|---:|---|---|
| 1 | BLE-enabled PC | BLE bridge and Node-RED |
| 1 | BLE-capable phone | nRF Connect or field pairing |
| 1 | USB serial adapter/cable | Serial development and logging |
| 1 | USB power meter or INA219 | Measure active/sleep current |
| 1 | Bench power supply | Hardware fault isolation |

## Procurement Notes

- Confirm OLED is SPI and not I2C before procurement.
- Confirm passive buzzer behavior; the firmware default is `BUZZER_ACTIVE false`.
- Confirm ESP32 DevKit voltage and pin labels before assembly.
- Use an antenna and enclosure suitable for outdoor GPS use.
- Fill actual supplier, part number, and unit cost fields before purchasing or submitting the bill of materials.
