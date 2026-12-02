/*
 * =====================================================================================
 *  GPS Tracker firmware  -  CS244P Group 9
 *  ESP32 + GT-U7 GPS (NEO-6M compatible) + MPU6050 accelerometer + passive buzzer, talking BLE
 * =====================================================================================
 *
 * WHAT IT DOES
 *   - Reads the GPS and sends position + status to a phone over BLE once a second.
 *   - Geofence: a fixed point, or the phone's own position, plus a radius. Leaving it
 *     sends an alert 3 times and buzzes ~3 s; coming back sends "BACK INSIDE".
 *   - Find-by-buzz: the phone switches it on; the tracker buzzes and sends its position
 *     until switched off (or for at most 2 minutes).
 *   - Power saving: the MPU6050 watches for motion. After 30 s without motion the GPS is
 *     put to sleep and the last position is kept; the first motion wakes it. While moving,
 *     the GPS naps 10 s between fixes (longer while it can't get a fix).
 *   - Edge cases: buffer zone and 3-reading confirmation at the fence edge, minimum
 *     radius, "phone out of range" alert in phone mode, GPS-offline alert and restart,
 *     MPU6050 I2C bus recovery.
 *   - Event log in flash (LittleFS), readable over serial or BLE, and optional JSON lines
 *     on the serial port for tools like Node-RED.
 *
 * WIRING
 *   GPS TX -> GPIO35, GPS RX <- GPIO33       MPU6050 SDA -> GPIO21, SCL -> GPIO22
 *   Buzzer -> GPIO27                         Board LED: see iot_pins.h
 *
 * BLE CHARACTERISTICS  (service 71b12873-ad3c-4b5a-ad8a-f7139a8ef342; write values as text)
 *   UUID ends in  Access        Value
 *   ...0001       read/notify   latitude in decimal degrees ("--" before the first fix)
 *   ...0002       read/notify   longitude
 *   ...0003       read/notify   GPS status + satellites, e.g. "FIX SATS:7"
 *   ...0004       read/write/   fence: "lat,lon,radius" | "PHONE,radius" | "OFF"; notifies the
 *                 notify          fence in use after each change
 *   ...0005       read/notify   fence state: "INSIDE 12m", "OUTSIDE 220m", "NO FIX", ...
 *   ...0006       read/notify   alerts, e.g. "ALERT: OUTSIDE FENCE 220m (1/3)"
 *   ...0007       write         the phone's own position "lat,lon" (phone mode)
 *   ...0008       read/write/   find mode: write 1/0. While on, notifies every second:
 *                 notify          "ON 33.640512,-117.844301 FIX SATS:7"
 *   ...0009       read/notify   the newest log lines
 *   ...000a       read/notify   "seq,uptime_s": +1 every second, for counting missed messages
 *   ...000b       read/write/   JSON in the progress report's format. Notifies {"type":"loc",...}
 *                 notify          every second and {"type":"alert",...} on each alert; accepts
 *                                 {"type":"fence","lat":..,"lon":..,"rad":..} and
 *                                 {"type":"alert","search":true|false}
 *   499306f5-...  read/write    board LED: write 1/0
 *
 * SECURITY
 *   BLE_SECURITY 1 (default): every characteristic needs an encrypted, paired connection
 *   (Secure Connections with bonding, "Just Works": no passkey). BLE_SECURITY 2 adds a passkey
 *   (BLE_PASSKEY = 123456). Either way, a device that hasn't paired within 30 s is dropped.
 *   Pair the laptop in Windows Bluetooth settings before running ble_bridge.py. Serial command
 *   "clearbonds" forgets all paired devices. BLE_SECURITY 0 turns all of this off.
 *
 * GPS STATUS VALUES
 *   FIX      live position                 STALE    last fix is more than 3 s old
 *   LAST     no fix now; last position     NO FIX   no position since power-up
 *   SLEEP    GPS off on purpose (still)    OFFLINE  no data from the GPS module
 *   NAP      GPS off between fixes while moving
 *
 * SERIAL MONITOR (115200 baud) COMMANDS:  log | clearlog | json on | json off | gpsraw on | gpsraw off | sim lat,lon | sim off |
 *                                        clearbonds
 *
 * HOW THE CODE RUNS
 *   loop() rests 10 ms, then does quick jobs on every pass (buzzer timing, motion, GPS
 *   power, reading GPS bytes, serial commands) and, once a second, works out the status
 *   and fence and publishes everything. BLE write callbacks run in a separate BLE task; the values
 *   they share with loop() are guarded by portMUX critical sections. Only loop() and
 *   setup() write to the log or send notifications.
 */

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLE2902.h>
#include <BLESecurity.h>
#include <Wire.h>
#include <LittleFS.h>
#include <esp_system.h>   // esp_reset_reason()
#include "iot_pins.h"      // board pins (IoTPins)
#include "geofence.h"     // parseFence(), distanceMeters()

// =====================================================================================
//  1. SETTINGS  -  everything you might want to tune is here
// =====================================================================================

// ---- Pins ----
// IoTPins names the GPS pins after the GPS side, so the ESP32 receives on GPS_TX and sends on GPS_RX.
#define GPS_RX_PIN IoTPins::GPS_TX  // ESP32 receives on this pin (wired to GPS TX)
#define GPS_TX_PIN IoTPins::GPS_RX  // ESP32 sends on this pin (wired to GPS RX)
#define GPS_BAUD 9600
#define MPU_SDA 21
#define MPU_SCL 22
#define BUZZER_PIN 27

// ---- GPS ----
#define GPS_OFFLINE_MS 5000      // no bytes from the GPS this long = OFFLINE
#define GPS_STALE_MS 3000        // last fix older than this = STALE
#define GPS_OFFLINE_ALERT_MS 10000  // OFFLINE this long (while it should be on) = alert
#define GPS_RESTART_MS 30000     // while OFFLINE, restart the GPS serial port this often

// ---- Demo: simulated GPS position (for indoors, where the GPS cannot get a fix) ----
// 1 = start with the fake position below; 0 = real GPS. Either way it can be switched at run time:
//   serial "sim 33.6405,-117.8443" / "sim off", Node-RED "sim lat,lon" / "sim off",
//   or BLE JSON {"type":"sim","lat":..,"lon":..} / {"type":"sim","off":true}.
// While on, the real GPS is ignored and status shows FIX. Every change is logged as "SIM GPS ...".
#define DEMO_FAKE_GPS 0
#define DEMO_LAT 33.6405
#define DEMO_LON -117.8443

// ---- Motion / power saving ----
#define MPU_ADDR 0x68            // 0x69 if the MPU6050 board's AD0 pin is pulled high
#define MOTION_SAMPLE_MS 100     // read the accelerometer 10 times a second
#define MOTION_THRESHOLD_G 0.08  // change from the resting reading that counts as motion
#define STILL_TIMEOUT_MS 30000   // GPS sleeps after this long without motion
#define GPS_NAP_MS 10000         // moving: the GPS naps this long between fixes
#define GPS_NAP_MAX_MS 60000     // longest nap after repeated failed searches (e.g. indoors)
#define GPS_SETTLE_FIXES 2       // fixes after each wake before one is trusted (the first are less accurate)
#define GPS_MAX_SEARCH_MS 30000  // no usable fix this long: nap anyway. Keep >= ~30 s: with expired
                                 //   satellite data the GPS needs about that long to fix at all
#define GPS_SLEEP_METHOD 2       // 2 = stop GNSS: the module stays awake and always wakes again.
                                 // 1 = backup mode: lowest current, but a NEO-6M may then only
                                 //     wake on a reset or power cycle, not on serial data
#define MPU_FAILS_BEFORE_RESET 5 // failed reads in a row before the sensor counts as lost
#define MPU_RETRY_MS 2000        // while lost, try to recover it this often
#define CPU_MHZ 80               // lowest clock that still runs BLE
#define LOOP_REST_MS 10          // idle time per loop() pass: the CPU idles instead of spinning.
                                 //   Keep it short: the GPS sends ~1 byte/ms into a 256-byte buffer

// ---- BLE security ----
#define BLE_SECURITY 1            // 1 = encrypted, pairing without a passkey ("Just Works"); nothing
                                  //     protects the pairing moment itself
                                  // 0 = no pairing or encryption (anyone can connect); set
                                  //     ble_bridge.py's TRACKER_REQUIRES_PAIRING = False to match
                                  // 2 = pairing with passkey BLE_PASSKEY (iOS pairs; Windows' pairing
                                  //     screen could not complete it with this ESP32)
#define BLE_PASSKEY 123456        // 6-digit code a phone must enter to pair
#define UNPAIRED_TIMEOUT_MS 30000 // a connection that hasn't paired by then is dropped

// ---- Geofence ----
#define MIN_FENCE_RADIUS_M 20      // GPS wanders 3-10 m; smaller fences give false alerts
                                   // Upper bound is MAX_FENCE_RADIUS_M in geofence.h (1000 m)
#define FENCE_HYSTERESIS_M 10      // once outside, must be this far back inside to count
#define FENCE_CONFIRM_READINGS 3   // readings in a row (1 per second) before the side changes
#define OUTSIDE_ALERT_REPEATS 3    // the "outside" alert is sent this many times, 1 s apart
#define PHONE_POS_MAX_AGE_MS 30000 // phone mode: phone position older than this is ignored
#define PHONE_LOST_GRACE_MS 10000  // phone mode: disconnected this long = phone out of range

// ---- Find-by-buzz ----
#define FIND_TIMEOUT_MS 120000   // find mode switches itself off after 2 minutes
#define FIND_ON_MS 700           // buzz pattern while finding: 0.7 s on, 0.3 s off
#define FIND_OFF_MS 300

// ---- Buzzer ----
#define BUZZER_ACTIVE false      // true: active buzzer (sounds on HIGH); false: passive (needs a tone)
#define BUZZER_TONE_HZ 400       // passive only: low = harsh buzz, ~2700 = clean beep
#define BUZZER_LEDC_CHANNEL 4    // PWM channel, only used on ESP32 Arduino core 2.x
#define BEEP_ON_MS 1000          // each queued beep sounds this long...
#define BEEP_OFF_MS 0            // ...with this gap; 0 = back-to-back beeps join into one buzz

// ---- Event log ----
#define LOG_PATH "/log.txt"
#define LOG_OLD_PATH "/log_old.txt"  // the log moves here when it reaches LOG_MAX_BYTES
#define LOG_MAX_BYTES 65536
#define LOG_RECENT_LINES 6           // newest lines readable over BLE
#define HEARTBEAT_LOG_MS 600000      // a HEARTBEAT line goes in the log every 10 minutes

// =====================================================================================
//  2. BLE IDENTIFIERS
// =====================================================================================

#define DEVICE_NAME "IoT-T09-GPS"
#define SERVICE_UUID "71b12873-ad3c-4b5a-ad8a-f7139a8ef342"
#define LED_UUID "499306f5-0f14-4d5d-9d31-bdd52c597914"
#define LAT_UUID "83f10001-8ca4-4c09-bb11-7357ac492601"
#define LON_UUID "83f10002-8ca4-4c09-bb11-7357ac492601"
#define STATUS_UUID "83f10003-8ca4-4c09-bb11-7357ac492601"
#define FENCE_CONFIG_UUID "83f10004-8ca4-4c09-bb11-7357ac492601"
#define FENCE_STATE_UUID "83f10005-8ca4-4c09-bb11-7357ac492601"
#define ALERT_UUID "83f10006-8ca4-4c09-bb11-7357ac492601"
#define PHONE_POS_UUID "83f10007-8ca4-4c09-bb11-7357ac492601"
#define FIND_UUID "83f10008-8ca4-4c09-bb11-7357ac492601"
#define LOG_UUID "83f10009-8ca4-4c09-bb11-7357ac492601"
#define SEQ_UUID "83f1000a-8ca4-4c09-bb11-7357ac492601"
#define JSON_UUID "83f1000b-8ca4-4c09-bb11-7357ac492601"

// =====================================================================================
//  3. SHARED STATE
// =====================================================================================

// ---- BLE ----
BLECharacteristic *ledChar, *latChar, *lonChar, *statusChar, *fenceChar, *fenceStateChar,
                  *alertChar, *phonePosChar, *findChar;
BLECharacteristic* logChar = nullptr;  // null until BLE is set up (the log starts earlier)
BLECharacteristic* seqChar;
BLECharacteristic* jsonChar;            // JSON messages in the progress report's format
uint32_t messageSeq = 0;               // +1 every second; lets a receiver count missed messages
volatile bool bleConnected = false;    // set by the BLE task
BLEServer* bleServer = nullptr;
volatile bool bleAuthenticated = false;  // the connected device has paired (set by the BLE task)
volatile uint16_t bleConnId = 0;         // ID of the current connection, to drop it if it doesn't pair
volatile uint32_t bleConnectedAt = 0;

// ---- GPS ----
HardwareSerial gpsSerial(2);
String gpsLine;                        // the NMEA sentence being received
bool gotByte = false;                  // any byte from the GPS since power-up
bool haveFix = false;                  // the latest sentence had a valid fix
bool havePosition = false;             // we have had a position at least once
double latitude = 0, longitude = 0;    // last valid position, decimal degrees
int satellites = -1;                   // -1 = not known yet
String gpsTime = "--:--:--";           // UTC time from the last GPS sentence
uint32_t lastByte = 0, lastFix = 0, lastWakeSend = 0;
uint32_t gpsSleptAt = 0, bytesWhileAsleep = 0;  // to check the GPS really went to sleep
bool gpsSleepWarned = false;

// ---- GPS power ----
// ON:    awake and sending sentences.
// NAP:   moving: off between fixes for gpsNapMs, then switched on again.
// SLEEP: not moving: off until the device moves again.
enum GpsPower { GPS_ON, GPS_NAP, GPS_SLEEP };
GpsPower gpsPower = GPS_ON;
bool gpsHeard = false;                 // the GPS has sent something since it was last switched on
uint32_t gpsOnAt = 0;                  // millis() when it was last switched on
uint32_t gpsSearchStart = 0;           // last switch-on or last used fix, whichever is later
uint32_t gpsNapMs = GPS_NAP_MS;        // length of the current nap
int gpsFailedSearches = 0;             // failed searches in a row; each one doubles the next nap
String lastFixUtc;                     // UTC time of the last counted fix
int fixesSinceOn = 0;                  // distinct fixes since the GPS was last switched on
int usedFixesSinceOn = 0;              // trusted fixes the once-a-second update has used since then

// ---- Motion (MPU6050) ----
bool mpuOk = false, mpuBaseSet = false;
float mpuBaseX = 0, mpuBaseY = 0, mpuBaseZ = 0;   // slowly-updated resting reading
uint32_t lastMotion = 0, lastMotionSample = 0, lastMpuRetry = 0;
int mpuFailures = 0;

// ---- Geofence (written by the BLE task, read by loop(); guarded by fenceMux) ----
enum FenceMode { FENCE_OFF, FENCE_CUSTOM, FENCE_PHONE };
portMUX_TYPE fenceMux = portMUX_INITIALIZER_UNLOCKED;
FenceMode fenceMode = FENCE_OFF;
double fenceLat = 0, fenceLon = 0, fenceRadius = 0;  // custom centre (degrees), radius (m)
double phoneLat = 0, phoneLon = 0;                   // latest phone position
bool phonePosSet = false;
uint32_t phonePosTime = 0;                           // millis() of the last phone write
uint32_t fenceVersion = 0;                           // +1 on every fence change

// ---- Geofence crossing (loop() only) ----
enum FenceSide { SIDE_UNKNOWN, SIDE_INSIDE, SIDE_OUTSIDE };
FenceSide fenceSide = SIDE_UNKNOWN;    // confirmed side of the fence
int fencePending = 0;                  // readings in a row that disagree with fenceSide
bool fenceConfirming = false;          // a crossing is waiting for more readings: the GPS stays on
int alertRepeatsLeft = 0;              // "outside" alerts still to send
uint32_t fenceSeenVersion = 0;         // last fence version loop() has acted on

// ---- Find mode (written by the BLE task, read by loop(); guarded by findMux) ----
portMUX_TYPE findMux = portMUX_INITIALIZER_UNLOCKED;

// Simulated GPS (demo). Set by serial/BLE, applied by loop() in updateSim().
portMUX_TYPE simMux = portMUX_INITIALIZER_UNLOCKED;
bool simRequestOn = DEMO_FAKE_GPS;
double simRequestLat = DEMO_LAT, simRequestLon = DEMO_LON;
bool simGps = false;                   // loop()'s copy: true while the fake position is used
double simLat = 0, simLon = 0;
bool findMode = false;
uint32_t findStart = 0;
bool findShown = false;                // last state reported (loop() only)

// ---- Buzzer ----
int beepsLeft = 0;                     // queued beeps
bool beepOn = false, buzzerOn = false, wasFinding = false;
uint32_t beepChange = 0;

// ---- Log / outputs ----
bool logOk = false;                    // LittleFS mounted
bool jsonOut = false;                  // "json on" / "json off"
bool gpsRaw = false;                   // "gpsraw on" / "gpsraw off": print every GPS sentence
String recentLog[LOG_RECENT_LINES];
int recentNext = 0, recentCount = 0;
uint32_t lastUpdate = 0;               // last once-a-second update

// =====================================================================================
//  4. SMALL HELPERS
// =====================================================================================

// Text as a JSON string literal, with quotes and backslashes escaped.
String jsonString(const String& text) {
  String out = "\"";
  for (unsigned int i = 0; i < text.length(); i++) {
    char c = text[i];
    if (c == '"' || c == '\\') out += '\\';
    if (c >= 32) out += c;
  }
  return out + "\"";
}

String jsonNumberOrNull(bool valid, double value, int decimals) {
  return valid ? String(value, decimals) : String("null");
}

// Finds "key": in a small, flat JSON object and copies its value (a number, true/false, or a
// string without its quotes) into out. False if the key isn't there.
bool jsonField(const char* json, const char* key, char* out, size_t size) {
  char pattern[24];
  snprintf(pattern, sizeof(pattern), "\"%s\"", key);
  const char* p = strstr(json, pattern);
  if (!p) return false;
  p += strlen(pattern);
  while (*p == ' ') p++;
  if (*p != ':') return false;
  p++;
  while (*p == ' ') p++;
  bool quoted = *p == '"';
  if (quoted) p++;
  size_t n = 0;
  while (*p && n + 1 < size) {
    if (quoted ? *p == '"' : (*p == ',' || *p == '}' || *p == ' ')) break;
    out[n++] = *p++;
  }
  out[n] = '\0';
  return n > 0;
}

// Accepts "1"/"ON" or "0"/"OFF" as text, or a single byte 1/0. False if it is neither.
bool parseOnOff(const std::string& value, bool& on) {
  if (value == "1" || value == "ON" || (value.size() == 1 && value[0] == 1)) { on = true; return true; }
  if (value == "0" || value == "OFF" || (value.size() == 1 && value[0] == 0)) { on = false; return true; }
  return false;
}

// Copies a BLE write into a NUL-terminated buffer. False if it does not fit.
bool bleText(BLECharacteristic* c, char* out, size_t size) {
  size_t len = c->getLength();
  if (len >= size) return false;
  memcpy(out, c->getData(), len);
  out[len] = '\0';
  return true;
}

// "lat,lon" in decimal degrees, e.g. "33.6405,-117.8443".
bool parsePoint(const char* text, double& lat, double& lon) {
  char* end;
  lat = strtod(text, &end);
  if (end == text || *end != ',') return false;
  const char* rest = end + 1;
  lon = strtod(rest, &end);
  if (end == rest || *end != '\0') return false;
  return isfinite(lat) && isfinite(lon) && fabs(lat) <= 90 && fabs(lon) <= 180;
}

// Adds a human-readable label (descriptor 0x2901) that BLE apps like nRF Connect show.
void addLabel(BLECharacteristic* c, const char* label) {
  BLEDescriptor* d = new BLEDescriptor(BLEUUID((uint16_t)0x2901));
  d->setValue(label);
  c->addDescriptor(d);
}

// =====================================================================================
//  5. EVENT LOG  -  serial monitor + flash file + "Recent log" characteristic
// =====================================================================================

// Records one event. Call only from setup()/loop(), never from a BLE callback.
void logEvent(const String& message) {
  String line = "[" + String(millis() / 1000) + "s " + gpsTime + "] " + message;
  Serial.println(line);
  if (jsonOut)
    Serial.println("{\"type\":\"log\",\"msg\":" + jsonString(message) + ",\"uptime\":" +
                   String(millis() / 1000) + ",\"t\":" + jsonString(gpsTime) + "}");

  // Append to the file in flash; when it gets too big, keep it as the "old" file.
  if (logOk) {
    File f = LittleFS.open(LOG_PATH, FILE_APPEND);
    if (f && f.size() > LOG_MAX_BYTES) {
      f.close();
      LittleFS.remove(LOG_OLD_PATH);
      LittleFS.rename(LOG_PATH, LOG_OLD_PATH);
      f = LittleFS.open(LOG_PATH, FILE_APPEND);
    }
    if (f) {
      f.println(line);
      f.close();
    }
  }

  // Keep the newest lines in a ring buffer and publish them, oldest first.
  recentLog[recentNext] = line;
  recentNext = (recentNext + 1) % LOG_RECENT_LINES;
  if (recentCount < LOG_RECENT_LINES) recentCount++;
  if (logChar) {
    String all = "";
    for (int i = 0; i < recentCount; i++)
      all += recentLog[(recentNext - recentCount + i + LOG_RECENT_LINES) % LOG_RECENT_LINES] + "\n";
    if (all.length() > 500) all = all.substring(all.length() - 500);  // BLE values max 512 bytes
    logChar->setValue(all.c_str());
    if (bleConnected) logChar->notify();
  }
}

void printLogFile(const char* path) {
  File f = LittleFS.open(path, FILE_READ);
  if (!f) return;
  while (f.available()) Serial.write(f.read());
  f.close();
}

// Asks loop() to start (with this position) or stop the simulated GPS. Safe from the BLE task.
void setSimGps(bool on, double lat, double lon) {
  portENTER_CRITICAL(&simMux);
  simRequestOn = on;
  if (on) { simRequestLat = lat; simRequestLon = lon; }
  portEXIT_CRITICAL(&simMux);
}

// Commands typed into the serial monitor: log, clearlog, json on/off, gpsraw on/off.
void handleSerialCommands() {
  static String command;
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') {
      if (command.length() < 40) command += c;
      continue;
    }
    if (command == "log") {
      Serial.println("----- LOG START -----");
      printLogFile(LOG_OLD_PATH);
      printLogFile(LOG_PATH);
      Serial.println("----- LOG END -----");
    } else if (command == "clearlog") {
      LittleFS.remove(LOG_OLD_PATH);
      LittleFS.remove(LOG_PATH);
      Serial.println("Log cleared");
    } else if (command == "gpsraw on") {
      gpsRaw = true;
      Serial.println("Raw GPS output on (OK = sentence accepted, BAD = failed its checksum)");
    } else if (command == "gpsraw off") {
      gpsRaw = false;
      Serial.println("Raw GPS output off");
    } else if (command == "clearbonds") {
      // Forget every paired phone/laptop (bonds survive re-uploading the firmware).
      int count = esp_ble_get_bond_device_num();
      if (count > 0) {
        esp_ble_bond_dev_t* list = (esp_ble_bond_dev_t*)malloc(sizeof(esp_ble_bond_dev_t) * count);
        if (list && esp_ble_get_bond_device_list(&count, list) == ESP_OK)
          for (int i = 0; i < count; i++) esp_ble_remove_bond_device(list[i].bd_addr);
        free(list);
      }
      Serial.println("Removed " + String(count) + " paired device(s). Also remove the tracker on the phone/laptop.");
    } else if (command.startsWith("sim ")) {
      double lat, lon;
      String argument = command.substring(4);
      if (argument == "off") setSimGps(false, 0, 0);
      else if (parsePoint(argument.c_str(), lat, lon)) setSimGps(true, lat, lon);
      else Serial.println("Use: sim 33.6405,-117.8443  or  sim off");
    } else if (command == "json on") {
      jsonOut = true;
      Serial.println("JSON output on");
    } else if (command == "json off") {
      jsonOut = false;
      Serial.println("JSON output off");
    }
    command = "";
  }
}

// =====================================================================================
//  6. FIND MODE
// =====================================================================================

// True while find mode is on (and when it started); switches it off after FIND_TIMEOUT_MS.
bool findActive(uint32_t& started) {
  portENTER_CRITICAL(&findMux);
  bool on = findMode;
  started = findStart;
  if (on && uint32_t(millis() - started) > FIND_TIMEOUT_MS) {
    findMode = false;
    on = false;
  }
  portEXIT_CRITICAL(&findMux);
  return on;
}

bool findActive() {
  uint32_t started;
  return findActive(started);
}

// =====================================================================================
//  7. BUZZER  -  non-blocking: startBeeps() queues, updateBuzzer() plays
// =====================================================================================

// The passive buzzer is driven by the ESP32's LEDC (PWM) hardware, set up once here.
// (tone()/noTone() switched on and off quickly logs "LEDC is not initialized" errors.)
void buzzerBegin() {
  if (BUZZER_ACTIVE) {
    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW);
    return;
  }
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(BUZZER_PIN, BUZZER_TONE_HZ, 10);
  ledcWrite(BUZZER_PIN, 0);
#else
  ledcSetup(BUZZER_LEDC_CHANNEL, BUZZER_TONE_HZ, 10);
  ledcAttachPin(BUZZER_PIN, BUZZER_LEDC_CHANNEL);
  ledcWrite(BUZZER_LEDC_CHANNEL, 0);
#endif
}

// Switches the sound on or off (only touches the hardware when it changes).
void buzzerSet(bool on) {
  if (on == buzzerOn) return;
  buzzerOn = on;
  if (BUZZER_ACTIVE) {
    digitalWrite(BUZZER_PIN, on ? HIGH : LOW);
    return;
  }
  // A frequency of 0 silences the output.
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWriteTone(BUZZER_PIN, on ? BUZZER_TONE_HZ : 0);
#else
  ledcWriteTone(BUZZER_LEDC_CHANNEL, on ? BUZZER_TONE_HZ : 0);
#endif
}

void startBeeps(int count) {
  beepsLeft += count;
}

void updateBuzzer(uint32_t now) {
  // Find mode takes over the buzzer with its own repeating pattern.
  uint32_t started;
  if (findActive(started)) {
    buzzerSet(uint32_t(now - started) % (FIND_ON_MS + FIND_OFF_MS) < FIND_ON_MS);
    beepsLeft = 0;  // drop queued beeps while finding (the alerts themselves still go out)
    beepOn = false;
    wasFinding = true;
    return;
  }
  if (wasFinding) {
    wasFinding = false;
    buzzerSet(false);
    beepChange = now;
  }

  // Play queued beeps: BEEP_ON_MS on, BEEP_OFF_MS off.
  if (beepOn) {
    if (uint32_t(now - beepChange) < BEEP_ON_MS) return;
    beepsLeft--;
    beepChange = now;
    if (beepsLeft > 0 && BEEP_OFF_MS == 0) return;  // next beep follows with no gap: stay on
    buzzerSet(false);
    beepOn = false;
  } else if (beepsLeft > 0 && uint32_t(now - beepChange) >= BEEP_OFF_MS) {
    buzzerSet(true);
    beepOn = true;
    beepChange = now;
  }
}

// GPS time as the progress report writes it ("18:38:05"), or null before the first time fix.
String reportTime() {
  return gpsTime[0] == '-' ? String("null") : jsonString(gpsTime.substring(0, 8));
}

// =====================================================================================
//  8. ALERTS
// =====================================================================================

// Sends an alert on the Alerts characteristic, logs it, and prints it as JSON if enabled.
// event is a short code for programs: exit, enter, phone_lost, phone_back, gps_offline, gps_online.
void sendAlert(const String& alert, const char* event) {
  logEvent(alert);
  alertChar->setValue(alert.c_str());
  if (bleConnected) alertChar->notify();
  // Progress report format: {"type":"alert","event":"exit","lat":..,"lon":..,"t":"hh:mm:ss"}
  String reportAlert = "{\"type\":\"alert\",\"event\":" + jsonString(event) +
                       ",\"lat\":" + jsonNumberOrNull(havePosition, latitude, 5) +
                       ",\"lon\":" + jsonNumberOrNull(havePosition, longitude, 5) +
                       ",\"t\":" + reportTime() + "}";
  jsonChar->setValue(reportAlert.c_str());
  if (bleConnected) jsonChar->notify();
  if (jsonOut)
    Serial.println("{\"type\":\"alert\",\"event\":" + jsonString(event) + ",\"msg\":" + jsonString(alert) +
                   ",\"lat\":" + jsonNumberOrNull(havePosition, latitude, 6) +
                   ",\"lon\":" + jsonNumberOrNull(havePosition, longitude, 6) +
                   ",\"t\":" + jsonString(gpsTime) + "}");
}

// =====================================================================================
//  9. GPS  -  reading NMEA sentences ($GPGGA / $GPRMC)
// =====================================================================================

// Field 0 is the sentence name; fields after it are separated by commas.
String gpsField(const String& text, int wanted) {
  int field = 0, start = 0;
  for (unsigned int i = 0; i <= text.length(); i++) {
    if (i == text.length() || text[i] == ',' || text[i] == '*') {
      if (field == wanted) return text.substring(start, i);
      if (i == text.length() || text[i] == '*') break;
      field++;
      start = i + 1;
    }
  }
  return "";
}

// Digits with at most one decimal point.
bool gpsNumber(const String& text) {
  bool digit = false, dot = false;
  for (unsigned int i = 0; i < text.length(); i++) {
    if (text[i] >= '0' && text[i] <= '9') digit = true;
    else if (text[i] == '.' && !dot) dot = true;
    else return false;
  }
  return digit;
}

int hexDigit(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// "$...*hh": the XOR of everything between $ and * must equal hh.
bool goodChecksum(const String& text) {
  int star = text.indexOf('*');
  if (text.length() == 0 || text[0] != '$' || star < 1 || star + 3 != (int)text.length()) return false;
  int high = hexDigit(text[star + 1]), low = hexDigit(text[star + 2]);
  if (high < 0 || low < 0) return false;
  int checksum = 0;
  for (int i = 1; i < star; i++) checksum ^= text[i];
  return checksum == high * 16 + low;
}

// NMEA ddmm.mmmm + N/S/E/W -> signed decimal degrees. -999 means invalid.
double gpsDegrees(const String& text, const String& direction, bool isLatitude) {
  if (!gpsNumber(text)) return -999;
  double raw = atof(text.c_str());
  if (!isfinite(raw) || raw > 18060) return -999;
  int degrees = raw / 100;
  double minutes = raw - degrees * 100;
  double result = degrees + minutes / 60;
  if (minutes >= 60 || result > (isLatitude ? 90 : 180)) return -999;
  if (isLatitude && direction != "N" && direction != "S") return -999;
  if (!isLatitude && direction != "E" && direction != "W") return -999;
  if (direction == "S" || direction == "W") result = -result;
  return result;
}

// Updates the GPS state from one complete sentence; anything malformed is ignored.
void parseGps(const String& text, uint32_t now) {
  if (!goodChecksum(text)) return;
  String type = gpsField(text, 0);
  if (type.length() != 6) return;
  bool isGga = type.substring(3) == "GGA";
  if (!isGga && type.substring(3) != "RMC") return;
  int commas = 0;
  for (unsigned int i = 0; i < text.length(); i++)
    if (text[i] == ',') commas++;
  if (commas < 9) return;

  String utc = gpsField(text, 1);  // hhmmss.ss in both sentence types
  if (utc.length() >= 6 && gpsNumber(utc))
    gpsTime = utc.substring(0, 2) + ":" + utc.substring(2, 4) + ":" + utc.substring(4, 6) + "Z";

  if (simGps) return;  // demo: the simulated position wins over the real GPS

  int newSatellites = satellites;
  bool validFix;
  if (isGga) {
    String quality = gpsField(text, 6), count = gpsField(text, 7);
    if (quality.length() != 1 || quality[0] < '0' || quality[0] > '8' ||
        !gpsNumber(count) || count.indexOf('.') >= 0 || count.length() > 2) return;
    validFix = quality != "0";
    newSatellites = count.toInt();
  } else {
    String flag = gpsField(text, 2);
    if (flag != "A" && flag != "V") return;
    validFix = flag == "A";
  }
  if (!validFix) {
    satellites = newSatellites;
    haveFix = false;
    return;
  }

  int firstCoordinate = isGga ? 2 : 3;
  double lat = gpsDegrees(gpsField(text, firstCoordinate), gpsField(text, firstCoordinate + 1), true);
  double lon = gpsDegrees(gpsField(text, firstCoordinate + 2), gpsField(text, firstCoordinate + 3), false);
  if (lat == -999 || lon == -999) return;
  latitude = lat;
  longitude = lon;
  satellites = newSatellites;
  haveFix = true;
  havePosition = true;
  lastFix = now;
  if (utc != lastFixUtc) {  // GGA and RMC both report each fix; count it once
    lastFixUtc = utc;
    fixesSinceOn++;
  }
}

// Collects GPS bytes into sentences and parses each complete one.
void readGps() {
  while (gpsSerial.available() > 0) {
    char c = gpsSerial.read();
    if (gpsPower != GPS_ON) {
      // Ignore it, but count anything sent well after the sleep command: a sleeping GPS is silent.
      if (uint32_t(millis() - gpsSleptAt) > 2000) bytesWhileAsleep++;
      continue;
    }
    gotByte = true;
    gpsHeard = true;
    lastByte = millis();
    if (c == '$') {
      gpsLine = "$";
    } else if (c == '\n') {
      if (gpsLine != "") {
        if (gpsRaw) Serial.println(String(goodChecksum(gpsLine) ? "GPS OK  " : "GPS BAD ") + gpsLine);
        parseGps(gpsLine, lastByte);
      }
      gpsLine = "";
    } else if (c != '\r' && gpsLine != "") {
      if (gpsLine.length() >= 120) gpsLine = "";  // too long to be real: drop it
      else gpsLine += c;
    }
  }
}

String gpsStatus(uint32_t now) {
  if (simGps) return "FIX";  // demo position (see DEMO_FAKE_GPS)
  if (!gpsPowered) return "SLEEP";
  if (!gotByte || uint32_t(now - lastByte) > GPS_OFFLINE_MS) return "OFFLINE";
  if (!haveFix) return havePosition ? "LAST" : "NO FIX";
  if (uint32_t(now - lastFix) > GPS_STALE_MS) return "STALE";
  return "FIX";
}

// =====================================================================================
// 10. GPS POWER  -  NEO-6M sleep/wake with u-blox (UBX) commands over the serial wire
// =====================================================================================

void ubxSend(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len) {
  uint8_t head[4] = {cls, id, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8)};
  uint8_t ckA = 0, ckB = 0;
  gpsSerial.write(0xB5);
  gpsSerial.write(0x62);
  for (int i = 0; i < 4; i++) { gpsSerial.write(head[i]); ckA += head[i]; ckB += ckA; }
  for (uint16_t i = 0; i < len; i++) { gpsSerial.write(payload[i]); ckA += payload[i]; ckB += ckA; }
  gpsSerial.write(ckA);
  gpsSerial.write(ckB);
}

// Method 2 (default), UBX-CFG-RST "controlled GNSS stop": the satellite receiver stops but the
//   module stays awake and listening, so "start GNSS" always brings it back.
// Method 1, UBX-RXM-PMREQ backup mode: lowest current, but on the NEO-6M generation it may only
//   end with a reset, the EXTINT pin or a power cycle, so serial data may not wake it.
//   durationMs > 0 makes it wake by itself (used for naps); 0 = until woken.
void gpsSleep(uint32_t durationMs) {
  if (GPS_SLEEP_METHOD == 2) {
    const uint8_t payload[4] = {0, 0, 0x08, 0};  // keep saved data (hot start); 0x08 = stop GNSS
    ubxSend(0x06, 0x04, payload, sizeof(payload));
  } else {
    const uint8_t payload[8] = {(uint8_t)durationMs, (uint8_t)(durationMs >> 8),
                                (uint8_t)(durationMs >> 16), (uint8_t)(durationMs >> 24),
                                0x02, 0, 0, 0};  // flags = backup
    ubxSend(0x02, 0x41, payload, sizeof(payload));
  }
}

void gpsWake() {
  for (int i = 0; i < 8; i++) gpsSerial.write(0xFF);  // any activity on its RX line wakes method 1
  if (GPS_SLEEP_METHOD == 2) {
    const uint8_t payload[4] = {0, 0, 0x09, 0};  // 0x09 = start GNSS
    ubxSend(0x06, 0x04, payload, sizeof(payload));
  }
}

void gpsTurnOff(uint32_t now, GpsPower next, uint32_t durationMs) {
  gpsSleep(durationMs);
  gpsPower = next;
  gpsSleptAt = now;
  bytesWhileAsleep = 0;
  gpsSleepWarned = false;
  haveFix = false;  // the next live coordinates must come from a fresh fix
  gpsLine = "";
}

void gpsTurnOn(uint32_t now) {
  gpsWake();
  gpsPower = GPS_ON;
  gpsHeard = false;
  haveFix = false;
  gpsOnAt = now;
  gpsSearchStart = now;
  lastByte = now;   // give it time to start talking before calling it OFFLINE
  lastWakeSend = now;
  fixesSinceOn = 0;
  usedFixesSinceOn = 0;
}

// A fix is trusted once the GPS has had GPS_SETTLE_FIXES fixes since it was switched on.
bool gpsSettled() {
  return fixesSinceOn >= GPS_SETTLE_FIXES;
}

// Just switched on and still looking for a trusted fix.
bool gpsStarting(uint32_t now) {
  return gpsPower == GPS_ON && !gpsSettled() && uint32_t(now - gpsOnAt) <= GPS_MAX_SEARCH_MS;
}

// Called once a second: a trusted fix lets the GPS nap again (see updateGpsPower).
void noteGpsReading(uint32_t now, const String& status) {
  if (status != "FIX" || !gpsSettled()) return;
  usedFixesSinceOn++;
  gpsSearchStart = now;
}

// Not moving: SLEEP until motion. Moving: one trusted fix, then NAP for GPS_NAP_MS. Find mode
// keeps the GPS on, and so does a fence crossing being confirmed, so it is confirmed in seconds
// instead of over several naps.
void updateGpsPower(uint32_t now) {
  bool finding = findActive();
  bool still = uint32_t(now - lastMotion) > STILL_TIMEOUT_MS;
  if (gpsPower == GPS_ON && gpsHeard) {  // a sleep command sent while it is starting up can be lost
    bool searchFailed = uint32_t(now - gpsSearchStart) > GPS_MAX_SEARCH_MS;
    if (still && !finding) {
      gpsTurnOff(now, GPS_SLEEP, 0);
      logEvent("GPS OFF (no motion)");
    } else if (!finding && (searchFailed || (usedFixesSinceOn > 0 && !fenceConfirming))) {
      // Naps after failed searches: 20 s, 40 s, then GPS_NAP_MAX_MS; back to GPS_NAP_MS on a fix.
      if (!searchFailed) gpsFailedSearches = 0;
      else if (gpsFailedSearches < 3) gpsFailedSearches++;
      gpsNapMs = min((uint32_t)GPS_NAP_MS << gpsFailedSearches, (uint32_t)GPS_NAP_MAX_MS);
      gpsTurnOff(now, GPS_NAP, gpsNapMs);
    }
  } else if (gpsPower == GPS_NAP && (finding || uint32_t(now - gpsSleptAt) >= gpsNapMs)) {
    gpsTurnOn(now);
  } else if (gpsPower == GPS_SLEEP && (!still || finding)) {
    gpsTurnOn(now);
    logEvent(finding ? "GPS ON (find mode)" : "GPS ON (motion)");
  } else if (gpsPower == GPS_SLEEP && GPS_SLEEP_METHOD == 1 && !gpsSleepWarned && bytesWhileAsleep > 100) {
    // Still sending NMEA after the sleep command: this module ignored it (or woke straight up).
    gpsSleepWarned = true;
    logEvent("WARNING: GPS still sending while asleep - it ignored the sleep command. "
             "Try GPS_SLEEP_METHOD 2");
  }
  if (gpsPower == GPS_ON && uint32_t(now - lastByte) > 2000 && uint32_t(now - lastWakeSend) > 1000) {
    gpsWake();   // silent while it should be on: nudge it again in case it is still asleep
    lastWakeSend = now;
  }
}

// =====================================================================================
// 11. MOTION  -  MPU6050 accelerometer on I2C, polled (no interrupt wire)
// =====================================================================================

// Frees an I2C bus a sensor is holding stuck after a glitch (data line held low):
// clock SCL until the sensor lets go of SDA, then send a STOP condition.
void i2cBusRecover() {
  Wire.end();
  pinMode(MPU_SDA, INPUT_PULLUP);
  pinMode(MPU_SCL, OUTPUT_OPEN_DRAIN);
  digitalWrite(MPU_SCL, HIGH);
  for (int i = 0; i < 9 && digitalRead(MPU_SDA) == LOW; i++) {
    digitalWrite(MPU_SCL, LOW);
    delayMicroseconds(5);
    digitalWrite(MPU_SCL, HIGH);
    delayMicroseconds(5);
  }
  // STOP condition: with the clock low, pull data low; raise the clock; then raise data
  // while the clock is high. Each step is held 5 us (half a clock cycle at 100 kHz).
  pinMode(MPU_SDA, OUTPUT_OPEN_DRAIN);
  digitalWrite(MPU_SCL, LOW);
  delayMicroseconds(5);
  digitalWrite(MPU_SDA, LOW);
  delayMicroseconds(5);
  digitalWrite(MPU_SCL, HIGH);
  delayMicroseconds(5);
  digitalWrite(MPU_SDA, HIGH);  // data rising while clock is high = STOP
  delayMicroseconds(5);
}

bool mpuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool mpuBegin() {
  Wire.begin(MPU_SDA, MPU_SCL);
  if (!mpuWrite(0x6B, 0x00)) return false;  // PWR_MGMT_1: wake up (it starts asleep)
  mpuWrite(0x1C, 0x00);                     // ACCEL_CONFIG: +-2 g
  mpuWrite(0x1A, 0x03);                     // CONFIG: ~44 Hz low-pass to smooth vibration
  // Low power: gyro off, accelerometer wakes at 20 Hz (must stay faster than MOTION_SAMPLE_MS).
  mpuWrite(0x6C, 0x87);                     // PWR_MGMT_2: LP_WAKE_CTRL = 20 Hz, gyro X/Y/Z standby
  mpuWrite(0x6B, 0x28);                     // PWR_MGMT_1: CYCLE on, temperature sensor off
  return true;
}

// Acceleration in g on each axis.
bool mpuRead(float& x, float& y, float& z) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);  // ACCEL_XOUT_H, followed by the other five bytes
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 6) != 6) return false;
  int16_t raw[3];
  for (int i = 0; i < 3; i++) raw[i] = (int16_t)((Wire.read() << 8) | Wire.read());
  x = raw[0] / 16384.0f;  // 16384 counts per g at +-2 g
  y = raw[1] / 16384.0f;
  z = raw[2] / 16384.0f;
  return true;
}

// Motion = any axis moving away from a slowly-updated resting reading. While the sensor is
// missing or failing, the device counts as moving, so the GPS stays on.
void updateMotion(uint32_t now) {
  if (!mpuOk) {
    lastMotion = now;
    if (uint32_t(now - lastMpuRetry) < MPU_RETRY_MS) return;
    lastMpuRetry = now;
    i2cBusRecover();
    if (mpuBegin()) {
      mpuOk = true;
      mpuFailures = 0;
      mpuBaseSet = false;  // take a fresh resting reading
      logEvent("MPU6050 recovered");
    }
    return;
  }

  if (uint32_t(now - lastMotionSample) < MOTION_SAMPLE_MS) return;
  lastMotionSample = now;
  float x, y, z;
  if (!mpuRead(x, y, z)) {
    lastMotion = now;
    if (++mpuFailures >= MPU_FAILS_BEFORE_RESET) {
      mpuOk = false;
      lastMpuRetry = now;
      logEvent("MPU6050 lost - resetting I2C bus (GPS stays on meanwhile)");
    }
    return;
  }
  mpuFailures = 0;

  if (!mpuBaseSet) {
    mpuBaseX = x; mpuBaseY = y; mpuBaseZ = z;
    mpuBaseSet = true;
    return;
  }
  float change = max(fabs(x - mpuBaseX), max(fabs(y - mpuBaseY), fabs(z - mpuBaseZ)));
  if (change > MOTION_THRESHOLD_G) lastMotion = now;
  mpuBaseX += (x - mpuBaseX) * 0.1f;  // follow slow changes (e.g. the device being tilted)
  mpuBaseY += (y - mpuBaseY) * 0.1f;
  mpuBaseZ += (z - mpuBaseZ) * 0.1f;
}

// =====================================================================================
// 12. BLE WRITE HANDLERS  -  run in the BLE task: store values, don't log or notify
// =====================================================================================

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*, esp_ble_gatts_cb_param_t* param) override {
    bleConnId = param->connect.conn_id;
    bleConnectedAt = millis();
    bleAuthenticated = false;
    bleConnected = true;
  }
  void onDisconnect(BLEServer*) override {
    bleConnected = false;
    BLEDevice::startAdvertising();  // let a phone connect again
  }
};

// Pairing: the phone must enter BLE_PASSKEY. Secure Connections with passkey (MITM protection)
// and bonding, so a paired phone reconnects without the code.
class SecurityCallbacks : public BLESecurityCallbacks {
  uint32_t onPassKeyRequest() override { return BLE_PASSKEY; }
  void onPassKeyNotify(uint32_t) override {}
  bool onConfirmPIN(uint32_t) override { return true; }
  bool onSecurityRequest() override { return true; }
  void onAuthenticationComplete(esp_ble_auth_cmpl_t result) override {
    bleAuthenticated = result.success;  // false = wrong code or pairing cancelled
  }
};

// LED: "1"/"ON" or "0"/"OFF".
class LedCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    bool on;
    if (!parseOnOff(c->getValue(), on)) return;
    digitalWrite(IoTPins::LED_1, on ? HIGH : LOW);
    c->setValue(on ? "ON" : "OFF");
  }
};

// Fence: "lat,lon,radius" (custom centre), "PHONE,radius" (centre follows the phone) or "OFF".
// Invalid values, a radius under MIN_FENCE_RADIUS_M, or a radius over MAX_FENCE_RADIUS_M
// leave the fence unchanged.
// Applies a fence written as text. Used by both the Fence and the JSON characteristic.
bool applyFenceText(const char* text) {
  double lat, lon, radius = 0;
  FenceMode mode = FENCE_OFF;
  bool ok;
  if (strcmp(text, "OFF") == 0) {
    ok = true;
  } else if (strncmp(text, "PHONE,", 6) == 0) {
    // Reuse parseFence's radius checks so both modes accept the same radii.
    char check[80];
    snprintf(check, sizeof(check), "0,0,%s", text + 6);
    ok = parseFence(check, lat, lon, radius);
    mode = FENCE_PHONE;
  } else {
    ok = parseFence(text, lat, lon, radius);
    mode = FENCE_CUSTOM;
  }
  if (ok && mode != FENCE_OFF && radius < MIN_FENCE_RADIUS_M) ok = false;
  if (ok) {
    portENTER_CRITICAL(&fenceMux);
    fenceMode = mode;
    if (mode == FENCE_CUSTOM) {
      fenceLat = lat;
      fenceLon = lon;
    }
    fenceRadius = mode == FENCE_OFF ? 0 : radius;
    fenceVersion++;
    portEXIT_CRITICAL(&fenceMux);
  }
  // Reading the Fence characteristic always shows the fence in use.
  // (Only the BLE task writes the fence settings, so reading them here needs no lock.)
  String shown = "NOT SET";
  if (fenceMode == FENCE_CUSTOM)
    shown = String(fenceLat, 6) + "," + String(fenceLon, 6) + "," + String(fenceRadius, 0);
  else if (fenceMode == FENCE_PHONE)
    shown = "PHONE," + String(fenceRadius, 0);
  fenceChar->setValue(shown.c_str());
  return ok;
}

class FenceCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    char text[64];
    if (bleText(c, text, sizeof(text))) applyFenceText(text);
  }
};

// Phone position "lat,lon", written every few seconds by the phone in phone mode.
class PhonePosCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    char text[48];
    double lat, lon;
    if (!bleText(c, text, sizeof(text)) || !parsePoint(text, lat, lon)) return;
    uint32_t t = millis();
    portENTER_CRITICAL(&fenceMux);
    phoneLat = lat;
    phoneLon = lon;
    phonePosSet = true;
    phonePosTime = t;
    portEXIT_CRITICAL(&fenceMux);
  }
};

// Find mode: "1"/"ON" starts it (or restarts its 2-minute timer), "0"/"OFF" stops it.
void setFindMode(bool on) {
  uint32_t t = millis();
  portENTER_CRITICAL(&findMux);
  findMode = on;
  if (on) findStart = t;
  portEXIT_CRITICAL(&findMux);
  findChar->setValue(on ? "ON" : "OFF");
}

class FindCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    bool on;
    if (parseOnOff(c->getValue(), on)) setFindMode(on);
  }
};

// JSON from the phone, in the progress report's format:
//   {"type":"fence","lat":33.6405,"lon":-117.8443,"rad":50}   custom fence
//   {"type":"fence","phone":true,"rad":50}                      phone mode (extra)
//   {"type":"fence","off":true}                                 no fence (extra)
//   {"type":"alert","search":true}  /  {"type":"alert","search":false}   find-by-buzz on / off
//   {"type":"sim","lat":33.6405,"lon":-117.8443}  /  {"type":"sim","off":true}   demo GPS (extra)
class JsonCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    char json[160], type[16], a[24], b[24], rad[16];
    if (!bleText(c, json, sizeof(json)) || !jsonField(json, "type", type, sizeof(type))) return;
    if (strcmp(type, "fence") == 0) {
      char text[64];
      if (jsonField(json, "off", a, sizeof(a)) && strcmp(a, "true") == 0) {
        applyFenceText("OFF");
      } else if (!jsonField(json, "rad", rad, sizeof(rad))) {
        return;
      } else if (jsonField(json, "phone", a, sizeof(a)) && strcmp(a, "true") == 0) {
        snprintf(text, sizeof(text), "PHONE,%s", rad);
        applyFenceText(text);
      } else if (jsonField(json, "lat", a, sizeof(a)) && jsonField(json, "lon", b, sizeof(b))) {
        snprintf(text, sizeof(text), "%s,%s,%s", a, b, rad);
        applyFenceText(text);
      }
    } else if (strcmp(type, "sim") == 0) {  // demo: simulated GPS position
      double lat, lon;
      char point[50];
      if (jsonField(json, "off", a, sizeof(a)) && strcmp(a, "true") == 0) {
        setSimGps(false, 0, 0);
      } else if (jsonField(json, "lat", a, sizeof(a)) && jsonField(json, "lon", b, sizeof(b))) {
        snprintf(point, sizeof(point), "%s,%s", a, b);
        if (parsePoint(point, lat, lon)) setSimGps(true, lat, lon);
      }
    } else if (strcmp(type, "alert") == 0 && jsonField(json, "search", a, sizeof(a))) {
      if (strcmp(a, "true") == 0) setFindMode(true);
      else if (strcmp(a, "false") == 0) setFindMode(false);
    }
  }
};

// Why the ESP32 last restarted; anything other than POWER_ON / SOFTWARE points to a fault.
const char* resetReasonText() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   return "POWER_ON";
    case ESP_RST_SW:        return "SOFTWARE";
    case ESP_RST_PANIC:     return "CRASH";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:       return "WATCHDOG";
    case ESP_RST_BROWNOUT:  return "BROWNOUT (supply voltage dropped)";
    case ESP_RST_DEEPSLEEP: return "DEEP_SLEEP";
    case ESP_RST_EXT:       return "RESET_PIN";
    default:                return "OTHER";
  }
}

// =====================================================================================
// 13. SETUP
// =====================================================================================

const uint32_t READ = BLECharacteristic::PROPERTY_READ;
const uint32_t WRITE = BLECharacteristic::PROPERTY_WRITE;
const uint32_t NOTIFY = BLECharacteristic::PROPERTY_NOTIFY;

esp_gatt_perm_t securePermissions() {
  if (BLE_SECURITY >= 2) return ESP_GATT_PERM_READ_ENC_MITM | ESP_GATT_PERM_WRITE_ENC_MITM;
  return ESP_GATT_PERM_READ_ENCRYPTED | ESP_GATT_PERM_WRITE_ENCRYPTED;
}

// Creates a characteristic with a label, a start value and (for notify) the 2902 descriptor.
BLECharacteristic* addCharacteristic(BLEService* service, const char* uuid, uint32_t properties,
                                     const char* label, const char* value,
                                     BLECharacteristicCallbacks* callbacks = nullptr) {
  BLECharacteristic* c = service->createCharacteristic(uuid, properties);
  // With BLE_SECURITY, only a paired device on an encrypted link may read or write it
  // (level 2 also requires that the pairing used the passkey).
  if (BLE_SECURITY > 0) c->setAccessPermissions(securePermissions());
  if (properties & NOTIFY) {
    BLE2902* cccd = new BLE2902();  // the "turn notifications on" switch needs pairing too
    if (BLE_SECURITY > 0) cccd->setAccessPermissions(securePermissions());
    c->addDescriptor(cccd);
  }
  if (callbacks) c->setCallbacks(callbacks);
  c->setValue(value);
  addLabel(c, label);
  return c;
}

void setupBle() {
  BLEDevice::init(DEVICE_NAME);
  BLEDevice::setMTU(185);  // room for a whole JSON message in one notification (phones agree up to ~185)
  if (BLE_SECURITY > 0) {
    // The phone or laptop starts pairing when it first touches a protected characteristic (or
    // from Windows "Add device"); the tracker doesn't start it, so the two don't clash.
    BLEDevice::setSecurityCallbacks(new SecurityCallbacks());
    BLESecurity* security = new BLESecurity();
    if (BLE_SECURITY >= 2) {
      security->setStaticPIN(BLE_PASSKEY);
      security->setAuthenticationMode(ESP_LE_AUTH_REQ_SC_MITM_BOND);  // Secure Connections + passkey + bonding
      security->setCapability(ESP_IO_CAP_OUT);                        // "displays" a passkey: the other side types it
    } else {
      security->setAuthenticationMode(ESP_LE_AUTH_REQ_SC_BOND);       // Secure Connections + bonding, no passkey
      security->setCapability(ESP_IO_CAP_NONE);
    }
    security->setKeySize(16);
    security->setInitEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
    security->setRespEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
  }
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new ServerCallbacks());
  // 46 handles are used (2 per characteristic + 1 per descriptor); 48 is the limit set here.
  BLEService* service = bleServer->createService(BLEUUID(SERVICE_UUID), 48);

  ledChar        = addCharacteristic(service, LED_UUID, READ | WRITE, "LED (write 1/0)", "OFF", new LedCallbacks());
  latChar        = addCharacteristic(service, LAT_UUID, READ | NOTIFY, "Latitude", "--");
  lonChar        = addCharacteristic(service, LON_UUID, READ | NOTIFY, "Longitude", "--");
  statusChar     = addCharacteristic(service, STATUS_UUID, READ | NOTIFY, "GPS status", "OFFLINE SATS:?");
  fenceChar      = addCharacteristic(service, FENCE_CONFIG_UUID, READ | WRITE | NOTIFY,
                                     "Fence: lat,lon,radius | PHONE,radius | OFF", "NOT SET", new FenceCallbacks());
  fenceStateChar = addCharacteristic(service, FENCE_STATE_UUID, READ | NOTIFY, "Fence state", "NOT SET");
  alertChar      = addCharacteristic(service, ALERT_UUID, READ | NOTIFY, "Alerts", "NONE");
  phonePosChar   = addCharacteristic(service, PHONE_POS_UUID, WRITE, "Phone position: write lat,lon", "",
                                     new PhonePosCallbacks());
  findChar       = addCharacteristic(service, FIND_UUID, READ | WRITE | NOTIFY, "Find-by-buzz (write 1/0)", "OFF",
                                     new FindCallbacks());
  logChar        = addCharacteristic(service, LOG_UUID, READ | NOTIFY, "Recent log", "");
  seqChar        = addCharacteristic(service, SEQ_UUID, READ | NOTIFY, "Message seq,uptime_s", "0,0");
  jsonChar       = addCharacteristic(service, JSON_UUID, READ | WRITE | NOTIFY, "JSON messages (report format)", "",
                                     new JsonCallbacks());
  service->start();

  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);
  // Advertise every 0.5-1 s instead of the library's 20-40 ms (units of 0.625 ms).
  adv->setMinInterval(800);
  adv->setMaxInterval(1600);
  // Connection-interval hints that help iPhones connect: 22.5-80 ms (units of 1.25 ms).
  adv->setMinPreferred(0x12);
  adv->setMaxPreferred(0x40);
  BLEDevice::startAdvertising();
}

void setup() {
  setCpuFrequencyMhz(CPU_MHZ);  // cuts the ESP32's own current draw
  Serial.begin(115200);
  gpsSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  gpsLine.reserve(121);

  pinMode(IoTPins::LED_1, OUTPUT);
  digitalWrite(IoTPins::LED_1, LOW);
  buzzerBegin();

  logOk = LittleFS.begin(true);  // true = format the flash area the first time
  if (!logOk) Serial.println("LittleFS failed - events go to the serial monitor only");
  logEvent(String("BOOT (reset reason: ") + resetReasonText() + ")");

  mpuOk = mpuBegin();
  logEvent(mpuOk ? "MPU6050 ok" : "MPU6050 NOT FOUND - GPS will stay on");
  lastMotion = millis();

  setupBle();
}

// =====================================================================================
// 14. ONCE-A-SECOND WORK  (called from loop())
// =====================================================================================

// What the fence check decided this second.
struct FenceView {
  FenceMode mode;
  double lat, lon, radius;  // centre in use (the phone's position in phone mode)
  bool centreKnown;         // false in phone mode while the phone's position is missing/old
  String text;              // "INSIDE 12m", "OUTSIDE 220m", "NO FIX", "NO PHONE POS", "NOT SET"
};

// Reports find mode switching on/off (including the timeout). Returns whether it is on.
bool reportFindMode() {
  bool finding = findActive();
  if (finding != findShown) {
    findShown = finding;
    logEvent(finding ? "FIND MODE ON" : "FIND MODE OFF");
    findChar->setValue(finding ? "ON" : "OFF");
    if (bleConnected) findChar->notify();
  }
  return finding;
}

// Decides the side of the fence and sends crossing alerts. Returns e.g. "INSIDE 12m".
// countable = false: the position is old (the GPS is napping or starting up), so it is only
// shown and can't change the side.
String judgeFence(double distance, double radius, bool countable) {
  if (countable) {
    // Buffer zone: once outside, the device must come FENCE_HYSTERESIS_M back inside the
    // radius to count as inside, so GPS wander at the edge doesn't flip it back and forth.
    bool inside = fenceSide == SIDE_OUTSIDE ? distance < max(0.0, radius - FENCE_HYSTERESIS_M)
                                            : distance <= radius;
    FenceSide reading = inside ? SIDE_INSIDE : SIDE_OUTSIDE;

    // A change only counts after FENCE_CONFIRM_READINGS readings in a row agree, so one GPS
    // jump doesn't cause an alert. The first reading against a new fence counts straight away.
    FenceSide side = fenceSide;
    if (side == SIDE_UNKNOWN) side = reading;
    else if (reading != side) {
      if (++fencePending >= FENCE_CONFIRM_READINGS) side = reading;
    } else {
      fencePending = 0;
    }

    // Crossing: "outside" is alerted OUTSIDE_ALERT_REPEATS times (1 per second), "back inside" once.
    if (side != fenceSide) {
      fencePending = 0;
      if (side == SIDE_INSIDE) {
        alertRepeatsLeft = 0;          // cancel outside alerts still pending
        if (fenceSide != SIDE_UNKNOWN)  // no alert for "inside" on the first reading
          sendAlert("BACK INSIDE " + String(distance, 0) + "m", "enter");
      } else {
        alertRepeatsLeft = OUTSIDE_ALERT_REPEATS;
      }
      fenceSide = side;
    }
  }
  if (alertRepeatsLeft > 0) {
    int number = OUTSIDE_ALERT_REPEATS - alertRepeatsLeft + 1;
    alertRepeatsLeft--;
    startBeeps(1);  // works even with no phone connected
    sendAlert("ALERT: OUTSIDE FENCE " + String(distance, 0) + "m (" + String(number) + "/" +
              String(OUTSIDE_ALERT_REPEATS) + ")", "exit");
  }
  return String(fenceSide == SIDE_INSIDE ? "INSIDE " : "OUTSIDE ") + String(distance, 0) + "m";
}

// Takes a consistent copy of the fence settings and checks the current position against them.
FenceView updateFence(const String& status) {
  FenceView view;
  portENTER_CRITICAL(&fenceMux);
  view.mode = fenceMode;
  view.lat = view.mode == FENCE_PHONE ? phoneLat : fenceLat;
  view.lon = view.mode == FENCE_PHONE ? phoneLon : fenceLon;
  view.radius = fenceRadius;
  bool phoneSet = phonePosSet;
  uint32_t phoneTime = phonePosTime;
  uint32_t version = fenceVersion;
  portEXIT_CRITICAL(&fenceMux);

  // A new or changed fence starts fresh, and the change goes in the log.
  if (version != fenceSeenVersion) {
    fenceSeenVersion = version;
    fenceSide = SIDE_UNKNOWN;
    fencePending = 0;
    alertRepeatsLeft = 0;
    if (view.mode == FENCE_CUSTOM)
      logEvent("FENCE SET " + String(view.lat, 6) + "," + String(view.lon, 6) + " r=" +
               String(view.radius, 0) + "m");
    else if (view.mode == FENCE_PHONE)
      logEvent("FENCE SET PHONE r=" + String(view.radius, 0) + "m");
    else
      logEvent("FENCE OFF");
    if (bleConnected) fenceChar->notify();  // confirms the change to the phone
  }

  bool phoneFresh = phoneSet && uint32_t(millis() - phoneTime) <= PHONE_POS_MAX_AGE_MS;
  view.centreKnown = view.mode == FENCE_CUSTOM || (view.mode == FENCE_PHONE && phoneFresh);
  // Readings that may change the side: a fresh fix after the GPS has settled, or the last
  // position while the GPS sleeps (the device hasn't moved). While the GPS naps or is starting
  // up, the last position is only shown, so one old position can't confirm a crossing.
  bool countable = (status == "FIX" && gpsSettled()) || (status == "SLEEP" && havePosition);
  bool showLast = havePosition && fenceSide != SIDE_UNKNOWN &&
                  (status == "NAP" || gpsStarting(millis()));

  if (view.mode == FENCE_OFF) view.text = "NOT SET";
  else if (!view.centreKnown) view.text = "NO PHONE POS";
  else if (!countable && !showLast) view.text = "NO FIX";
  else view.text = judgeFence(distanceMeters(view.lat, view.lon, latitude, longitude), view.radius, countable);
  fenceConfirming = view.centreKnown && fencePending > 0;
  return view;
}

// Logs connects/disconnects. In phone mode, a connection lost for PHONE_LOST_GRACE_MS means
// the phone is out of range: buzz, because the phone can't receive the alert.
void checkConnection(uint32_t now, FenceMode mode) {
  static bool wasConnected = false, phoneLostAlerted = false;
  static uint32_t disconnectedAt = 0;
  bool connected = bleConnected;
  if (connected != wasConnected) {
    wasConnected = connected;
    logEvent(connected ? "BLE CONNECTED" : "BLE DISCONNECTED");
    if (!connected) {
      disconnectedAt = now;
    } else if (phoneLostAlerted) {
      phoneLostAlerted = false;
      sendAlert("PHONE BACK IN RANGE", "phone_back");
    }
  }
  if (!connected && mode == FENCE_PHONE && !phoneLostAlerted &&
      uint32_t(now - disconnectedAt) > PHONE_LOST_GRACE_MS) {
    phoneLostAlerted = true;
    sendAlert("ALERT: PHONE OUT OF RANGE", "phone_lost");
    startBeeps(3);
  }

  // Pairing: log it, and drop a connection that hasn't paired within UNPAIRED_TIMEOUT_MS so a
  // stranger can't hold the tracker's only connection.
  static bool wasAuthenticated = false;
  bool authenticated = connected && bleAuthenticated;
  if (authenticated != wasAuthenticated) {
    wasAuthenticated = authenticated;
    if (authenticated) logEvent("BLE PAIRED");
  }
  if (BLE_SECURITY > 0 && connected && !bleAuthenticated &&
      uint32_t(millis() - bleConnectedAt) > UNPAIRED_TIMEOUT_MS) {
    logEvent("Dropped a connection that did not pair within " + String(UNPAIRED_TIMEOUT_MS / 1000) + " s");
    bleConnectedAt = millis();  // don't repeat while the disconnect goes through
    bleServer->disconnect(bleConnId);
  }
}

// GPS silent while it should be on: alert once, beep, and keep restarting its serial port.
void checkGpsOffline(uint32_t now, const String& status) {
  static bool wasOffline = false, offlineAlerted = false;
  static uint32_t offlineSince = 0, lastRestart = 0;
  bool offline = status == "OFFLINE";
  if (offline && !wasOffline) {
    wasOffline = true;
    offlineSince = now;
    lastRestart = now;
  }
  if (offline && !offlineAlerted && uint32_t(now - offlineSince) > GPS_OFFLINE_ALERT_MS) {
    offlineAlerted = true;
    sendAlert("ALERT: GPS OFFLINE (sending last known position)", "gps_offline");
    startBeeps(1);
  }
  if (offline && uint32_t(now - lastRestart) > GPS_RESTART_MS) {
    lastRestart = now;
    logEvent("GPS restart attempt");
    gpsSerial.end();
    gpsSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
    gpsWake();
  }
  if (!offline && wasOffline) {
    wasOffline = false;
    if (offlineAlerted) {
      offlineAlerted = false;
      sendAlert("GPS BACK ONLINE", "gps_online");
    }
  }
}

// Sends this second's state everywhere: serial, JSON and BLE.
void publish(String status, const FenceView& fence, bool finding) {
  // Sequence number + uptime, notified first so a receiver can tag this second's messages
  // and count any it missed (e.g. during the 72-hour reliability test).
  messageSeq++;
  uint32_t uptime = millis() / 1000;
  seqChar->setValue((String(messageSeq) + "," + String(uptime)).c_str());
  if (bleConnected) seqChar->notify();

  // A HEARTBEAT in the flash log every 10 minutes, so the log shows the device was alive
  // (and roughly when it stopped) even when nothing else happens.
  static uint32_t lastHeartbeat = 0;
  if (uint32_t(millis() - lastHeartbeat) >= HEARTBEAT_LOG_MS) {
    lastHeartbeat = millis();
    logEvent("HEARTBEAT seq=" + String(messageSeq) + " status=" + status + " sats=" +
             (satellites < 0 ? String("?") : String(satellites)) + " fence=" + fence.text +
             " ble=" + (bleConnected ? "yes" : "no"));
  }

  // Status changes on the serial monitor (SLEEP, LAST, FIX, ...).
  static String lastStatusPrinted = "";
  if (status != lastStatusPrinted) {
    lastStatusPrinted = status;
    Serial.println("STATUS: " + status);
  }

  if (jsonOut) {
    String modeName = fence.mode == FENCE_CUSTOM ? "custom" : fence.mode == FENCE_PHONE ? "phone" : "off";
    Serial.println("{\"type\":\"loc\",\"seq\":" + String(messageSeq) + ",\"uptime\":" + String(uptime) +
                   ",\"lat\":" + jsonNumberOrNull(havePosition, latitude, 6) +
                   ",\"lon\":" + jsonNumberOrNull(havePosition, longitude, 6) +
                   ",\"sats\":" + (satellites < 0 ? String("null") : String(satellites)) +
                   ",\"status\":" + jsonString(status) + ",\"fence\":" + jsonString(fence.text) +
                   ",\"fence_mode\":" + jsonString(modeName) +
                   ",\"fence_lat\":" + jsonNumberOrNull(fence.centreKnown, fence.lat, 6) +
                   ",\"fence_lon\":" + jsonNumberOrNull(fence.centreKnown, fence.lon, 6) +
                   ",\"fence_r\":" + jsonNumberOrNull(fence.centreKnown, fence.radius, 0) +
                   ",\"find\":" + (finding ? "true" : "false") +
                   ",\"ble\":" + (bleConnected ? "true" : "false") +
                   ",\"t\":" + jsonString(gpsTime) + "}");
  }

  // The last valid coordinates keep going out after the fix drops.
  String lat = havePosition ? String(latitude, 6) : String("--");
  String lon = havePosition ? String(longitude, 6) : String("--");
  status += " SATS:" + (satellites < 0 ? String("?") : String(satellites));

  latChar->setValue(lat.c_str());
  lonChar->setValue(lon.c_str());
  statusChar->setValue(status.c_str());
  fenceStateChar->setValue(fence.text.c_str());
  if (bleConnected) {
    latChar->notify();
    lonChar->notify();
    statusChar->notify();
    fenceStateChar->notify();
  }

  // In find mode the find characteristic carries the position too.
  if (finding) {
    String findValue = "ON " + lat + "," + lon + " " + status;
    findChar->setValue(findValue.c_str());
    if (bleConnected) findChar->notify();
  }

  // Progress report format: {"type":"loc","lat":49.26123,"lon":-123.24987,"sats":7,"t":"18:38:05"}
  String reportLoc = "{\"type\":\"loc\",\"lat\":" + jsonNumberOrNull(havePosition, latitude, 5) +
                     ",\"lon\":" + jsonNumberOrNull(havePosition, longitude, 5) +
                     ",\"sats\":" + (satellites < 0 ? String("null") : String(satellites)) +
                     ",\"t\":" + reportTime() + "}";
  jsonChar->setValue(reportLoc.c_str());
  if (bleConnected) jsonChar->notify();
}

// =====================================================================================
// 15. LOOP
// =====================================================================================

// Demo: picks up sim on/off requests, logs changes, and keeps the fake position "fresh".
void updateSim(uint32_t now) {
  portENTER_CRITICAL(&simMux);
  bool on = simRequestOn;
  double lat = simRequestLat, lon = simRequestLon;
  portEXIT_CRITICAL(&simMux);

  if (on && (!simGps || lat != simLat || lon != simLon)) {
    logEvent("SIM GPS ON " + String(lat, 6) + "," + String(lon, 6) + " (demo, real GPS ignored)");
  } else if (!on && simGps) {
    haveFix = false;  // wait for a real fix again
    logEvent("SIM GPS OFF (back to real GPS)");
  }
  simGps = on;
  simLat = lat;
  simLon = lon;
  if (!simGps) return;
  latitude = simLat;
  longitude = simLon;
  haveFix = true;
  havePosition = true;
  lastFix = now;
}

void loop() {
  delay(LOOP_REST_MS);

  // Every pass: jobs that need tight timing or must not miss data.
  uint32_t now = millis();
  updateBuzzer(now);
  updateMotion(now);
  updateGpsPower(now);
  handleSerialCommands();
  readGps();
  updateSim(now);

  // Once a second: work out the state, check the fence and edge cases, publish.
  now = millis();
  if (uint32_t(now - lastUpdate) < 1000) return;
  lastUpdate = now;

  String status = gpsStatus(now);
  noteGpsReading(now, status);
  bool finding = reportFindMode();
  FenceView fence = updateFence(status);
  checkConnection(now, fence.mode);
  checkGpsOffline(now, status);
  publish(status, fence, finding);
}
