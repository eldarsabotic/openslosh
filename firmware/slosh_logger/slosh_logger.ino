/*
  =====================================================================
   SLOSH RIG - DATA LOGGER (ToF + MPU)          slosh_logger.ino  v1.6
   ESP32 DevKit + 2x VL53L1X (lid) + MPU6050 (under the tank)
   Jonk Fuerscher 2027                                       2026-11-15
  =====================================================================
  WHAT IT DOES
    Records both laser distances and the tank acceleration (3 axes) at
    100 Hz into memory, then sends everything as CSV between the lines
    BEGIN_CSV and END_CSV. log_run.ps1 on the laptop saves it as a file.

  WIRING / SETTINGS: identical to tof_calibration.ino
    SDA D21, SCL D22, SHUT left D16, SHUT right D17, 3V3, GND
    MPU6050 on the same SDA / SCL (address 0x68 or 0x69, found automatically)
    SYNC from the Uno (pin A3) -> 1 kOhm -> GPIO 27, and GPIO 27 -> 2 kOhm -> GND (5 V -> 3.3 V). Optional.
    ToF: Short mode, ROI 6x6, 33 ms timing budget, 45 ms period, 0x30 / 0x31
  LIBRARY: "VL53L1X" by Pololu
  SERIAL MONITOR: 115200 baud, line ending "Newline"

  COMMANDS
    c          axis check: finds the MPU axis of the rig motion
    l          live values (any key stops)
    rec <s>    record s seconds (default 50) and send CSV (normally done by log_run.ps1)
    stream <s> send CSV live for s seconds, for long runs like the sweep (log_run.ps1 -Stream)
    s          status
    r          restart the sensors
    ?          help
*/

#include <Arduino.h>
#include <Wire.h>
#include <VL53L1X.h>
#include <math.h>
#include <esp_heap_caps.h>
#include <esp_log.h>

// ---------------- pins / ToF settings (MUST match tof_calibration.ino) ----------------
const int PIN_SDA = 21, PIN_SCL = 22;
const int PIN_SHUT_L = 16, PIN_SHUT_R = 17;
const uint8_t ADDR_L = 0x30, ADDR_R = 0x31, ADDR_DEF = 0x29;
const uint32_t TOF_BUDGET_US = 33000;
const uint32_t TOF_PERIOD_MS = 45;
const uint8_t  ROI = 6;

// ---------------- MPU6050 ----------------
const float MPU_LSB_PER_G = 16384.0;    // +-2 g range
uint8_t mpuAddr = 0;                    // 0 = not found

// ---------------- recording ----------------
const uint32_t SAMPLE_US = 10000;       // 100 Hz
const int      MAX_ROWS  = 7000;        // 70 s at most (less if memory is short)
int maxRows = 0;                        // what really fits in memory
const int      LEAD_S    = 3;           // quiet time before "type g"
const uint32_t WARMUP_MS = 300000;      // 5 min

struct __attribute__((packed)) Row {   // packed: 15 bytes per row
  uint32_t t_us;                        // time since record start
  int16_t ax, ay, az;                   // raw MPU values
  int16_t L, R;                         // ToF mm, -1 = invalid
  uint8_t flags;                        // bit0 new L, bit1 new R, bit2 MPU ok
};
Row* rows = nullptr;
int nRows = 0;
uint32_t recT0 = 0, nextTick = 0;

VL53L1X tofL, tofR;
bool okL = false, okR = false, wireStarted = false;
uint32_t sensorsOnMs = 0;
int failL = 0, failR = 0;                // failed polls in a row per ToF sensor
int lastL = -1, lastR = -1;
bool newL = false, newR = false;

const char AXIS[3] = { 'X', 'Y', 'Z' };

// ---------------- sync input from the Uno (optional) ----------------
const int PIN_SYNC = 27;
volatile uint32_t syncEdgeUs = 0;
volatile bool syncNew = false;
portMUX_TYPE syncMux = portMUX_INITIALIZER_UNLOCKED;
void IRAM_ATTR onSync() {
  portENTER_CRITICAL_ISR(&syncMux);
  syncEdgeUs = micros(); syncNew = true;
  portEXIT_CRITICAL_ISR(&syncMux);
}

// ================================================================
//                         SMALL HELPERS
// ================================================================
void shutLow(int pin)  { pinMode(pin, OUTPUT); digitalWrite(pin, LOW); }
void shutHigh(int pin) { pinMode(pin, OUTPUT); digitalWrite(pin, HIGH); }

bool i2cPresent(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

void flushInput() {
  delay(50);
  while (Serial.available()) Serial.read();
}

// ================================================================
//                            MPU6050
// ================================================================
bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool startMpu() {
  mpuAddr = 0;
  if (i2cPresent(0x68)) mpuAddr = 0x68;
  else if (i2cPresent(0x69)) mpuAddr = 0x69;
  else return false;
  mpuWrite(0x6B, 0x00); delay(50);      // wake up
  mpuWrite(0x1A, 0x03);                 // low-pass filter about 44 Hz
  mpuWrite(0x1C, 0x00);                 // +-2 g
  return true;
}

bool mpuRead(int16_t& ax, int16_t& ay, int16_t& az) {
  if (!mpuAddr) return false;
  Wire.beginTransmission(mpuAddr);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(mpuAddr, (uint8_t)6) != 6) return false;
  uint8_t b[6];
  for (int i = 0; i < 6; i++) b[i] = Wire.read();
  ax = (int16_t)((b[0] << 8) | b[1]);
  ay = (int16_t)((b[2] << 8) | b[3]);
  az = (int16_t)((b[4] << 8) | b[5]);
  return true;
}

// ================================================================
//                          ToF SENSORS
// ================================================================
bool startTof(VL53L1X& s, uint8_t addr) {
  s.setTimeout(500);
  s.setAddress(ADDR_DEF);
  bool ok = s.init();
  if (!ok) { delay(100); ok = s.init(); }
  if (!ok) return false;
  s.setAddress(addr);
  s.setDistanceMode(VL53L1X::Short);
  s.setMeasurementTimingBudget(TOF_BUDGET_US);
  s.setROISize(ROI, ROI);
  s.startContinuous(TOF_PERIOD_MS);
  return true;
}

void startSensors() {
  okL = okR = false; failL = failR = 0;
  if (!wireStarted) {
    Wire.begin(PIN_SDA, PIN_SCL);
    Wire.setClock(100000);           // 100 kHz: slower but more robust with long cables near the motors
    Wire.setTimeOut(50);
    wireStarted = true;
  }
  shutLow(PIN_SHUT_L); shutLow(PIN_SHUT_R);
  delay(50);
  shutHigh(PIN_SHUT_L); delay(20);
  if (!i2cPresent(ADDR_DEF)) delay(300);
  okL = i2cPresent(ADDR_DEF) && startTof(tofL, ADDR_L);
  if (!okL) { shutLow(PIN_SHUT_L); delay(20); }
  shutHigh(PIN_SHUT_R); delay(20);
  if (!i2cPresent(ADDR_DEF)) delay(300);
  okR = i2cPresent(ADDR_DEF) && startTof(tofR, ADDR_R);
  if (!okR) { shutLow(PIN_SHUT_R); delay(20); }
  bool okM = startMpu();
  sensorsOnMs = millis();
  Serial.printf("Sensors: ToF left %s, ToF right %s, MPU %s",
                okL ? "OK" : "FAILED", okR ? "OK" : "FAILED", okM ? "OK" : "NOT FOUND");
  if (okM) Serial.printf(" (0x%02X)", mpuAddr);
  Serial.println();
  if (!okL || !okR) Serial.println("  -> a ToF sensor is missing: check its SHUT wire, then type r");
  if (!okM) Serial.println("  -> MPU missing: check SDA / SCL / 3V3 / GND, then type r (logging works without it)");
}

bool readTof(VL53L1X& t, int& mm) {
  t.read(false);
  if (t.ranging_data.range_status != VL53L1X::RangeValid) return false;
  mm = t.ranging_data.range_mm;
  return true;
}

// a ToF sensor that stops answering (unplugged lid, loose cable) is switched off after 20 failed
// polls, so it cannot slow down the logging (each failed I2C call costs time)
void pollTof() {
  int mm;
  if (okL) {
    bool rdy = tofL.dataReady();
    if (tofL.last_status != 0) { if (++failL > 20) { okL = false; lastL = -1; Serial.println("# > ToF left not answering - switched off (type r to restart)"); } }
    else { failL = 0; if (rdy) { lastL = readTof(tofL, mm) ? mm : -1; newL = true; } }
  }
  if (okR) {
    bool rdy = tofR.dataReady();
    if (tofR.last_status != 0) { if (++failR > 20) { okR = false; lastR = -1; Serial.println("# > ToF right not answering - switched off (type r to restart)"); } }
    else { failR = 0; if (rdy) { lastR = readTof(tofR, mm) ? mm : -1; newR = true; } }
  }
}

// ================================================================
//                     SAMPLING INTO MEMORY
// ================================================================
void startRows() {
  nRows = 0;
  newL = newR = false;
  recT0 = micros();
  nextTick = recT0;
}

// adds rows at 100 Hz for 'ms' milliseconds
void collectRows(uint32_t ms, bool progress) {
  uint32_t t0 = millis(), lastMsg = t0;
  while (millis() - t0 < ms && nRows < maxRows) {
    pollTof();
    uint32_t now = micros();
    if ((int32_t)(now - nextTick) >= 0) {
      if ((int32_t)(now - nextTick) > (int32_t)(5 * SAMPLE_US)) nextTick = now;   // fell behind: resync
      nextTick += SAMPLE_US;
      Row& r = rows[nRows];
      r.t_us = now - recT0;
      int16_t ax = 0, ay = 0, az = 0;
      bool okM = mpuRead(ax, ay, az);
      r.ax = ax; r.ay = ay; r.az = az;
      r.L = lastL; r.R = lastR;
      r.flags = (newL ? 1 : 0) | (newR ? 2 : 0) | (okM ? 4 : 0);
      newL = newR = false;
      nRows++;
    }
    if (progress && millis() - lastMsg >= 5000) {
      lastMsg = millis();
      Serial.printf("  %lu s left\n", (unsigned long)((ms - (millis() - t0)) / 1000));
    }
  }
}

// ================================================================
//                       RECORD + SEND CSV
// ================================================================
void dumpCsv(int seconds) {
  Serial.println("BEGIN_CSV");
  Serial.println("# CALM slosh logger v1");
  Serial.printf("# record %d s + %d s lead, %d rows, sensors on for %.1f min\n",
                seconds, LEAD_S, nRows, (millis() - sensorsOnMs) / 60000.0);
  Serial.printf("# ToF: Short, ROI %dx%d, budget %lu ms, period %lu ms, left %s, right %s\n",
                ROI, ROI, (unsigned long)(TOF_BUDGET_US / 1000), (unsigned long)TOF_PERIOD_MS,
                okL ? "OK" : "FAILED", okR ? "OK" : "FAILED");
  if (mpuAddr) Serial.printf("# MPU6050 0x%02X, +-2 g, low-pass 44 Hz, values in g\n", mpuAddr);
  else         Serial.println("# MPU not found: acceleration columns are 0");
  Serial.println("# left_new / right_new = 1 if the ToF value is a new reading in this row; -1 mm = invalid");
  Serial.println("t_ms,ax_g,ay_g,az_g,left_mm,left_new,right_mm,right_new");
  for (int i = 0; i < nRows; i++) {
    Row& r = rows[i];
    Serial.printf("%.1f,%.4f,%.4f,%.4f,%d,%d,%d,%d\n",
                  r.t_us / 1000.0, r.ax / MPU_LSB_PER_G, r.ay / MPU_LSB_PER_G, r.az / MPU_LSB_PER_G,
                  r.L, (r.flags & 1) ? 1 : 0, r.R, (r.flags & 2) ? 1 : 0);
  }
  Serial.println("END_CSV");
}

void recordRun(int seconds) {
  if (!rows) { Serial.println("No memory for recording - restart the ESP32."); return; }
  if (seconds < 5 || (seconds + LEAD_S) * 100 > maxRows) {
    Serial.printf("Seconds must be 5 ... %d. Example: rec 50\n", maxRows / 100 - LEAD_S);
    return;
  }
  if (!okL && !okR) { Serial.println("No ToF sensor running - type r."); return; }
  uint32_t on = millis() - sensorsOnMs;
  if (on < WARMUP_MS)
    Serial.printf("NOTE: sensors are on for only %.1f min (better 5 min).\n", on / 60000.0);
  flushInput();
  Serial.printf("RECORDING %d s. Keep the table still ...\n", seconds + LEAD_S);
  startRows();
  collectRows(LEAD_S * 1000, false);
  Serial.println(">>> NOW type g on the Uno <<<");
  collectRows(seconds * 1000, true);
  Serial.printf("Recording done (%d rows). Sending data, about 20 s ...\n", nRows);
  dumpCsv(seconds);
}

// ================================================================
//                 STREAM (long runs, e.g. the sweep)
// ================================================================
bool mpuOnly = false;                     // stream without reading the ToF sensors (motor test)
void streamRun(int seconds) {
  if (seconds < 5 || seconds > 1800) { Serial.println("Seconds must be 5 ... 1800. Example: stream 380"); return; }
  if (!okL && !okR && !mpuAddr) { Serial.println("No sensor running - type r."); return; }
  flushInput();
  Serial.printf("STREAMING %d s.  >>> NOW type sweep on the Uno <<<\n", seconds);
  Serial.println("BEGIN_CSV");
  Serial.println("# CALM slosh logger v1.6 (stream)");
  Serial.printf("# stream %d s, sensors on for %.1f min\n", seconds, (millis() - sensorsOnMs) / 60000.0);
  Serial.printf("# ToF: Short, ROI %dx%d, budget %lu ms, period %lu ms, left %s, right %s\n",
                ROI, ROI, (unsigned long)(TOF_BUDGET_US / 1000), (unsigned long)TOF_PERIOD_MS,
                okL ? "OK" : "FAILED", okR ? "OK" : "FAILED");
  if (mpuAddr) Serial.printf("# MPU6050 0x%02X, +-2 g, low-pass 44 Hz, values in g\n", mpuAddr);
  else         Serial.println("# MPU not found: acceleration columns are 0");
  Serial.println("# sync_us = time since the last rising edge of the Uno sync signal in microseconds (-1 = no edge since the last row)");
  Serial.println("t_ms,ax_g,ay_g,az_g,left_mm,left_new,right_mm,right_new,sync_us");
  newL = newR = false;
  portENTER_CRITICAL(&syncMux); syncNew = false; portEXIT_CRITICAL(&syncMux);
  recT0 = micros(); nextTick = recT0;
  uint32_t t0 = millis(), lastMsg = t0;
  char buf[120];
  if (mpuOnly) Serial.println("# MPU ONLY: ToF sensors not read (columns are -1)");
  while (millis() - t0 < (uint32_t)seconds * 1000UL) {
    if (!mpuOnly) pollTof();
    uint32_t now = micros();
    if ((int32_t)(now - nextTick) >= 0) {
      if ((int32_t)(now - nextTick) > (int32_t)(5 * SAMPLE_US)) nextTick = now;
      nextTick += SAMPLE_US;
      int16_t ax = 0, ay = 0, az = 0;
      mpuRead(ax, ay, az);
      long su = -1;
      portENTER_CRITICAL(&syncMux);
      if (syncNew) { su = (long)(now - syncEdgeUs); syncNew = false; }
      portEXIT_CRITICAL(&syncMux);
      int n = snprintf(buf, sizeof(buf), "%.1f,%.4f,%.4f,%.4f,%d,%d,%d,%d,%ld\n",
                       (now - recT0) / 1000.0, ax / MPU_LSB_PER_G, ay / MPU_LSB_PER_G, az / MPU_LSB_PER_G,
                       lastL, newL ? 1 : 0, lastR, newR ? 1 : 0, su);
      Serial.write((const uint8_t*)buf, n);
      newL = newR = false;
    }
    if (millis() - lastMsg >= 30000) {
      lastMsg = millis();
      Serial.printf("# > %lu s left\n", (unsigned long)(seconds - (millis() - t0) / 1000));
    }
    if (Serial.available()) { Serial.println("# > stopped early"); break; }
  }
  Serial.println("END_CSV");
}

// ================================================================
//                         AXIS CHECK
// ================================================================
float axisVal(const Row& r, int k) {
  return (k == 0 ? r.ax : (k == 1 ? r.ay : r.az)) / MPU_LSB_PER_G;
}

void axisCheck() {
  if (!mpuAddr) { Serial.println("MPU not found - check wiring, then type r."); return; }
  if (!rows) { Serial.println("No memory - restart the ESP32."); return; }
  flushInput();
  Serial.println("\nAXIS CHECK");
  Serial.println("  Keep everything still for 2 s ...");
  startRows();
  collectRows(2000, false);
  int nQuiet = nRows;
  Serial.println("  >>> NOW type g on the Uno  (a 2, n 4 works well) <<<");
  collectRows(12000, false);

  double mq[3] = {0, 0, 0}, sq[3] = {0, 0, 0}, sm[3] = {0, 0, 0};
  for (int i = 0; i < nQuiet; i++) for (int k = 0; k < 3; k++) mq[k] += axisVal(rows[i], k);
  for (int k = 0; k < 3; k++) mq[k] /= nQuiet;
  for (int i = 0; i < nQuiet; i++) for (int k = 0; k < 3; k++) { double d = axisVal(rows[i], k) - mq[k]; sq[k] += d * d; }
  for (int k = 0; k < 3; k++) sq[k] = sqrt(sq[k] / (nQuiet - 1));
  int nMove = nRows - nQuiet;
  for (int i = nQuiet; i < nRows; i++) for (int k = 0; k < 3; k++) { double d = axisVal(rows[i], k) - mq[k]; sm[k] += d * d; }
  for (int k = 0; k < 3; k++) sm[k] = sqrt(sm[k] / max(nMove, 1));

  Serial.println("\n  axis | still: mean g | still: noise g | during run: RMS g");
  for (int k = 0; k < 3; k++)
    Serial.printf("    %c  |   %+8.4f    |    %7.4f     |     %7.4f\n", AXIS[k], mq[k], sq[k], sm[k]);

  int g = 0;                                         // gravity axis = largest mean
  for (int k = 1; k < 3; k++) if (fabs(mq[k]) > fabs(mq[g])) g = k;
  Serial.printf("\n  GRAVITY: axis %c reads %+.2f g -> MPU +%c points %s\n",
                AXIS[g], mq[g], AXIS[g], mq[g] > 0 ? "UP" : "DOWN");

  int m = -1;                                        // motion axis = biggest RMS of the other two
  for (int k = 0; k < 3; k++) if (k != g && (m < 0 || sm[k] > sm[m])) m = k;
  if (sm[m] < 3 * sq[m]) {
    Serial.println("  MOTION: no clear motion found. Did the platform move? Try a bigger a on the Uno.");
    return;
  }
  float thr = max(5.0 * sq[m], 0.008);               // start of the motion
  int i0 = -1;
  for (int i = nQuiet; i < nRows; i++) if (fabs(axisVal(rows[i], m) - mq[m]) > thr) { i0 = i; break; }
  double s = 0;
  if (i0 >= 0) for (int i = i0; i < min(i0 + 12, nRows); i++) s += axisVal(rows[i], m) - mq[m];
  Serial.printf("  MOTION:  axis %c (%.1fx more than the other horizontal axis)\n",
                AXIS[m], sm[m] / max(sm[3 - g - m], 1e-6));
  if (i0 >= 0)
    Serial.printf("           MPU %c%c points in the direction the platform moves FIRST after g\n",
                  s > 0 ? '+' : '-', AXIS[m]);
  Serial.println("  -> write this down for the analysis and the report.");
}

// ================================================================
//                        LIVE / STATUS / HELP
// ================================================================
void live() {
  flushInput();
  Serial.println("\nLIVE. Any key stops.");
  Serial.println("   left mm | right mm |   ax g  |   ay g  |   az g");
  uint32_t last = 0;
  while (!Serial.available()) {
    pollTof();
    if (millis() - last >= 250) {
      last = millis();
      int16_t ax = 0, ay = 0, az = 0;
      bool okM = mpuRead(ax, ay, az);
      if (lastL >= 0) Serial.printf("   %7d |", lastL); else Serial.print("       --- |");
      if (lastR >= 0) Serial.printf(" %8d |", lastR); else Serial.print("      --- |");
      if (okM) Serial.printf(" %+7.3f | %+7.3f | %+7.3f\n", ax / MPU_LSB_PER_G, ay / MPU_LSB_PER_G, az / MPU_LSB_PER_G);
      else     Serial.println("     --- |     --- |     ---");
    }
    delay(1);
  }
  flushInput();
  Serial.println("Live stopped.");
}

void status() {
  Serial.printf("\nToF left %s, ToF right %s, MPU %s, sensors on for %.1f min, memory %s\n",
                okL ? "OK" : "FAILED", okR ? "OK" : "FAILED", mpuAddr ? "OK" : "NOT FOUND",
                (millis() - sensorsOnMs) / 60000.0, rows ? "OK" : "MISSING");
}

void help() {
  Serial.println("\nCOMMANDS");
  Serial.println("  c          axis check (then type g on the Uno when asked)");
  Serial.println("  l          live values");
  Serial.println("  rec <s>    record s seconds and send CSV (normally started by log_run.ps1)");
  Serial.println("  stream <s> send CSV live for s seconds (log_run.ps1 -Stream); 'stream <s> mpu' = MPU only");
  Serial.println("  s          status");
  Serial.println("  r          restart the sensors");
  Serial.println("  ?          this help");
}

// ================================================================
//                       COMMANDS / SETUP / LOOP
// ================================================================
void handle(String line) {
  line.trim();
  if (line.length() == 0) return;
  if (line.startsWith("stream")) {
    String arg = line.substring(6); arg.trim();
    mpuOnly = arg.indexOf("mpu") >= 0;
    if (mpuOnly) { lastL = lastR = -1; }
    streamRun(arg.length() && isDigit(arg.charAt(0)) ? arg.toInt() : 380);
    mpuOnly = false;
    return;
  }
  if (line.startsWith("rec")) {
    String arg = line.substring(3); arg.trim();
    recordRun(arg.length() ? arg.toInt() : 50);
    return;
  }
  switch (line.charAt(0)) {
    case 'c': axisCheck(); break;
    case 'l': live(); break;
    case 's': status(); break;
    case 'r': startSensors(); break;
    case '?': help(); break;
    default: Serial.println("Unknown command - type ? for help.");
  }
}

void setup() {
  Serial.begin(115200);
  esp_log_level_set("i2c.master", ESP_LOG_NONE);     // no I2C error spam in the data stream
  esp_log_level_set("i2c", ESP_LOG_NONE);
  delay(500);
  Serial.println("\n=== SLOSH RIG - DATA LOGGER  v1.6 ===");
  pinMode(PIN_SYNC, INPUT_PULLDOWN);
  attachInterrupt(digitalPinToInterrupt(PIN_SYNC), onSync, RISING);
  // take as many rows as fit in the largest free memory block (keep 16 kB free)
  size_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
  long fit = ((long)largest - 16384) / (long)sizeof(Row);
  maxRows = (int)constrain(fit, 0L, (long)MAX_ROWS);
  rows = maxRows > 0 ? (Row*)malloc(sizeof(Row) * maxRows) : nullptr;
  if (!rows) { maxRows = 0; Serial.println("ERROR: not enough memory for recording."); }
  else Serial.printf("Memory: %d rows = up to %d s per recording\n", maxRows, maxRows / 100 - LEAD_S);
  startSensors();
  help();
  Serial.println("\nWait 5 min (warm-up). First time: type c for the axis check.");
}

void loop() {
  if (Serial.available()) handle(Serial.readStringUntil('\n'));
}
