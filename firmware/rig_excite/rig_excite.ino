/*
  =====================================================================
   SLOSH RIG - EXCITATION (FREE DECAY + SWEEP)      rig_excite.ino  v1.6
   Arduino Uno + CNC Shield V3, 3x NEMA 17 (X, Y, Z run identically)
   Jonk Fuerscher 2027                                       2026-11-15
  =====================================================================
  WHAT IT DOES
    Shakes the tank sideways for a few cycles near the slosh frequency,
    then stops and HOLDS the platform still, so the slosh can die out
    freely (free decay -> damping ratio and frequency).
    Motion: x(t) = A * (1 - cos(2*pi*f*t))  for N full cycles
      -> starts and ends at rest, at the start position, no jolt.
      -> total travel = 2*A (one side only): start in the middle of the rails.

  SERIAL MONITOR: 115200 baud, line ending "Newline"

  COMMANDS
    f <Hz>      excitation frequency     (default 2.05 = simulated slosh frequency)
    a <mm>      amplitude A              (default 1.5 mm -> 3 mm travel)
    n <cycles>  number of cycles         (default 4)
    g           GO: 3 s countdown, shake, stop, hold (free decay)
    sweep       frequency sweep for the Bode plot: 1.80 -> 3.40 Hz in 0.05 Hz steps,
                20 s per step, amplitude = a, about 11 min (start the ESP32 stream first)
                STANDARD PROFILE for all cartridges: a 2
    rig f1 f2 df s   motor test (Bode plot of the drive) WITHOUT the tank, e.g. "rig 1 4 0.25 8";
                refuses if the step rate or the acceleration (6 m/s^2) would be too high.
                Pin A3 (CoolEn) gives a sync square wave - to the ESP32 only through a 1k/2k divider
                (during the run) any key = emergency stop
    h           return slowly to the start position
    e / d       motors on (hold) / motors off
    ?           help
*/

#include <Arduino.h>
#include <math.h>

// ---------------- rig settings (same as rig_test_procedure.ino) ----------------
const float STEPS_PER_MM = 31.83;     // 1/16 microstepping, pinion pitch diameter 32 mm
const bool  INVERT_X = true;          // X motor is mounted the other way
const bool  INVERT_Y = false;
const bool  INVERT_Z = false;

// CNC Shield V3 pins
const int PIN_STEP_X = 2, PIN_STEP_Y = 3, PIN_STEP_Z = 4;   // = PD2, PD3, PD4
const int PIN_DIR_X  = 5, PIN_DIR_Y  = 6, PIN_DIR_Z  = 7;
const int PIN_ENABLE = 8;                                   // LOW = motors on
const uint8_t STEP_MASK = (1 << 2) | (1 << 3) | (1 << 4);   // all three step pins at once

// ---------------- limits ----------------
const float MAX_STEP_RATE = 2500.0;   // steps/s, above this steps can get lost
const float MAX_AMP_MM    = 15.0;
const float HOME_RATE     = 400.0;    // steps/s when returning slowly

// ---------------- test settings (change with commands) ----------------
float freqHz = 2.05;
float ampMM  = 1.5;
int   cycles = 4;

long pos = 0;          // position in steps from the start position
bool dirFwd = true;

// ================================================================
//                       MOTOR HELPERS
// ================================================================
void setDir(bool fwd) {
  digitalWrite(PIN_DIR_X, fwd ^ INVERT_X);
  digitalWrite(PIN_DIR_Y, fwd ^ INVERT_Y);
  digitalWrite(PIN_DIR_Z, fwd ^ INVERT_Z);
  dirFwd = fwd;
  delayMicroseconds(5);              // driver needs a moment after a direction change
}

void stepAll() {                     // one step on all three motors at the same moment
  PORTD |= STEP_MASK;
  delayMicroseconds(4);
  PORTD &= ~STEP_MASK;
  pos += dirFwd ? 1 : -1;
}

void motorsOn(bool on) {
  digitalWrite(PIN_ENABLE, on ? LOW : HIGH);
  if (on) Serial.println(F("Motors ON (holding).")); else Serial.println(F("Motors OFF (platform can move freely)."));
}

void flushInput() {
  delay(20);
  while (Serial.available()) Serial.read();
}

// ================================================================
//                     RETURN TO START
// ================================================================
void goHome() {
  if (pos == 0) { Serial.println(F("Already at the start position.")); return; }
  Serial.print(F("Returning ")); Serial.print(pos / STEPS_PER_MM, 2); Serial.println(F(" mm to start ..."));
  setDir(pos < 0);
  unsigned long dt = (unsigned long)(1e6 / HOME_RATE);
  while (pos != 0) {
    stepAll();
    delayMicroseconds(dt);
  }
  Serial.println(F("At start position."));
}

// ================================================================
//                       EXCITATION RUN
// ================================================================
void runExcitation() {
  long ampSteps = lround(ampMM * STEPS_PER_MM);
  float w = 2.0 * PI * freqHz;
  float peakRate = ampSteps * w;                 // highest step rate in the motion
  float T = cycles / freqHz;

  if (pos != 0) { Serial.println(F("Not at the start position - type h first.")); return; }
  if (peakRate > MAX_STEP_RATE) {
    Serial.print(F("Too fast: ")); Serial.print(peakRate, 0);
    Serial.println(F(" steps/s needed. Lower a or f."));
    return;
  }

  Serial.println();
  Serial.print(F("RUN: f = ")); Serial.print(freqHz, 3);
  Serial.print(F(" Hz, A = ")); Serial.print(ampMM, 2);
  Serial.print(F(" mm (travel ")); Serial.print(2 * ampMM, 2);
  Serial.print(F(" mm), ")); Serial.print(cycles); Serial.print(F(" cycles, "));
  Serial.print(T, 2); Serial.println(F(" s"));
  Serial.println(F("Any key = emergency stop."));

  motorsOn(true);
  for (int i = 3; i > 0; i--) { Serial.print(i); Serial.print(F("... ")); delay(1000); }
  Serial.println(F("GO"));
  flushInput();

  setDir(true);
  bool aborted = false;
  unsigned long t0 = micros();

  while (true) {
    float t = (micros() - t0) * 1e-6;
    if (t >= T) break;
    long target = lround(ampSteps * (1.0 - cos(w * t)));
    if (target != pos) {
      bool fwd = target > pos;
      if (fwd != dirFwd) setDir(fwd);
      stepAll();
    }
    if (Serial.available()) { aborted = true; break; }
  }
  unsigned long tStop = (micros() - t0) / 1000;

  if (aborted) {
    Serial.println(F("EMERGENCY STOP. Motors hold. Type h to return to start."));
    flushInput();
    return;
  }

  // the motion ends at the start position; correct the last 1-2 steps slowly
  if (pos != 0) {
    setDir(pos < 0);
    while (pos != 0) { stepAll(); delayMicroseconds(2000); }
  }

  Serial.print(F("STOP at t = ")); Serial.print(tStop); Serial.println(F(" ms after GO."));
  Serial.println(F("Platform is HOLDING. Let the water decay. Don't touch the table."));
}

// ================================================================
//                FREQUENCY SWEEP (BODE PLOT)
// ================================================================
// x(t) = A * env(t) * sin(phase),  phase grows with the current frequency (no jump between steps)
const float SW_F1 = 1.80, SW_F2 = 3.40, SW_DF = 0.05;
const float SW_DWELL = 20.0;          // s per frequency step (10 s to settle + 10 s measured)
const float SW_RAMP  = 2.0;           // s soft start and soft stop

// ---------------- rig test (motor Bode plot) ----------------
const int   PIN_SYNC = A3;            // sync square wave for the ESP32 (CNC Shield pin "CoolEn"), HIGH in the first half of every cycle
                                      // 5 V! connect to the ESP32 only through a voltage divider (1 kOhm + 2 kOhm)
const float MAX_ACC = 6.0;            // m/s^2: safety limit for the platform acceleration (a * w^2)
bool syncHi = false;

// stepped sine: x(t) = A * env(t) * sin(phase), f1 -> f2 in steps of df, dwell seconds per step
void runSteppedSine(float f1, float f2, float df, float dwell, const char* label) {
  int nSteps = (int)((f2 - f1) / df + 0.5) + 1;
  float fLast = f1 + (nSteps - 1) * df;
  float total = 2 * SW_RAMP + nSteps * dwell;
  long ampSteps = lround(ampMM * STEPS_PER_MM);
  float peakRate = ampSteps * 2.0 * PI * fLast;
  float peakAcc = ampMM / 1000.0 * (2.0 * PI * fLast) * (2.0 * PI * fLast);

  if (pos != 0) { Serial.println(F("Not at the start position - type h first.")); return; }
  if (peakRate > MAX_STEP_RATE) {
    Serial.print(F("Too fast: ")); Serial.print(peakRate, 0);
    Serial.println(F(" steps/s needed at the highest frequency. Lower a or the end frequency."));
    return;
  }
  if (peakAcc > MAX_ACC) {
    Serial.print(F("Too hard: ")); Serial.print(peakAcc, 1);
    Serial.print(F(" m/s^2 at the highest frequency (limit ")); Serial.print(MAX_ACC, 1);
    Serial.println(F("). Lower a or the end frequency."));
    return;
  }
  Serial.println();
  Serial.print(label); Serial.print(F(": ")); Serial.print(f1, 2); Serial.print(F(" -> ")); Serial.print(fLast, 2);
  Serial.print(F(" Hz, ")); Serial.print(nSteps); Serial.print(F(" steps of ")); Serial.print(dwell, 0);
  Serial.print(F(" s, A = +-")); Serial.print(ampMM, 2); Serial.print(F(" mm, max ")); Serial.print(peakRate, 0);
  Serial.print(F(" steps/s, max ")); Serial.print(peakAcc, 2); Serial.print(F(" m/s^2, total "));
  Serial.print(total, 0); Serial.println(F(" s"));
  Serial.println(F("Any key = emergency stop."));

  motorsOn(true);
  for (int i = 3; i > 0; i--) { Serial.print(i); Serial.print(F("... ")); delay(1000); }
  Serial.println(F("GO"));
  flushInput();

  float phase = 0;
  int cur = -1;
  bool aborted = false;
  unsigned long t0 = micros(), tPrev = t0;
  setDir(true);

  while (true) {
    unsigned long now = micros();
    float t = (now - t0) * 1e-6;
    if (t >= total) break;
    float dt = (now - tPrev) * 1e-6;
    tPrev = now;
    float f, env;
    float tm = t - SW_RAMP;
    if (t < SW_RAMP) {                                  // soft start
      f = f1; env = 0.5 * (1 - cos(PI * t / SW_RAMP));
    } else if (tm < nSteps * dwell) {                   // frequency steps
      int k = (int)(tm / dwell);
      f = f1 + k * df; env = 1.0;
      if (k != cur) {
        cur = k;
        Serial.print(F("step ")); Serial.print(k + 1); Serial.print(F("/")); Serial.print(nSteps);
        Serial.print(F(": ")); Serial.print(f, 2); Serial.println(F(" Hz"));
      }
    } else {                                            // soft stop
      f = fLast;
      float tr = tm - nSteps * dwell;
      env = 0.5 * (1 + cos(PI * tr / SW_RAMP));
    }
    phase += 2 * PI * f * dt;
    if (phase > 2 * PI) phase -= 2 * PI;
    bool hi = phase < PI;                               // sync: rising edge = start of a cycle (x = 0, moving +)
    if (hi != syncHi) { syncHi = hi; digitalWrite(PIN_SYNC, hi ? HIGH : LOW); }
    long target = lround(ampSteps * env * sin(phase));
    if (target != pos) {
      bool fwd = target > pos;
      if (fwd != dirFwd) setDir(fwd);
      stepAll();
    }
    if (Serial.available()) { aborted = true; break; }
  }
  digitalWrite(PIN_SYNC, LOW); syncHi = false;

  if (aborted) {
    Serial.println(F("EMERGENCY STOP. Motors hold. Type h to return to start."));
    flushInput();
    return;
  }
  if (pos != 0) {
    setDir(pos < 0);
    while (pos != 0) { stepAll(); delayMicroseconds(2000); }
  }
  Serial.print(label); Serial.println(F(" DONE. Platform holding at the start position."));
}

// ---------------- rigtest: whole motor Bode plot in one run (no tank) ----------------
// 21 frequencies 1-12 Hz, 10 s each, constant acceleration 2 m/s^2 (amplitude capped at a),
// frequency and amplitude change only at a zero crossing of the motion (no jumps). About 3.6 min.
const float RT_F[] = {1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5, 2.75, 3.0, 3.5, 4.0, 4.5, 5.0, 5.5, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0};
const int   RT_N = sizeof(RT_F) / sizeof(RT_F[0]);
const float RT_ACC = 2.0;             // m/s^2 (one third of the safety limit)
const float RT_DWELL = 10.0;

float rtAmp(float f) {                // mm
  float w = 2 * PI * f;
  float a = RT_ACC / (w * w) * 1000.0;
  return a < ampMM ? a : ampMM;
}

void runRigTest() {
  float maxRate = 0;
  for (int i = 0; i < RT_N; i++) { float r = rtAmp(RT_F[i]) * STEPS_PER_MM * 2 * PI * RT_F[i]; if (r > maxRate) maxRate = r; }
  float total = 2 * SW_RAMP + RT_N * RT_DWELL;
  if (pos != 0) { Serial.println(F("Not at the start position - type h first.")); return; }
  if (maxRate > MAX_STEP_RATE) { Serial.println(F("Step rate too high - lower a.")); return; }
  Serial.println();
  Serial.print(F("RIGTEST: 1 -> 12 Hz, ")); Serial.print(RT_N); Serial.print(F(" steps of 10 s, acceleration "));
  Serial.print(RT_ACC, 1); Serial.print(F(" m/s^2, amplitude max ")); Serial.print(ampMM, 2);
  Serial.print(F(" mm, max ")); Serial.print(maxRate, 0); Serial.print(F(" steps/s, about ")); Serial.print(total, 0); Serial.println(F(" s"));
  Serial.println(F("NO TANK on the platform. Any key = emergency stop."));
  motorsOn(true);
  for (int i = 3; i > 0; i--) { Serial.print(i); Serial.print(F("... ")); delay(1000); }
  Serial.println(F("GO"));
  flushInput();

  int k = 0; float f = RT_F[0], amp = rtAmp(f);
  float phase = 0; bool aborted = false;
  unsigned long t0 = micros(), tPrev = t0;
  setDir(true);
  Serial.print(F("step 1/")); Serial.print(RT_N); Serial.print(F(": ")); Serial.print(f, 2); Serial.println(F(" Hz"));
  while (true) {
    unsigned long now = micros();
    float t = (now - t0) * 1e-6;
    if (t >= total + 1.0 / f) break;
    float dt = (now - tPrev) * 1e-6; tPrev = now;
    float tm = t - SW_RAMP;
    int want = (tm < 0) ? 0 : (int)(tm / RT_DWELL);
    if (want > RT_N - 1) want = RT_N - 1;
    float env = 1.0;
    if (t < SW_RAMP) env = 0.5 * (1 - cos(PI * t / SW_RAMP));
    else if (tm >= RT_N * RT_DWELL) { float tr = tm - RT_N * RT_DWELL; env = (tr < SW_RAMP) ? 0.5 * (1 + cos(PI * tr / SW_RAMP)) : 0.0; }
    phase += 2 * PI * f * dt;
    if (phase >= 2 * PI) {                               // zero crossing: only here change frequency / amplitude
      phase -= 2 * PI;
      if (want != k) {
        k = want; f = RT_F[k]; amp = rtAmp(f);
        Serial.print(F("step ")); Serial.print(k + 1); Serial.print(F("/")); Serial.print(RT_N);
        Serial.print(F(": ")); Serial.print(f, 2); Serial.print(F(" Hz, A ")); Serial.print(amp, 3); Serial.println(F(" mm"));
      }
    }
    bool hi = phase < PI;
    if (hi != syncHi) { syncHi = hi; digitalWrite(PIN_SYNC, hi ? HIGH : LOW); }
    long target = lround(amp * STEPS_PER_MM * env * sin(phase));
    if (target != pos) {
      bool fwd = target > pos;
      if (fwd != dirFwd) setDir(fwd);
      stepAll();
    }
    if (Serial.available()) { aborted = true; break; }
  }
  digitalWrite(PIN_SYNC, LOW); syncHi = false;
  if (aborted) { Serial.println(F("EMERGENCY STOP. Motors hold. Type h to return to start.")); flushInput(); return; }
  if (pos != 0) { setDir(pos < 0); while (pos != 0) { stepAll(); delayMicroseconds(2000); } }
  Serial.println(F("RIGTEST DONE. Platform holding at the start position."));
}

void runSweep() { runSteppedSine(SW_F1, SW_F2, SW_DF, SW_DWELL, "SWEEP"); }

// "rig f1 f2 df dwell", e.g. "rig 1 4 0.25 8"
void runRig(String args) {
  float v[4] = {0, 0, 0, 0};
  int n = 0;
  args.trim();
  while (args.length() > 0 && n < 4) {
    int sp = args.indexOf(' ');
    String tok = (sp < 0) ? args : args.substring(0, sp);
    v[n++] = tok.toFloat();
    if (sp < 0) break;
    args = args.substring(sp + 1); args.trim();
  }
  if (n < 4 || v[0] < 0.5 || v[1] <= v[0] || v[1] > 15 || v[2] < 0.05 || v[2] > 2 || v[3] < 3 || v[3] > 60) {
    Serial.println(F("Use: rig <f start> <f end> <step> <seconds per step>   e.g.  rig 1 4 0.25 8"));
    return;
  }
  runSteppedSine(v[0], v[1], v[2], v[3], "RIG TEST");
}

// ================================================================
//                       COMMANDS / SETUP / LOOP
// ================================================================
void help() {
  Serial.println(F("\nCOMMANDS"));
  Serial.print(F("  f <Hz>      frequency           now ")); Serial.print(freqHz, 3); Serial.println(F(" Hz"));
  Serial.print(F("  a <mm>      amplitude A         now ")); Serial.print(ampMM, 2);
  Serial.print(F(" mm (travel ")); Serial.print(2 * ampMM, 2); Serial.println(F(" mm)"));
  Serial.print(F("  n <cycles>  number of cycles    now ")); Serial.println(cycles);
  Serial.println(F("  g           GO (3 s countdown), free decay"));
  Serial.println(F("  sweep       frequency sweep 1.80-3.40 Hz, about 11 min (standard: a 2)"));
  Serial.println(F("  rig f1 f2 df s   motor test without the tank, e.g. rig 1 4 0.25 8 (uses a)"));
  Serial.println(F("  rigtest     whole motor test 1-12 Hz in one run, about 4 min (no tank, a 2)"));
  Serial.println(F("  h           return slowly to start"));
  Serial.println(F("  e / d       motors on / off"));
  Serial.println(F("  ?           this help"));
}

void handle(String line) {
  line.trim();
  if (line.length() == 0) return;
  if (line.startsWith("sweep")) { runSweep(); return; }
  if (line.startsWith("rigtest")) { runRigTest(); return; }
  if (line.startsWith("rig")) { runRig(line.substring(3)); return; }
  char c = line.charAt(0);
  String arg = line.substring(1);
  arg.trim();
  float v = arg.toFloat();

  switch (c) {
    case 'f':
      if (v < 0.5 || v > 5.0) { Serial.println(F("Example: f 2.05")); break; }
      freqHz = v; Serial.print(F("f = ")); Serial.print(freqHz, 3); Serial.println(F(" Hz"));
      break;
    case 'a':
      if (v <= 0 || v > MAX_AMP_MM) { Serial.println(F("Example: a 1.5")); break; }
      ampMM = v; Serial.print(F("A = ")); Serial.print(ampMM, 2); Serial.println(F(" mm"));
      break;
    case 'n':
      if ((int)v < 1 || (int)v > 20) { Serial.println(F("Example: n 4")); break; }
      cycles = (int)v; Serial.print(F("cycles = ")); Serial.println(cycles);
      break;
    case 'g': runExcitation(); break;
    case 'h': goHome(); break;
    case 'e': motorsOn(true); break;
    case 'd': motorsOn(false); break;
    case '?': help(); break;
    default: Serial.println(F("Unknown command - type ? for help."));
  }
}

void setup() {
  pinMode(PIN_STEP_X, OUTPUT); pinMode(PIN_STEP_Y, OUTPUT); pinMode(PIN_STEP_Z, OUTPUT);
  pinMode(PIN_DIR_X, OUTPUT);  pinMode(PIN_DIR_Y, OUTPUT);  pinMode(PIN_DIR_Z, OUTPUT);
  pinMode(PIN_ENABLE, OUTPUT);
  pinMode(PIN_SYNC, OUTPUT); digitalWrite(PIN_SYNC, LOW);
  Serial.begin(115200);
  delay(300);
  Serial.println(F("\n=== SLOSH RIG - EXCITATION  v1.6 ==="));
  motorsOn(true);
  setDir(true);
  help();
  Serial.println(F("\nPut the platform in the MIDDLE of the rails, then type g."));
}

void loop() {
  if (Serial.available()) handle(Serial.readStringUntil('\n'));
}
