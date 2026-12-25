// Team Genesis | Teensy 4.0 (16-sensor LFS-16A, 9.5cm lever arm) port of ESP32 16cm controller.
// USB type Serial. Optional dashboard in Tuner.html. No USB needed for buttons.
// CAL on background beside line, RUN starts or stops, STOP always inhibits motion.
// Green: three quick flashes once at boot, then a slow idle heartbeat.
// Repeating groups: 2 turn timeout, 4 STOP input, 5 RUN cancelled motion,
// 6 calibration rejected (previous ranges kept, retry CAL).
// Rapid continuous blink = calibration, steady = running. Orange = drive commanded.
// Finish: green toggles every 200 ms until the next command.
#include <Arduino.h>
#include <EEPROM.h>
struct Settings;  // Arduino generates the settingsHash prototype above the definition.

// ================= TEENSY 4.0 PIN DEFINITIONS =================
constexpr int LED_PIN   = 16;
constexpr int DRIVE_LED = 13;
constexpr int SW1 = 17, SW2 = 10, SW3 = 8;  // RUN, CAL, STOP
constexpr int M1_IN1 = 2, M1_IN2 = 3;       // Left forward / reverse
constexpr int M2_IN3 = 4, M2_IN4 = 5;       // Right forward / reverse
constexpr int MUX_ADDR[4] = {14, 15, 20, 21};
constexpr int SIG_PIN = A4;

// Sample alternating positions along the 14-element steering arc, preserving
// both edges and the centre pair. Axial channels 7 and 8 are off this arc.
// The second eight channels (indices 8..15) are used only for finish confirmation.
constexpr int CHANNEL[16] = {0, 2, 4, 6, 9, 11, 13, 15, 1, 3, 5, 10, 12, 14, 7, 8};

// ================= ENUMS =================
enum PriorityMode : int {
  PRIORITY_NONE  = 0,  // S -> L -> R -> B (pure line follower, turns at L-corners)
  PRIORITY_LEFT  = 1,  // L -> S -> R -> B (Left-Hand Rule)
  PRIORITY_RIGHT = 2   // R -> S -> L -> B (Right-Hand Rule)
};

enum TrackMode : int {
  MODE_BLACK_ON_WHITE = 0,
  MODE_WHITE_ON_BLACK = 1
};

enum RunState : int {
  STATE_FOLLOW         = 0,  // Pololu follow_segment(): PD + adaptive speed
  STATE_SCAN_JUNCTION  = 1,  // Brief forward scan to catch skewed T / + crosses
  STATE_INCH_TO_AXLE   = 2,  // Advance 9.5cm lever arm so wheel axle sits on intersection / dead-end
  STATE_PRE_BRAKE      = 3,  // DRV8833 short-brake before pivoting
  STATE_TURN_LEAVE     = 4,  // Pivot until center sensors physically clear straight line
  STATE_TURN_FIND      = 5,  // Pivot until leading inner sensor catches target branch
  STATE_TURN_BRAKE     = 6   // DRV8833 short-brake to land dead-center on target line
};

// ================= TUNABLE PARAMETERS (9.5cm LEVER ARM, SAVED TO EEPROM) =================
float Kp             = 1.65f;                // Scaled up from 1.15 (16cm) for 9.5cm lever arm
float Ki             = 0.00f;
float Kd             = 14.50f;               // Scaled up from 12.0 (16cm) for reduced geometric lookahead
int   baseSpeed      = 155;                  // Straightaway PWM (0..255)
float curveSlow      = 0.40f;                // Adaptive corner slowdown (PWM dropped per |err| unit)
int   maxSpeed       = 225;                  // Upper PWM clamp (0..255)
int   minSpeed       = -200;                 // Lower PWM clamp (-255..0, allows active reverse in PD)
int   turnSpeed      = 145;                  // Stationary tank-turn PWM
int   inchMs         = 145;                  // Time at INCH_SPEED to advance 9.5cm to wheel axle (ms)
int   calSpeed       = 115;                  // Circular auto-calibration spin speed
int   priority       = PRIORITY_LEFT;        // 0=None, 1=Left, 2=Right
int   trackMode      = MODE_WHITE_ON_BLACK;  // 0=Black on White, 1=White on Black
bool  blackReadsHigh = true;                 // Physical sensor trait (auto-detected by Auto-Cal)

// ================= POLOLU QTR & STATE-MACHINE CONSTANTS =================
const int  NOISE_THRESH        = 60;    // QTR noise floor (0..1000) excluded from weighted sum
const int  ONLINE_THRESH       = 250;   // QTR presence threshold: any sensor >= 250 means on-line
const int  ACTIVE_THRESH       = 550;   // Solid line detection for junctions & turn capture
const int  LOST_CONFIRM_CYCLES = 2;     // 2 x 4ms = 8ms confirm before axle-aligned U-turn
const int  MIN_VALID_SPAN      = 100;   // Minimum ADC range for healthy calibration

// 16-sensor finish-pad stopping constants (scaled for 9.5cm geometry)
const int      FINISH_WHITE        = 600;  // All 16 sensors >= 600 indicates solid finish pad
const uint32_t FINISH_CONFIRM_MS   = 100;  // Sustained 16-sensor coverage (> normal crossing)
const uint32_t FINISH_MIN_PROBE_MS = 135;
const uint32_t FINISH_MAX_PROBE_MS = 190;
const uint32_t FINISH_BRAKE_MS     = 20;   // Short active brake before coasting at finish

const int           INCH_SPEED           = 115;   // Fixed slow speed (~55cm/s) for 9.5cm axle alignment
const unsigned long SCAN_JUNCTION_MS     = 30;    // Side-scan window to catch skewed crosses
const unsigned long STRAIGHT_CHECK_MS    = 55;    // Earliest ms in INCH to confirm straight after branch clears
const unsigned long PRE_BRAKE_MS         = 40;    // DRV8833 active short-brake before spin
const unsigned long UTURN_PRE_BRAKE_MS   = 50;    // Firmer stop on straight dead-ends
const unsigned long TURN_KICK_MS         = 35;    // Brief torque kick to break wheel stiction
const int           TURN_KICK_BOOST      = 35;    // Extra PWM during kick
const unsigned long TURN_MIN_LEAVE_MS    = 40;    // Minimum spin before exiting STATE_TURN_LEAVE
const unsigned long UTURN_MIN_LEAVE_MS   = 90;    // Minimum blind spin on U-turns
const unsigned long TURN_MAX_LEAVE_MS    = 280;   // Safety fallback if center never clears
const unsigned long TURN_BRAKE_MS        = 40;    // DRV8833 short-brake upon catching line
const unsigned long SPIN_TIMEOUT_MS      = 1600;  // Safety stop if lifted off track
const unsigned long JUNCTION_COOLDOWN_MS = 200;   // Prevents re-triggering the same junction

const unsigned long LOOP_PERIOD_US = 4000;  // Deterministic 250 Hz control loop
const unsigned long CAL_CANVAS_MS  = 400;   // Phase 1: stationary canvas baseline
const unsigned long CAL_CW_MS      = 2000;  // Phase 2: CW spin across line
const unsigned long CAL_TOTAL_MS   = 3600;  // Phase 3: CCW spin back

// ================= RUNTIME STATE =================
bool isRunning      = false;
bool isCalibrating  = false;

// Finish-pad state
bool     finishArmed         = false;
bool     checkingFinish      = false;
bool     finished            = false;
bool     finishBraking       = false;
uint8_t  finishMissCount     = 0;
uint32_t finishStartMs       = 0;
uint32_t finishLastMs        = 0;
uint32_t forwardProbeStartMs = 0;

RunState      runState            = STATE_FOLLOW;
unsigned long stateStartMs        = 0;
unsigned long junctionCooldownEnd = 0;
bool          foundLeft           = false;
bool          foundRight          = false;
bool          foundStraight       = false;
int           turnDir             = 0;      // -1 = Left (CCW), +1 = Right (CW)
bool          turnIsUTurn         = false;
int           lostCount           = 0;

// 8-frame ring buffer of recent valid errors (curve-drift vs. dead-end classifier)
const int ERR_HIST_LEN = 8;
float errHist[ERR_HIST_LEN] = {0};
int   errHistIdx   = 0;
int   errHistCount = 0;

unsigned long calStartMs = 0;
unsigned long lastCalMs  = 0;
unsigned long lastLoopUs = 0;
unsigned long lastLedMs  = 0;

// 16-sensor calibration & readings
int    sRaw[16]  = {0};
int    sNorm[16] = {0};  // 0 (canvas) to 1000 (active line)
int    sMin[16]  = {150,150,150,150,150,150,150,150,150,150,150,150,150,150,150,150};
int    sMax[16]  = {850,850,850,850,850,850,850,850,850,850,850,850,850,850,850,850};
long   canvasSum[16] = {0};
int    canvasSamples = 0;
int    calCounter    = 0;
String calNote       = "Not calibrated yet";

float lastError  = 0.0f;
float integral   = 0.0f;
float currentErr = 0.0f;
int   curLeft    = 0;
int   curRight   = 0;

// Sample every pass. One event per press, even if the contacts bounce on
// release. A button held at boot or during STOP must be released first.
struct Button {
  bool low = false;
  bool armed = false;
  uint32_t changedUs = 0;

  bool sample(bool pressed, uint32_t now, bool inhibited) {
    if (low != pressed) {
      low = pressed;
      changedUs = now;
    }
    if (inhibited) {
      armed = false;
      changedUs = now;
      return false;
    }
    uint32_t age = now - changedUs;
    if (!low && age >= 50000) armed = true;
    if (!armed || !low || age < 4000) return false;
    armed = false;
    return true;
  }
};
Button   runKey, calKey;
uint8_t  idleCode    = 1;
uint32_t idleStartMs = 0;
int previousMin[16], previousMax[16];

void showIdle(uint8_t code) {
  idleCode = code;
  idleStartMs = millis();
}

void updateIdleLED() {
  if (isRunning || isCalibrating) return;
  uint32_t age = millis() - idleStartMs;
  if (finished) {
    digitalWrite(LED_PIN, (age / 200u) % 2 == 0);
    return;
  }
  if (idleCode == 3) {
    if (age < 1000) {
      digitalWrite(LED_PIN, age < 600 && age % 200 < 100);
      return;
    }
    showIdle(1);
    age = 0;
  }
  if (idleCode == 1) {
    digitalWrite(LED_PIN, age % 1000 < 500);
    return;
  }
  uint32_t phase = age % (idleCode * 300u + 700u);
  digitalWrite(LED_PIN, phase < idleCode * 300u && phase % 300u < 130u);
}

bool effectiveLineHigh() {
  return (trackMode == MODE_BLACK_ON_WHITE) ? blackReadsHigh : !blackReadsHigh;
}

// ================= DRV8833 SLOW-DECAY (DRIVE/BRAKE) MOTOR DRIVER =================
void initDRV8833PWM() {
  pinMode(M1_IN1, OUTPUT);
  pinMode(M1_IN2, OUTPUT);
  pinMode(M2_IN3, OUTPUT);
  pinMode(M2_IN4, OUTPUT);

  // 20 kHz PWM: silent N20 operation & smooth Slow-Decay current regulation (DRV8833 max 50 kHz)
  analogWriteResolution(8);
  analogWriteFrequency(M1_IN1, 20000);
  analogWriteFrequency(M1_IN2, 20000);
  analogWriteFrequency(M2_IN3, 20000);
  analogWriteFrequency(M2_IN4, 20000);
}

// On Teensy, force true logic levels for the brake/coast endpoints.
// analogWrite reconnects PWM when a subsequent duty is between 0 and 255.
void writeDrive(int pin, int duty) {
  if (duty == 0 || duty == 255) {
    digitalWrite(pin, duty ? HIGH : LOW);
    pinMode(pin, OUTPUT);
  } else {
    analogWrite(pin, duty);
  }
}

// DRV8833 Slow-Decay signed PWM (-255..+255): alternates Drive and Brake (1,1)
void setMotorDRV8833(int in1, int in2, int spd) {
  spd = constrain(spd, -255, 255);
  if (spd > 0) {
    writeDrive(in1, 255);        // HIGH
    writeDrive(in2, 255 - spd);  // Inverted PWM -> Forward / Slow-Decay Brake
  } else if (spd < 0) {
    writeDrive(in1, 255 + spd);  // Inverted PWM -> Reverse / Slow-Decay Brake
    writeDrive(in2, 255);        // HIGH
  } else {
    writeDrive(in1, 255);        // (1, 1) Active Short-Brake
    writeDrive(in2, 255);
  }
}

void setMotors(int leftSpd, int rightSpd) {
  curLeft  = constrain(leftSpd, -255, 255);
  curRight = constrain(rightSpd, -255, 255);
  setMotorDRV8833(M1_IN1, M1_IN2, curLeft);   // M1 = Physical Left
  setMotorDRV8833(M2_IN3, M2_IN4, curRight);  // M2 = Physical Right
  digitalWrite(DRIVE_LED, curLeft != 0 || curRight != 0);
}

// Electrical short-brake (1, 1) -> stops N20 momentum instantly
void brakeMotors() {
  digitalWrite(DRIVE_LED, LOW);
  curLeft  = 0;
  curRight = 0;
  writeDrive(M1_IN1, 255);
  writeDrive(M1_IN2, 255);
  writeDrive(M2_IN3, 255);
  writeDrive(M2_IN4, 255);
}

// Freewheel coast (0, 0) -> used ONLY when STOPPED so robot rolls freely by hand
void coastMotors() {
  digitalWrite(DRIVE_LED, LOW);
  curLeft  = 0;
  curRight = 0;
  writeDrive(M1_IN1, 0);
  writeDrive(M1_IN2, 0);
  writeDrive(M2_IN3, 0);
  writeDrive(M2_IN4, 0);
}

// ================= EEPROM =================
// Keep the same binary layout at the end of EEPROM so existing calibration survives.
struct Settings {
  uint32_t tag;
  float kp, ki, kd, slow;
  int base, high, low, turn, inch, cal, prio, track, polarity;
  int mn[8], mx[8];
  uint32_t checksum;
};
struct FullSettings {
  int extraMin[8], extraMax[8];
  Settings base;
};
constexpr uint32_t FORMAT          = 0x4C465231;
constexpr uint32_t FORMAT16        = 0x4C465232;
constexpr uint32_t SPEED_FORMAT    = 0x4C465233;
constexpr uint32_t SPEED_FORMAT16  = 0x4C465234;
constexpr uint32_t PIVOT_FORMAT    = 0x4C465235;
constexpr uint32_t PIVOT_FORMAT16  = 0x4C465236;
// New tags for this 9.5cm ESP32 port so old 11cm/255-PWM gains don't overwrite defaults.
constexpr uint32_t PORT95_FORMAT   = 0x4C465237;
constexpr uint32_t PORT95_FORMAT16 = 0x4C465238;
bool calibrated16 = false;

uint32_t settingsHash(const void *record, size_t length) {
  const uint8_t *bytes = static_cast<const uint8_t *>(record);
  uint32_t h = 2166136261u;
  for (size_t i = 0; i < length; ++i)
    h = (h ^ bytes[i]) * 16777619u;
  return h;
}

void saveSettings() {
  FullSettings all = {};
  Settings &v = all.base;
  v.tag = calibrated16 ? PORT95_FORMAT16 : PORT95_FORMAT;
  v.kp = Kp; v.ki = Ki; v.kd = Kd; v.slow = curveSlow;
  v.base = baseSpeed; v.high = maxSpeed; v.low = minSpeed;
  v.turn = turnSpeed; v.inch = inchMs; v.cal = calSpeed;
  v.prio = priority; v.track = trackMode; v.polarity = blackReadsHigh;
  memcpy(v.mn, sMin, sizeof(v.mn));
  memcpy(v.mx, sMax, sizeof(v.mx));
  if (calibrated16) {
    memcpy(all.extraMin, sMin + 8, sizeof(all.extraMin));
    memcpy(all.extraMax, sMax + 8, sizeof(all.extraMax));
    v.checksum = settingsHash(&all, offsetof(FullSettings, base) + offsetof(Settings, checksum));
    EEPROM.put(EEPROM.length() - sizeof(all), all);
  } else {
    v.checksum = settingsHash(&v, offsetof(Settings, checksum));
    EEPROM.put(EEPROM.length() - sizeof(v), v);
  }
}

void loadSettings() {
  FullSettings all;
  EEPROM.get(EEPROM.length() - sizeof(all), all);
  const Settings &v = all.base;

  bool is16Tag = (v.tag == FORMAT16 || v.tag == SPEED_FORMAT16 ||
                  v.tag == PIVOT_FORMAT16 || v.tag == PORT95_FORMAT16);
  bool is8Tag  = (v.tag == FORMAT || v.tag == SPEED_FORMAT ||
                  v.tag == PIVOT_FORMAT || v.tag == PORT95_FORMAT);
  if (!is16Tag && !is8Tag) return;

  if (is16Tag) {
    if (v.checksum != settingsHash(&all, offsetof(FullSettings, base) + offsetof(Settings, checksum))) return;
    memcpy(sMin + 8, all.extraMin, sizeof(all.extraMin));
    memcpy(sMax + 8, all.extraMax, sizeof(all.extraMax));
    calibrated16 = true;
  } else {
    if (v.checksum != settingsHash(&v, offsetof(Settings, checksum))) return;
  }

  // Always preserve sensor calibration & track polarity from previous Teensy records.
  trackMode      = constrain(v.track, 0, 1);
  blackReadsHigh = v.polarity;
  memcpy(sMin, v.mn, sizeof(v.mn));
  memcpy(sMax, v.mx, sizeof(v.mx));

  // Only load motion/PID parameters if saved by this 9.5cm port.
  if (v.tag == PORT95_FORMAT || v.tag == PORT95_FORMAT16) {
    Kp = v.kp; Ki = v.ki; Kd = v.kd; curveSlow = v.slow;
    baseSpeed = v.base; maxSpeed = v.high; minSpeed = v.low;
    turnSpeed = v.turn; inchMs = v.inch; calSpeed = v.cal;
    priority  = constrain(v.prio, 0, 2);
    calNote   = calibrated16 ? "Loaded 9.5cm settings + 16 ranges"
                             : "Loaded 9.5cm settings (run CAL for 16-sensor finish)";
  } else {
    calNote = calibrated16 ? "Migrated 16 ranges (using 9.5cm defaults)"
                           : "Migrated 8 ranges (run CAL for 16-sensor finish)";
  }
}

// ================= POLOLU QTR-STYLE 16-CHANNEL MUX ANALOG READER =================
int readAnalogAvg(int channel) {
  for (int bit = 0; bit < 4; ++bit)
    digitalWrite(MUX_ADDR[bit], (channel >> bit) & 1);
  delayMicroseconds(10);
  analogRead(SIG_PIN);  // Discard first conversion after a channel change.
  long sum = 0;
  for (int k = 0; k < 4; k++) {
    sum += analogRead(SIG_PIN);
  }
  return (int)(sum >> 2);
}

int normalizeSensor(int i, int rawVal) {
  int span = sMax[i] - sMin[i];
  int val;
  if (span < 40) {
    val = (rawVal > 500) ? 1000 : 0;
  } else {
    int clamped = constrain(rawVal, sMin[i], sMax[i]);
    val = map(clamped, sMin[i], sMax[i], 0, 1000);
  }
  return effectiveLineHigh() ? val : (1000 - val);
}

void readSensors() {
  bool primaryAllWhite = true;
  for (int i = 0; i < 8; i++) {
    int a = readAnalogAvg(CHANNEL[i]);
    sRaw[i]  = a;
    sNorm[i] = normalizeSensor(i, a);
    if (sNorm[i] < FINISH_WHITE) primaryAllWhite = false;
  }

  // Channels 8..15 are polled when idle (for status16) or when primary 8 see a finish pad.
  if (!isRunning || (calibrated16 && finishArmed && primaryAllWhite)) {
    for (int i = 8; i < 16; i++) {
      int a = readAnalogAvg(CHANNEL[i]);
      sRaw[i]  = a;
      sNorm[i] = normalizeSensor(i, a);
    }
  }
}

// Dual-threshold QTRSensors::readLinePrivate() logic normalized to [-100.0 .. +100.0]
float readLineError(bool &onLine) {
  static const long W[8] = {-3500, -2500, -1500, -500, 500, 1500, 2500, 3500};
  const float denom = 35.0f;

  onLine = false;
  long weightedSum = 0;
  long total = 0;

  for (int i = 0; i < 8; i++) {
    int v = sNorm[i];
    if (v >= ONLINE_THRESH) onLine = true;
    if (v > NOISE_THRESH) {
      weightedSum += (long)v * W[i];
      total += v;
    }
  }

  if (!onLine || total == 0) {
    return (lastError >= 0.0f) ? 100.0f : -100.0f;
  }
  return ((float)weightedSum / (float)total) / denom;
}

void resetHistory() {
  for (int i = 0; i < ERR_HIST_LEN; i++) errHist[i] = 0.0f;
  errHistIdx   = 0;
  errHistCount = 0;
}

void pushErrorHistory(float err) {
  errHist[errHistIdx] = err;
  errHistIdx = (errHistIdx + 1) % ERR_HIST_LEN;
  if (errHistCount < ERR_HIST_LEN) errHistCount++;
}

float getErrorHistoryAvg() {
  if (errHistCount == 0) return lastError;
  float sum = 0.0f;
  for (int i = 0; i < errHistCount; i++) sum += errHist[i];
  return sum / (float)errHistCount;
}

// ================= ROBOT LIFECYCLE =================
void resetRunMachine() {
  finishArmed         = false;
  checkingFinish      = false;
  finished            = false;
  finishBraking       = false;
  finishMissCount     = 0;
  runState            = STATE_FOLLOW;
  foundLeft           = false;
  foundRight          = false;
  foundStraight       = false;
  turnDir             = 0;
  turnIsUTurn         = false;
  lostCount           = 0;
  junctionCooldownEnd = 0;
  integral            = 0.0f;
  lastError           = 0.0f;
  resetHistory();
}

void stopAll() {
  coastMotors();  // Freewheel when stopped so robot rolls freely by hand
  if (isCalibrating) {
    memcpy(sMin, previousMin, sizeof(sMin));
    memcpy(sMax, previousMax, sizeof(sMax));
    calNote = "Cancelled. Previous ranges restored.";
  }
  isRunning     = false;
  isCalibrating = false;
  resetRunMachine();
  showIdle(1);
  digitalWrite(LED_PIN, LOW);
  if (Serial) Serial.println("[STATE] STOPPED (Motors Coast)");
}

void beginRun() {
  isCalibrating = false;
  resetRunMachine();

  isRunning  = true;
  lastLoopUs = micros();
  digitalWrite(LED_PIN, HIGH);
  if (Serial) Serial.println("[STATE] RUN STARTED (DRV8833 Slow-Decay + 9.5cm Pololu + 16-Sensor Finish)");
}

// ================= CIRCULAR AUTO-CALIBRATION (200 Hz SAMPLING, ALL 16 CHANNELS) =================
void beginCalibration() {
  isRunning = false;
  resetRunMachine();
  brakeMotors();
  memcpy(previousMin, sMin, sizeof(sMin));
  memcpy(previousMax, sMax, sizeof(sMax));

  for (int i = 0; i < 16; i++) {
    canvasSum[i] = 0;
    sMin[i] = 1023;
    sMax[i] = 0;
  }
  canvasSamples = 0;
  isCalibrating = true;
  calStartMs    = millis();
  lastLedMs     = calStartMs;
  digitalWrite(LED_PIN, HIGH);
  lastCalMs     = 0;
  calNote       = "Calibrating all 16 analog sensors...";
  if (Serial) Serial.println("\n[CAL] Starting 16-sensor circular auto-calibration (park beside line on canvas)...");
}

void finishCalibration() {
  isCalibrating = false;
  coastMotors();
  digitalWrite(LED_PIN, LOW);

  int votesBlackHigh = 0;
  int votesBlackLow  = 0;
  bool weakSpan = false;
  String lowSpanList = "";

  if (Serial) Serial.println("===== 16-SENSOR CALIBRATION REPORT =====");
  for (int i = 0; i < 16; i++) {
    int canvasAvg = (canvasSamples > 0) ? (int)(canvasSum[i] / canvasSamples) : sMin[i];
    int span = sMax[i] - sMin[i];
    int mid  = (sMin[i] + sMax[i]) / 2;

    if (span >= MIN_VALID_SPAN) {
      bool lineIsHigher = (canvasAvg < mid);
      bool isBlackHigh  = (trackMode == MODE_BLACK_ON_WHITE) ? lineIsHigher : !lineIsHigher;
      if (isBlackHigh) votesBlackHigh++;
      else             votesBlackLow++;
    } else {
      weakSpan = true;
      if (lowSpanList.length() > 0) lowSpanList += ",";
      lowSpanList += "S" + String(i);
    }

    if (Serial) Serial.printf("S%d (MUX %2d) | Canvas:%4d | Min:%4d | Max:%4d | Span:%4d%s\n",
                  i, CHANNEL[i], canvasAvg, sMin[i], sMax[i], span,
                  (span < MIN_VALID_SPAN) ? " [LOW SPAN!]" : "");
  }

  if (weakSpan || votesBlackHigh == votesBlackLow) {
    memcpy(sMin, previousMin, sizeof(sMin));
    memcpy(sMax, previousMax, sizeof(sMax));
    calNote = weakSpan ? ("Retry CAL. Low span on " + lowSpanList)
                       : String("Retry CAL. Ambiguous background polarity.");
    showIdle(6);
    return;
  }
  blackReadsHigh = votesBlackHigh > votesBlackLow;

  String modeTag = (trackMode == MODE_BLACK_ON_WHITE) ? "Blk/Wht" : "Wht/Blk";
  calNote = "All 16 OK (" + modeTag + ", Line=" + (effectiveLineHigh() ? "HIGH)" : "LOW)");

  calCounter++;
  calibrated16 = true;
  saveSettings();
  showIdle(1);
}

void updateCalibration() {
  unsigned long elapsed = millis() - calStartMs;

  if (millis() - lastLedMs >= 90) {
    lastLedMs = millis();
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
  }

  // 5ms (200 Hz) sampling so thin tape is never skipped during the sweep
  if (millis() - lastCalMs < 5) return;
  lastCalMs = millis();

  if (elapsed < CAL_CANVAS_MS) {
    brakeMotors();
    for (int i = 0; i < 16; i++) {
      int a = readAnalogAvg(CHANNEL[i]);
      sRaw[i] = a;
      canvasSum[i] += a;
      if (a < sMin[i]) sMin[i] = a;
      if (a > sMax[i]) sMax[i] = a;
    }
    canvasSamples++;
    return;
  }

  if (elapsed < CAL_TOTAL_MS) {
    if (elapsed < CAL_CW_MS) setMotors(calSpeed, -calSpeed);
    else                     setMotors(-calSpeed, calSpeed);

    for (int i = 0; i < 16; i++) {
      int a = readAnalogAvg(CHANNEL[i]);
      sRaw[i] = a;
      if (a < sMin[i]) sMin[i] = a;
      if (a > sMax[i]) sMax[i] = a;
    }
    return;
  }

  finishCalibration();
}

// ================= POLOLU INTERSECTION DECISION & 16-SENSOR FINISH LOGIC =================
// Returns: -1 = Turn Left, 0 = Go Straight, +1 = Turn Right, 2 = U-Turn
int selectTurn(bool hasL, bool hasS, bool hasR) {
  if (priority == PRIORITY_LEFT) {
    if (hasL) return -1;
    if (hasS) return  0;
    if (hasR) return  1;
    return 2;
  }
  if (priority == PRIORITY_RIGHT) {
    if (hasR) return  1;
    if (hasS) return  0;
    if (hasL) return -1;
    return 2;
  }
  // PRIORITY_NONE: Go straight through T/+ crossings, pivot cleanly on pure 90-deg L-turns
  if (hasS) return 0;
  if (hasL && !hasR) return -1;
  if (hasR && !hasL) return  1;
  if (hasL && hasR)  return (getErrorHistoryAvg() >= 0.0f) ? 1 : -1;
  return 2;
}

int pickDeadEndTurnDir() {
  float histAvg = getErrorHistoryAvg();
  // Strong side bias right before losing line -> drifted off a tight curve, spin back toward line
  if (histAvg < -35.0f) return -1;
  if (histAvg >  35.0f) return  1;
  // True straight dead-end -> honor Priority
  if (priority == PRIORITY_RIGHT) return  1;
  if (priority == PRIORITY_LEFT)  return -1;
  return (histAvg >= 0.0f) ? 1 : -1;
}

void beginStationaryTurn(int dir, bool isUTurn) {
  turnDir      = (dir < 0) ? -1 : 1;
  turnIsUTurn  = isUTurn;
  runState     = STATE_PRE_BRAKE;
  stateStartMs = millis();
  integral     = 0.0f;
  lostCount    = 0;
  brakeMotors();
}

void countActiveSides(int &leftCount, int &rightCount) {
  leftCount = 0;
  rightCount = 0;
  for (int i = 0; i < 8; i++) {
    if (sNorm[i] >= ACTIVE_THRESH) {
      if (i < 4) leftCount++;
      else       rightCount++;
    }
  }
}

void turnTimeout() {
  stopAll();
  showIdle(2);
  if (Serial) Serial.println("[SAFETY] Line not found during stationary turn -> stopping.");
}

// 16-sensor finish-pad confirmation (requires sustained all-16 coverage across forward probe)
void checkFinish(uint32_t now) {
  if (!calibrated16 ||
      (runState != STATE_FOLLOW &&
       runState != STATE_SCAN_JUNCTION &&
       runState != STATE_INCH_TO_AXLE)) {
    checkingFinish  = false;
    finishMissCount = 0;
    return;
  }

  if (!finishArmed) {
    // Require a normal incoming line so a solid start pad cannot finish a run
    int left, right;
    countActiveSides(left, right);
    if (runState == STATE_FOLLOW && left + right <= 4 &&
        max(sNorm[3], sNorm[4]) >= ACTIVE_THRESH) {
      finishArmed = true;
    }
    return;
  }

  bool allWhite = true;
  for (int i = 0; i < 16; ++i) {
    if (sNorm[i] < FINISH_WHITE) {
      allWhite = false;
      break;
    }
  }
  if (!allWhite) {
    if (checkingFinish && ++finishMissCount < 2) return;
    checkingFinish  = false;
    finishMissCount = 0;
    return;
  }
  finishMissCount = 0;

  if (!checkingFinish || (now - finishLastMs) > 12) {
    finishStartMs = now;
    if (runState == STATE_FOLLOW) forwardProbeStartMs = now;
  }
  checkingFinish = true;
  finishLastMs   = now;

  const uint32_t probeMs = constrain(uint32_t(SCAN_JUNCTION_MS + inchMs),
                                     FINISH_MIN_PROBE_MS, FINISH_MAX_PROBE_MS);
  if ((now - finishStartMs) < FINISH_CONFIRM_MS ||
      (now - forwardProbeStartMs) < probeMs) return;

  brakeMotors();
  isRunning = false;
  resetRunMachine();
  finished      = true;
  finishBraking = true;
  showIdle(1);
  if (Serial) Serial.println("[STATE] FINISHED");
}

void runControlStep() {
  unsigned long now     = millis();
  unsigned long elapsed = now - stateStartMs;

  checkFinish(now);
  if (finished) return;
  if (checkingFinish && runState == STATE_FOLLOW && now < junctionCooldownEnd) {
    setMotors(INCH_SPEED, INCH_SPEED);
    return;
  }

  // -------- STATE 1: SCAN JUNCTION (30ms forward to catch skewed crosses) --------
  if (runState == STATE_SCAN_JUNCTION) {
    int lCnt, rCnt;
    countActiveSides(lCnt, rCnt);
    if (sNorm[0] >= ACTIVE_THRESH && lCnt >= 2) foundLeft  = true;
    if (sNorm[7] >= ACTIVE_THRESH && rCnt >= 2) foundRight = true;

    setMotors(INCH_SPEED, INCH_SPEED);
    if (elapsed >= SCAN_JUNCTION_MS) {
      runState     = STATE_INCH_TO_AXLE;
      stateStartMs = now;
    }
    return;
  }

  // -------- STATE 2: INCH 9.5cm FORWARD TO ALIGN WHEEL AXLE ON INTERSECTION / DEAD-END --------
  if (runState == STATE_INCH_TO_AXLE) {
    setMotors(INCH_SPEED, INCH_SPEED);
    if (checkingFinish) return;

    // Keep catching skewed or arc-lagged side branches while crossing the intersection tape
    if (elapsed < STRAIGHT_CHECK_MS) {
      int lCnt, rCnt;
      countActiveSides(lCnt, rCnt);
      if (sNorm[0] >= ACTIVE_THRESH && lCnt >= 2) foundLeft  = true;
      if (sNorm[7] >= ACTIVE_THRESH && rCnt >= 2) foundRight = true;
    }

    // Early straight-path verification: once the sensor bar clears the branch tape,
    // if Straight wins priority, resume PD immediately before open-loop drift builds up.
    if (elapsed >= STRAIGHT_CHECK_MS &&
        sNorm[0] < ONLINE_THRESH && sNorm[7] < ONLINE_THRESH) {
      bool straightAhead = (sNorm[2] >= ACTIVE_THRESH ||
                            sNorm[3] >= ACTIVE_THRESH ||
                            sNorm[4] >= ACTIVE_THRESH ||
                            sNorm[5] >= ACTIVE_THRESH);
      if (straightAhead) {
        foundStraight = true;
        if (selectTurn(foundLeft, true, foundRight) == 0) {
          runState            = STATE_FOLLOW;
          junctionCooldownEnd = now + JUNCTION_COOLDOWN_MS;
          integral            = 0.0f;
          bool onL;
          currentErr = readLineError(onL);
          lastError  = currentErr;
          resetHistory();
          return;
        }
      }
    }

    if (elapsed >= (unsigned long)inchMs) {
      // Wheel axle is now centered on the intersection or dead-end tip
      if (sNorm[2] >= ACTIVE_THRESH || sNorm[3] >= ACTIVE_THRESH ||
          sNorm[4] >= ACTIVE_THRESH || sNorm[5] >= ACTIVE_THRESH) {
        foundStraight = true;
      }

      int decision = selectTurn(foundLeft, foundStraight, foundRight);

      if (decision == 0) {
        runState            = STATE_FOLLOW;
        junctionCooldownEnd = now + JUNCTION_COOLDOWN_MS;
        integral            = 0.0f;
        bool onL;
        currentErr = readLineError(onL);
        lastError  = currentErr;
        resetHistory();
        return;
      } else if (decision == 2) {
        beginStationaryTurn(pickDeadEndTurnDir(), true);
        return;
      } else {
        beginStationaryTurn(decision, false);
        return;
      }
    }
    return;
  }

  // -------- STATE 3: DRV8833 ACTIVE SHORT-BRAKE BEFORE PIVOTING --------
  if (runState == STATE_PRE_BRAKE) {
    brakeMotors();
    unsigned long brakeDur = turnIsUTurn ? UTURN_PRE_BRAKE_MS : PRE_BRAKE_MS;
    if (elapsed >= brakeDur) {
      runState     = STATE_TURN_LEAVE;
      stateStartMs = now;
    }
    return;
  }

  // -------- STATE 4: PIVOT UNTIL CENTER SENSORS PHYSICALLY CLEAR OLD STRAIGHT LINE --------
  if (runState == STATE_TURN_LEAVE) {
    bool centerClear = (sNorm[2] < ONLINE_THRESH &&
                        sNorm[3] < ONLINE_THRESH &&
                        sNorm[4] < ONLINE_THRESH &&
                        sNorm[5] < ONLINE_THRESH);

    unsigned long minLeave = turnIsUTurn ? UTURN_MIN_LEAVE_MS : TURN_MIN_LEAVE_MS;

    if ((elapsed >= minLeave && centerClear) || elapsed >= TURN_MAX_LEAVE_MS) {
      runState     = STATE_TURN_FIND;
      stateStartMs = now;
      return;
    }

    int spd = (elapsed < TURN_KICK_MS) ? min(255, turnSpeed + TURN_KICK_BOOST) : turnSpeed;
    setMotors(turnDir * spd, -turnDir * spd);
    return;
  }

  // -------- STATE 5: PIVOT UNTIL LEADING INNER SENSOR CATCHES TARGET BRANCH --------
  if (runState == STATE_TURN_FIND) {
    bool caughtLine = (turnDir < 0)
                      ? (sNorm[2] >= ACTIVE_THRESH || sNorm[3] >= ACTIVE_THRESH)
                      : (sNorm[4] >= ACTIVE_THRESH || sNorm[5] >= ACTIVE_THRESH);

    if (caughtLine) {
      runState     = STATE_TURN_BRAKE;
      stateStartMs = now;
      brakeMotors();
      return;
    }

    if (elapsed >= SPIN_TIMEOUT_MS) {
      turnTimeout();
      return;
    }

    setMotors(turnDir * turnSpeed, -turnDir * turnSpeed);
    return;
  }

  // -------- STATE 6: DRV8833 SHORT-BRAKE ON TARGET LINE -> HANDOFF TO PD --------
  if (runState == STATE_TURN_BRAKE) {
    brakeMotors();
    if (elapsed >= TURN_BRAKE_MS) {
      runState            = STATE_FOLLOW;
      junctionCooldownEnd = now + JUNCTION_COOLDOWN_MS;
      integral            = 0.0f;
      lostCount           = 0;
      resetHistory();
      bool onL;
      currentErr = readLineError(onL);
      if (onL) lastError = currentErr;
    }
    return;
  }

  // -------- STATE 0: FOLLOW_SEGMENT (QTR DUAL-THRESHOLD PD + ADAPTIVE SPEED) --------
  bool onLine = false;
  float err = readLineError(onLine);

  // 1. Line Lost -> Advance wheel axle 9.5cm (inchMs) to end of line, then U-Turn
  if (!onLine) {
    lostCount++;
    if (lostCount >= LOST_CONFIRM_CYCLES) {
      foundLeft     = false;
      foundRight    = false;
      foundStraight = false;
      lostCount     = 0;
      runState      = STATE_INCH_TO_AXLE;
      stateStartMs  = now;
      setMotors(INCH_SPEED, INCH_SPEED);
    }
    return;
  }
  lostCount = 0;

  // 2. Perpendicular Branch / 90-Deg Corner Detection -> Enter Pololu 9.5cm Axle Alignment
  if (now >= junctionCooldownEnd) {
    int lCnt, rCnt;
    countActiveSides(lCnt, rCnt);
    bool trigLeft  = (sNorm[0] >= ACTIVE_THRESH && lCnt >= 3);
    bool trigRight = (sNorm[7] >= ACTIVE_THRESH && rCnt >= 3);

    if (trigLeft || trigRight) {
      if (!checkingFinish) forwardProbeStartMs = now;
      foundLeft     = trigLeft;
      foundRight    = trigRight;
      foundStraight = false;
      runState      = STATE_SCAN_JUNCTION;
      stateStartMs  = now;
      setMotors(INCH_SPEED, INCH_SPEED);
      return;
    }
  }

  // 3. Smooth PD Tracking with Adaptive Corner Slowdown
  currentErr = err;
  pushErrorHistory(currentErr);

  integral    = constrain(integral + currentErr, -400.0f, 400.0f);
  float deriv = currentErr - lastError;
  lastError   = currentErr;

  int dynBase = baseSpeed - (int)(fabsf(currentErr) * curveSlow);
  dynBase     = max(dynBase, min(baseSpeed, 85));

  float out = (Kp * currentErr) + (Ki * integral) + (Kd * deriv);

  int leftSpd  = constrain((int)(dynBase + out), minSpeed, maxSpeed);
  int rightSpd = constrain((int)(dynBase - out), minSpeed, maxSpeed);
  setMotors(leftSpd, rightSpd);
}

// ================= USB SERIAL TUNER =================
// One command per line: status, status16, cal, start, stop,
// set kp=1.65&base=155&prio=1&inch=145&save=1.
void handleStatus() {
  String json = "{";
  json += "\"kp\":"    + String(Kp, 3) + ",";
  json += "\"ki\":"    + String(Ki, 4) + ",";
  json += "\"kd\":"    + String(Kd, 2) + ",";
  json += "\"base\":"  + String(baseSpeed) + ",";
  json += "\"cslow\":" + String(curveSlow, 2) + ",";
  json += "\"max\":"   + String(maxSpeed) + ",";
  json += "\"minp\":"  + String(minSpeed) + ",";
  json += "\"tspd\":"  + String(turnSpeed) + ",";
  json += "\"inch\":"  + String(inchMs) + ",";
  json += "\"cspd\":"  + String(calSpeed) + ",";
  json += "\"prio\":"  + String(priority) + ",";
  json += "\"tmode\":" + String(trackMode) + ",";
  json += "\"err\":"   + String(currentErr, 2) + ",";
  json += "\"cnote\":\"" + calNote + "\",";

  json += "\"s\":[";
  for (int i = 0; i < 8; i++) { json += String(sNorm[i]); if (i < 7) json += ","; }
  json += "],\"raw\":[";
  for (int i = 0; i < 8; i++) { json += String(sRaw[i]);  if (i < 7) json += ","; }
  json += "],\"mn\":[";
  for (int i = 0; i < 8; i++) { json += String(sMin[i]);  if (i < 7) json += ","; }
  json += "],\"mx\":[";
  for (int i = 0; i < 8; i++) { json += String(sMax[i]);  if (i < 7) json += ","; }
  json += "]}";
  Serial.println(json);
}

void handleStatus16() {
  String json = "{\"cal16\":";
  json += calibrated16 ? "1" : "0";
  json += ",\"s16\":[";
  for (int i = 0; i < 16; i++) { json += String(sNorm[i]); if (i < 15) json += ","; }
  json += "],\"raw16\":[";
  for (int i = 0; i < 16; i++) { json += String(sRaw[i]);  if (i < 15) json += ","; }
  json += "],\"mn16\":[";
  for (int i = 0; i < 16; i++) { json += String(sMin[i]);  if (i < 15) json += ","; }
  json += "],\"mx16\":[";
  for (int i = 0; i < 16; i++) { json += String(sMax[i]);  if (i < 15) json += ","; }
  json += "]}";
  Serial.println(json);
}

void applySettings(char *args) {
  bool save = false;
  for (char *key = strtok(args, "&"); key; key = strtok(nullptr, "&")) {
    char *value = strchr(key, '=');
    if (!value) continue;
    *value++ = 0;
    char *end;
    float v = strtof(value, &end);
    if (value == end || *end || !isfinite(v)) continue;
    int n = (int)constrain(v, -10000.0f, 10000.0f);
    if (!strcmp(key, "kp"))    Kp        = v;
    if (!strcmp(key, "ki"))    Ki        = v;
    if (!strcmp(key, "kd"))    Kd        = v;
    if (!strcmp(key, "base"))  baseSpeed = constrain(n, 0, 255);
    if (!strcmp(key, "cslow")) curveSlow = constrain(v, 0.0f, 1.5f);
    if (!strcmp(key, "max"))   maxSpeed  = constrain(n, 0, 255);
    if (!strcmp(key, "minp"))  minSpeed  = constrain(n, -255, 0);
    if (!strcmp(key, "tspd"))  turnSpeed = constrain(n, 60, 255);
    if (!strcmp(key, "inch"))  inchMs    = constrain(n, 20, 800);
    if (!strcmp(key, "cspd"))  calSpeed  = constrain(n, 60, 255);
    if (!strcmp(key, "prio"))  priority  = constrain(n, 0, 2);
    if (!strcmp(key, "tmode")) trackMode = constrain(n, 0, 1);
    if (!strcmp(key, "save"))  save      = (n == 1);
  }
  if (save) saveSettings();
  Serial.println(save ? "SAVED" : "APPLIED");
}

void command(char *line) {
  if (!strcmp(line, "stop")) { stopAll(); return; }
  if (isRunning || isCalibrating) {
    if (!strcmp(line, "status") && Serial.availableForWrite() >= 16)
      Serial.println(isRunning ? "RUNNING" : "CALIBRATING");
    return;
  }
  if (!strcmp(line, "status")) handleStatus();
  else if (!strcmp(line, "status16")) handleStatus16();
  else if (!strncmp(line, "set ", 4)) applySettings(line + 4);
  else if (digitalRead(SW3) == LOW) return;
  else if (!strcmp(line, "start")) beginRun();
  else if (!strcmp(line, "cal")) beginCalibration();
}

void pollSerial() {
  static char buf[256];
  static size_t count = 0;
  static bool overflow = false;
  for (int budget = 64; budget && Serial.available(); --budget) {
    int c = Serial.read();
    if (c < 0) return;
    if (c == '\r') continue;
    if (c == '\n') {
      buf[count] = 0;
      if (count && !overflow) command(buf);
      count = 0;
      overflow = false;
      return;
    }
    if (count < sizeof(buf) - 1) buf[count++] = (char)c;
    else overflow = true;
  }
}

// ================= BUTTON HANDLER =================
void pollButtons() {
  uint32_t now = micros();
  bool stop = digitalRead(SW3) == LOW;
  bool run  = runKey.sample(digitalRead(SW1) == LOW, now, stop);
  bool cal  = calKey.sample(digitalRead(SW2) == LOW, now, stop);
  if (stop) {
    if (isRunning || isCalibrating || finished) stopAll();
    if (idleCode != 4) showIdle(4);
    return;
  }
  if (run && (isRunning || isCalibrating)) {
    stopAll();
    showIdle(5);
  } else if (!isRunning && !isCalibrating) {
    if (run && !calKey.low) beginRun();
    else if (cal && !runKey.low) beginCalibration();
  }
}

// ================= SETUP & LOOP =================
void setup() {
  Serial.begin(115200);
  analogReadResolution(10);
  analogReadAveraging(1);

  pinMode(LED_PIN, OUTPUT);
  pinMode(DRIVE_LED, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  pinMode(SW1, INPUT_PULLUP);
  pinMode(SW2, INPUT_PULLUP);
  pinMode(SW3, INPUT_PULLUP);

  initDRV8833PWM();
  coastMotors();

  for (int pin : MUX_ADDR) pinMode(pin, OUTPUT);
  pinMode(SIG_PIN, INPUT);
  loadSettings();
  runKey.changedUs = calKey.changedUs = micros();
  showIdle(3);
}

void loop() {
  if (finishBraking && (millis() - idleStartMs) >= FINISH_BRAKE_MS) {
    coastMotors();
    finishBraking = false;
  }
  pollButtons();
  pollSerial();
  updateIdleLED();

  if (isCalibrating) {
    updateCalibration();
    return;
  }

  unsigned long nowUs = micros();
  if (nowUs - lastLoopUs >= LOOP_PERIOD_US) {
    lastLoopUs = nowUs;
    readSensors();

    if (isRunning) {
      runControlStep();
    } else {
      bool onL;
      currentErr = readLineError(onL);
    }
  }
}