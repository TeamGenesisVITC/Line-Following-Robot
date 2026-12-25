#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>

// ================= PIN DEFINITIONS =================
const int LED_PIN  = 16;  // RX2 (use 13 on ESP32-WROVER)
const int SW_LEFT  = 23;  // D23: Left Priority Run (or Stop if active)
const int SW_MID   = 22;  // D22: Circular Auto-Calibrate (or Stop if active)
const int SW_RIGHT = 21;  // D21: Right Priority Run (or Stop if active)

// DRV8833 Left Motor (M1) - swap pins if wheel spins backward
const int M1_IN1  = 4;   // D4
const int M1_IN2  = 17;  // TX2

// DRV8833 Right Motor (M2) - D27 replaces shorted D18; swap pins if backward
const int M2_IN3  = 27;  // D27
const int M2_IN4  = 19;  // D19

// 8-Channel Analog IR Array (S0 = physical far-left, S7 = physical far-right)
// S0 (26) & S7 (25) -> ADC2 (full analog once Wi-Fi turns OFF)
// S1..S6            -> ADC1 (always analog)
const int S_PIN[8] = {26, 36, 33, 32, 35, 34, 39, 25};

// ================= WI-FI AP CONFIG =================
const char* AP_SSID = "LFR-PID-Tuner";
const char* AP_PASS = "12345678";

WebServer server(80);
Preferences prefs;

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

enum PendingAction : int {
  ACT_NONE = 0,
  ACT_RUN  = 1,
  ACT_CAL  = 2
};

enum RunState : int {
  STATE_FOLLOW         = 0,  // Pololu follow_segment(): PD + adaptive speed
  STATE_SCAN_JUNCTION  = 1,  // Brief forward scan to catch skewed T / + crosses
  STATE_INCH_TO_AXLE   = 2,  // Advance 16cm lever arm so wheel axle sits on intersection / dead-end
  STATE_PRE_BRAKE      = 3,  // DRV8833 short-brake before pivoting
  STATE_TURN_LEAVE     = 4,  // Pivot until center sensors physically clear straight line
  STATE_TURN_FIND      = 5,  // Pivot until leading inner sensor catches target branch
  STATE_TURN_BRAKE     = 6   // DRV8833 short-brake to land dead-center on target line
};

// ================= TUNABLE PARAMETERS (16cm LEVER ARM, SAVED TO FLASH) =================
float Kp             = 1.15f;
float Ki             = 0.00f;
float Kd             = 12.00f;
int   baseSpeed      = 155;                  // Straightaway PWM (0..255)
float curveSlow      = 0.40f;                // Adaptive corner slowdown (PWM dropped per |err| unit)
int   maxSpeed       = 225;                  // Upper PWM clamp (0..255)
int   minSpeed       = -200;                 // Lower PWM clamp (-255..0, allows active reverse in PD)
int   turnSpeed      = 135;                  // Stationary tank-turn PWM
int   inchMs         = 260;                  // Time at INCH_SPEED to advance 16cm to wheel axle (ms)
int   calSpeed       = 110;                  // Circular auto-calibration spin speed
int   priority       = PRIORITY_LEFT;        // 0=None, 1=Left, 2=Right
int   trackMode      = MODE_WHITE_ON_BLACK;  // 0=Black on White, 1=White on Black
bool  blackReadsHigh = true;                 // Physical sensor trait (auto-detected by Auto-Cal)

// ================= POLOLU QTR & STATE-MACHINE CONSTANTS =================
const int  NOISE_THRESH        = 60;    // QTR noise floor (0..1000) excluded from weighted sum
const int  ONLINE_THRESH       = 250;   // QTR presence threshold: any sensor >= 250 means on-line
const int  ACTIVE_THRESH       = 550;   // Solid line detection for junctions & turn capture
const int  LOST_CONFIRM_CYCLES = 2;     // 2 x 4ms = 8ms confirm before axle-aligned U-turn
const int  MIN_VALID_SPAN      = 100;   // Minimum ADC range for healthy calibration

// Finish-pad stopping constants
const int           FINISH_WHITE      = 600;  // All 8 sensors >= 600 indicates solid finish pad
const unsigned long FINISH_CONFIRM_MS = 80;   // Longer than crossing a normal line at INCH_SPEED
const unsigned long FINISH_BRAKE_MS   = 20;   // Short active brake before coasting at finish

const int           INCH_SPEED           = 115;   // Fixed slow speed for repeatable 16cm axle alignment
const unsigned long SCAN_JUNCTION_MS     = 30;    // Side-scan window to catch skewed crosses
const unsigned long STRAIGHT_CHECK_MS    = 70;    // Earliest ms in INCH to confirm straight after branch clears
const unsigned long PRE_BRAKE_MS         = 40;    // DRV8833 active short-brake before spin
const unsigned long UTURN_PRE_BRAKE_MS   = 50;    // Firmer stop on straight dead-ends
const unsigned long TURN_KICK_MS         = 35;    // Brief torque kick to break wheel stiction
const int           TURN_KICK_BOOST      = 35;    // Extra PWM during kick
const unsigned long TURN_MIN_LEAVE_MS    = 40;    // Minimum spin before exiting STATE_TURN_LEAVE
const unsigned long UTURN_MIN_LEAVE_MS   = 90;    // Minimum blind spin on U-turns
const unsigned long TURN_MAX_LEAVE_MS    = 320;   // Safety fallback if center never clears
const unsigned long TURN_BRAKE_MS        = 40;    // DRV8833 short-brake upon catching line
const unsigned long SPIN_TIMEOUT_MS      = 1800;  // Safety stop if lifted off track
const unsigned long JUNCTION_COOLDOWN_MS = 260;   // Prevents re-triggering the same junction

const unsigned long LOOP_PERIOD_US = 4000;  // Deterministic 250 Hz control loop
const unsigned long CAL_CANVAS_MS  = 400;   // Phase 1: stationary canvas baseline
const unsigned long CAL_CW_MS      = 2000;  // Phase 2: CW spin across line
const unsigned long CAL_TOTAL_MS   = 3600;  // Phase 3: CCW spin back
const unsigned long WIFI_GRACE_MS  = 300;   // Lets HTTP reply reach phone before Wi-Fi drops

// ================= RUNTIME STATE =================
bool isRunning     = false;
bool isCalibrating = false;
bool wifiEnabled   = false;

// Finish-pad state
bool          finishArmed    = false;
bool          checkingFinish = false;
bool          finished       = false;
bool          finishBraking  = false;
unsigned long finishStartMs  = 0;
unsigned long finishLastMs   = 0;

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

PendingAction pendingAction = ACT_NONE;
unsigned long pendingAtMs   = 0;

unsigned long calStartMs   = 0;
unsigned long lastCalMs    = 0;
unsigned long lastLoopUs   = 0;
unsigned long lastBtnMs    = 0;
unsigned long lastLedMs    = 0;

// Sensor calibration & readings
int    sRaw[8]  = {0};
int    sNorm[8] = {0};  // 0 (canvas) to 1000 (active line)
int    sMin[8]  = {150, 150, 150, 150, 150, 150, 150, 150};
int    sMax[8]  = {850, 850, 850, 850, 850, 850, 850, 850};
long   canvasSum[8]  = {0};
int    canvasSamples = 0;
int    calCounter    = 0;
String calNote       = "Not calibrated yet";

float lastError  = 0.0f;
float integral   = 0.0f;
float currentErr = 0.0f;
int   curLeft    = 0;
int   curRight   = 0;

bool prevSwLeft = false, prevSwMid = false, prevSwRight = false;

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
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  analogWriteFrequency(M1_IN1, 20000);
  analogWriteFrequency(M1_IN2, 20000);
  analogWriteFrequency(M2_IN3, 20000);
  analogWriteFrequency(M2_IN4, 20000);
#else
  analogWriteFrequency(20000);
#endif
}

// DRV8833 Slow-Decay signed PWM (-255..+255): alternates Drive and Brake (1,1)
void setMotorDRV8833(int in1, int in2, int spd) {
  spd = constrain(spd, -255, 255);
  if (spd > 0) {
    analogWrite(in1, 255);        // HIGH
    analogWrite(in2, 255 - spd);  // Inverted PWM -> Forward / Slow-Decay Brake
  } else if (spd < 0) {
    analogWrite(in1, 255 + spd);  // Inverted PWM -> Reverse / Slow-Decay Brake
    analogWrite(in2, 255);        // HIGH
  } else {
    analogWrite(in1, 255);        // (1, 1) Active Short-Brake
    analogWrite(in2, 255);
  }
}

void setMotors(int leftSpd, int rightSpd) {
  curLeft  = constrain(leftSpd, -255, 255);
  curRight = constrain(rightSpd, -255, 255);
  setMotorDRV8833(M1_IN1, M1_IN2, curLeft);   // M1 = Physical Left
  setMotorDRV8833(M2_IN3, M2_IN4, curRight);  // M2 = Physical Right
}

// Electrical short-brake (1, 1) -> stops N20 momentum instantly
void brakeMotors() {
  curLeft  = 0;
  curRight = 0;
  analogWrite(M1_IN1, 255);
  analogWrite(M1_IN2, 255);
  analogWrite(M2_IN3, 255);
  analogWrite(M2_IN4, 255);
}

// Freewheel coast (0, 0) -> used ONLY when STOPPED so robot rolls freely by hand
void coastMotors() {
  curLeft  = 0;
  curRight = 0;
  analogWrite(M1_IN1, 0);
  analogWrite(M1_IN2, 0);
  analogWrite(M2_IN3, 0);
  analogWrite(M2_IN4, 0);
}

// ================= WI-FI HANDOFF CONTROL =================
void disableWiFi() {
  if (!wifiEnabled) return;
  Serial.println("[WIFI] OFF -> Unlocking ADC2 (S0 & S7 full analog)");
  server.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  wifiEnabled = false;
  delay(60);

  analogReadResolution(10);
  analogSetAttenuation(ADC_11db);
}

void enableWiFi() {
  if (wifiEnabled) return;
  Serial.println("[WIFI] ON -> Starting AP & Dashboard");
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  server.begin();
  wifiEnabled = true;

  Serial.print("[WIFI] AP: ");
  Serial.print(AP_SSID);
  Serial.print(" | http://");
  Serial.println(WiFi.softAPIP());

  for (int i = 0; i < 2; i++) {
    digitalWrite(LED_PIN, HIGH); delay(70);
    digitalWrite(LED_PIN, LOW);  delay(70);
  }
}

// ================= PERSISTENT STORAGE =================
void loadSettings() {
  prefs.begin("lfr_v3", true);
  Kp             = prefs.getFloat("kp", Kp);
  Ki             = prefs.getFloat("ki", Ki);
  Kd             = prefs.getFloat("kd", Kd);
  baseSpeed      = prefs.getInt("base", baseSpeed);
  curveSlow      = prefs.getFloat("cslow", curveSlow);
  maxSpeed       = prefs.getInt("max", maxSpeed);
  minSpeed       = prefs.getInt("minp", minSpeed);
  turnSpeed      = prefs.getInt("tspd", turnSpeed);
  inchMs         = prefs.getInt("inch", inchMs);
  calSpeed       = prefs.getInt("cspd", calSpeed);
  priority       = prefs.getInt("prio", priority);
  trackMode      = prefs.getInt("tmode", trackMode);
  blackReadsHigh = prefs.getBool("bhigh", blackReadsHigh);
  for (int i = 0; i < 8; i++) {
    sMin[i] = prefs.getInt(("min" + String(i)).c_str(), 150);
    sMax[i] = prefs.getInt(("max" + String(i)).c_str(), 850);
  }
  prefs.end();
}

void saveSettings() {
  prefs.begin("lfr_v3", false);
  prefs.putFloat("kp", Kp);
  prefs.putFloat("ki", Ki);
  prefs.putFloat("kd", Kd);
  prefs.putInt("base", baseSpeed);
  prefs.putFloat("cslow", curveSlow);
  prefs.putInt("max", maxSpeed);
  prefs.putInt("minp", minSpeed);
  prefs.putInt("tspd", turnSpeed);
  prefs.putInt("inch", inchMs);
  prefs.putInt("cspd", calSpeed);
  prefs.putInt("prio", priority);
  prefs.putInt("tmode", trackMode);
  prefs.putBool("bhigh", blackReadsHigh);
  for (int i = 0; i < 8; i++) {
    prefs.putInt(("min" + String(i)).c_str(), sMin[i]);
    prefs.putInt(("max" + String(i)).c_str(), sMax[i]);
  }
  prefs.end();
  Serial.println("[FLASH] 16cm settings & 8-sensor calibration saved.");
}

// ================= POLOLU QTR-STYLE 8-CHANNEL ANALOG READER =================
int readAnalogAvg(int pin) {
  long sum = 0;
  for (int k = 0; k < 4; k++) {
    sum += analogRead(pin);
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
  for (int i = 0; i < 8; i++) {
    if (wifiEnabled && (i == 0 || i == 7)) {
      sRaw[i]  = -1;
      sNorm[i] = 0;
      continue;
    }
    int a = readAnalogAvg(S_PIN[i]);
    sRaw[i]  = a;
    sNorm[i] = normalizeSensor(i, a);
  }
}

// Dual-threshold QTRSensors::readLinePrivate() logic normalized to [-100.0 .. +100.0]
float readLineError(bool &onLine) {
  static const long W[8] = {-3500, -2500, -1500, -500, 500, 1500, 2500, 3500};

  int startIdx = wifiEnabled ? 1 : 0;
  int endIdx   = wifiEnabled ? 6 : 7;
  float denom  = wifiEnabled ? 25.0f : 35.0f;

  onLine = false;
  long weightedSum = 0;
  long total = 0;

  for (int i = startIdx; i <= endIdx; i++) {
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
  pendingAction = ACT_NONE;
  isRunning     = false;
  isCalibrating = false;
  resetRunMachine();
  coastMotors();  // Freewheel when stopped so you can place robot by hand
  digitalWrite(LED_PIN, LOW);
  Serial.println("[STATE] STOPPED (Motors Coast)");
  enableWiFi();
}

void beginRun() {
  pendingAction = ACT_NONE;
  isCalibrating = false;
  resetRunMachine();
  disableWiFi();

  isRunning  = true;
  lastLoopUs = micros();
  digitalWrite(LED_PIN, HIGH);
  Serial.print("[STATE] RUN STARTED | Priority: ");
  Serial.println(priority == PRIORITY_LEFT ? "LEFT" : (priority == PRIORITY_RIGHT ? "RIGHT" : "NONE"));
}

// ================= CIRCULAR AUTO-CALIBRATION (200 Hz SAMPLING) =================
void beginCalibration() {
  pendingAction = ACT_NONE;
  isRunning     = false;
  resetRunMachine();
  brakeMotors();
  disableWiFi();

  for (int i = 0; i < 8; i++) {
    canvasSum[i] = 0;
    sMin[i] = 1023;
    sMax[i] = 0;
  }
  canvasSamples = 0;
  isCalibrating = true;
  calStartMs    = millis();
  lastCalMs     = 0;
  calNote       = "Calibrating all 8 analog sensors...";
  Serial.println("\n[CAL] Starting 8-sensor circular auto-calibration (park beside line on canvas)...");
}

void finishCalibration() {
  isCalibrating = false;
  coastMotors();
  digitalWrite(LED_PIN, LOW);

  int votesBlackHigh = 0;
  int votesBlackLow  = 0;
  String lowSpanList = "";

  Serial.println("===== 8-SENSOR CALIBRATION REPORT =====");
  for (int i = 0; i < 8; i++) {
    int canvasAvg = (canvasSamples > 0) ? (int)(canvasSum[i] / canvasSamples) : sMin[i];
    int span = sMax[i] - sMin[i];
    int mid  = (sMin[i] + sMax[i]) / 2;

    if (span >= MIN_VALID_SPAN) {
      bool lineIsHigher = (canvasAvg < mid);
      bool isBlackHigh  = (trackMode == MODE_BLACK_ON_WHITE) ? lineIsHigher : !lineIsHigher;
      if (isBlackHigh) votesBlackHigh++;
      else             votesBlackLow++;
    } else {
      if (lowSpanList.length() > 0) lowSpanList += ",";
      lowSpanList += "S" + String(i);
      sMin[i] = max(0, canvasAvg - 150);
      sMax[i] = min(1023, canvasAvg + 150);
    }

    Serial.printf("S%d (GPIO %2d) | Canvas:%4d | Min:%4d | Max:%4d | Span:%4d%s\n",
                  i, S_PIN[i], canvasAvg, sMin[i], sMax[i], span,
                  (span < MIN_VALID_SPAN) ? " [LOW SPAN!]" : "");
  }

  if (votesBlackHigh + votesBlackLow > 0) {
    blackReadsHigh = (votesBlackHigh >= votesBlackLow);
  }

  String modeTag = (trackMode == MODE_BLACK_ON_WHITE) ? "Blk/Wht" : "Wht/Blk";
  calNote = (lowSpanList.length() == 0)
            ? ("All 8 OK (" + modeTag + ", Line=" + (effectiveLineHigh() ? "HIGH)" : "LOW)"))
            : ("Low span on " + lowSpanList + " (park closer to line)");

  calCounter++;
  saveSettings();
  enableWiFi();
}

void updateCalibration() {
  unsigned long elapsed = millis() - calStartMs;

  if (millis() - lastLedMs >= 90) {
    lastLedMs = millis();
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
  }

  // 5ms (200 Hz) sampling so the 16cm sweeping arc never skips over thin tape
  if (millis() - lastCalMs < 5) return;
  lastCalMs = millis();

  if (elapsed < CAL_CANVAS_MS) {
    brakeMotors();
    for (int i = 0; i < 8; i++) {
      int a = readAnalogAvg(S_PIN[i]);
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

    for (int i = 0; i < 8; i++) {
      int a = readAnalogAvg(S_PIN[i]);
      sRaw[i] = a;
      if (a < sMin[i]) sMin[i] = a;
      if (a > sMax[i]) sMax[i] = a;
    }
    return;
  }

  finishCalibration();
}

// ================= POLOLU INTERSECTION DECISION & FINISH LOGIC =================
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

// Finish-pad confirmation logic adapted for 8 sensors
void checkFinish(unsigned long now) {
  if (runState != STATE_FOLLOW &&
      runState != STATE_SCAN_JUNCTION &&
      runState != STATE_INCH_TO_AXLE) {
    checkingFinish = false;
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

  for (int i = 0; i < 8; ++i) {
    if (sNorm[i] < FINISH_WHITE) {
      checkingFinish = false;
      return;
    }
  }

  if (!checkingFinish || (now - finishLastMs) > 12) finishStartMs = now;
  checkingFinish = true;
  finishLastMs   = now;
  if ((now - finishStartMs) < FINISH_CONFIRM_MS) return;

  brakeMotors();
  isRunning = false;
  resetRunMachine();
  finished      = true;
  finishBraking = true;
  finishStartMs = now;
  Serial.println("[STATE] FINISHED");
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

  // -------- STATE 2: INCH 16cm FORWARD TO ALIGN WHEEL AXLE ON INTERSECTION / DEAD-END --------
  if (runState == STATE_INCH_TO_AXLE) {
    setMotors(INCH_SPEED, INCH_SPEED);
    if (checkingFinish) return;

    // Keep catching skewed side branches while still crossing the intersection tape
    if (elapsed < STRAIGHT_CHECK_MS) {
      int lCnt, rCnt;
      countActiveSides(lCnt, rCnt);
      if (sNorm[0] >= ACTIVE_THRESH && lCnt >= 2) foundLeft  = true;
      if (sNorm[7] >= ACTIVE_THRESH && rCnt >= 2) foundRight = true;
    }

    // Early straight-path verification: once the sensor bar clears the branch tape
    // (before 16cm of blind travel can drift off-line), if Straight wins priority, resume PD now!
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
      Serial.println("[SAFETY] Line not found during stationary turn -> stopping.");
      stopAll();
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

  // 1. Line Lost -> Advance wheel axle 16cm (inchMs) to end of line, then U-Turn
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

  // 2. Perpendicular Branch / 90-Deg Corner Detection -> Enter Pololu 16cm Axle Alignment
  if (now >= junctionCooldownEnd) {
    int lCnt, rCnt;
    countActiveSides(lCnt, rCnt);
    bool trigLeft  = (sNorm[0] >= ACTIVE_THRESH && lCnt >= 3);
    bool trigRight = (sNorm[7] >= ACTIVE_THRESH && rCnt >= 3);

    if (trigLeft || trigRight) {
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

// ================= WEB DASHBOARD HTML =================
const char DASHBOARD_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>LFR Tuner (16cm + DRV8833)</title>
<style>
  body{font-family:system-ui,sans-serif;background:#111827;color:#f3f4f6;margin:0;padding:12px}
  .card{background:#1f2937;border-radius:10px;padding:14px;margin-bottom:12px;max-width:500px;margin-inline:auto}
  h2{margin:0 0 10px;font-size:17px;display:flex;justify-content:space-between;align-items:center}
  .badge{font-size:11px;padding:3px 8px;border-radius:99px;background:#374151}
  .on{background:#16a34a}.off{background:#d97706}
  .mode-pill{font-size:11px;padding:2px 8px;border-radius:99px;font-weight:600}
  .m-blk{background:#f3f4f6;color:#111827}
  .m-wht{background:#111827;color:#f3f4f6;border:1px solid #9ca3af}
  .bars{display:grid;grid-template-columns:repeat(8,1fr);gap:5px;height:84px;align-items:end;margin:8px 0 4px}
  .col{display:flex;flex-direction:column;align-items:center;height:100%;justify-content:flex-end}
  .bar{width:100%;background:#38bdf8;border-radius:4px 4px 0 0;min-height:3px;transition:height .1s}
  .adc2{background:#6b7280}
  .lbl{font-size:10px;color:#d1d5db;margin-top:3px;text-align:center}
  .sub{font-size:9px;color:#9ca3af;text-align:center;line-height:1.25}
  .rawgrid{display:grid;grid-template-columns:repeat(8,1fr);gap:4px;margin-bottom:8px}
  .row{display:grid;grid-template-columns:104px 1fr 66px;gap:8px;align-items:center;margin:7px 0;font-size:13px}
  input[type=number],select{width:100%;padding:6px;border-radius:6px;border:1px solid #4b5563;background:#111827;color:#fff;box-sizing:border-box}
  input[type=range]{width:100%}
  .btns{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-top:9px}
  button{padding:10px;border:none;border-radius:8px;font-weight:600;color:#fff;cursor:pointer;font-size:13px}
  .b-start{background:#16a34a}.b-cal{background:#d97706}.b-apply{background:#2563eb}.b-save{background:#7c3aed}
  .meta{display:flex;justify-content:space-between;align-items:center;font-size:12px;color:#d1d5db;margin-top:4px}
  .note{font-size:12px;color:#fbbf24;margin-top:6px;min-height:16px}
  .banner{font-size:12px;background:#374151;border-left:3px solid #38bdf8;padding:8px 10px;border-radius:6px;margin-top:8px;line-height:1.4}
</style>
</head>
<body>
<div class="card">
  <h2>LFR Dashboard <span id="st" class="badge on">TUNING (WI-FI ON)</span></h2>
  <div class="bars" id="bars"></div>
  <div class="rawgrid" id="raws"></div>
  <div class="meta">
    <span>Preview Err (S1-S6): <b id="err">0.0</b></span>
    <span id="mpill" class="mode-pill m-wht">WHITE LINE / BLACK</span>
  </div>
  <div class="note" id="cnote"></div>
  <div class="banner" id="banner">
    Buttons: <b>Left (D23)</b> = Left Priority Run, <b>Mid (D22)</b> = Auto-Cal, <b>Right (D21)</b> = Right Priority Run. Press <b>any button</b> while active to stop &amp; restore Wi-Fi.
  </div>
  <div class="btns">
    <button class="b-start" onclick="launch('start')">START RUN (WI-FI OFF)</button>
    <button class="b-cal" onclick="launch('cal')">AUTO-CAL (WI-FI OFF)</button>
  </div>
</div>

<div class="card">
  <h2>Track, PD &amp; 16cm Axle Alignment</h2>
  <div class="row"><span>Track Mode</span>
    <select id="tmode" style="grid-column:span 2" onchange="apply(0)">
      <option value="0">Black Line on White Canvas</option>
      <option value="1">White Line on Black Canvas</option>
    </select>
  </div>
  <div class="row"><span>Priority</span>
    <select id="prio" style="grid-column:span 2">
      <option value="0">None (Straight &gt; 90&deg; L-Turns)</option>
      <option value="1">Left Priority (L &gt; S &gt; R &gt; U)</option>
      <option value="2">Right Priority (R &gt; S &gt; L &gt; U)</option>
    </select>
  </div>
  <div class="row"><span>Kp</span><input type="range" id="kp_r" min="0" max="10" step="0.05" oninput="sync('kp',this.value)"><input type="number" id="kp" step="0.05" oninput="sync('kp_r',this.value)"></div>
  <div class="row"><span>Ki</span><input type="range" id="ki_r" min="0" max="0.2" step="0.002" oninput="sync('ki',this.value)"><input type="number" id="ki" step="0.002" oninput="sync('ki_r',this.value)"></div>
  <div class="row"><span>Kd</span><input type="range" id="kd_r" min="0" max="60" step="0.5" oninput="sync('kd',this.value)"><input type="number" id="kd" step="0.5" oninput="sync('kd_r',this.value)"></div>
  <div class="row"><span>Base Spd</span><input type="range" id="base_r" min="0" max="255" step="5" oninput="sync('base',this.value)"><input type="number" id="base" step="5" oninput="sync('base_r',this.value)"></div>
  <div class="row"><span>Curve Slow</span><input type="range" id="cslow_r" min="0" max="1.2" step="0.05" oninput="sync('cslow',this.value)"><input type="number" id="cslow" step="0.05" oninput="sync('cslow_r',this.value)"></div>
  <div class="row"><span>Max PWM</span><input type="range" id="max_r" min="0" max="255" step="5" oninput="sync('max',this.value)"><input type="number" id="max" step="5" oninput="sync('max_r',this.value)"></div>
  <div class="row"><span>Min PWM</span><input type="range" id="minp_r" min="-255" max="0" step="5" oninput="sync('minp',this.value)"><input type="number" id="minp" min="-255" max="0" step="5" oninput="sync('minp_r',this.value)"></div>
  <div class="row"><span>Turn Spd</span><input type="range" id="tspd_r" min="60" max="255" step="5" oninput="sync('tspd',this.value)"><input type="number" id="tspd" step="5" oninput="sync('tspd_r',this.value)"></div>
  <div class="row"><span>Axle Inch ms</span><input type="range" id="inch_r" min="60" max="650" step="10" oninput="sync('inch',this.value)"><input type="number" id="inch" min="20" max="800" step="10" oninput="sync('inch_r',this.value)"></div>
  <div class="row"><span>Cal Spd</span><input type="range" id="cspd_r" min="60" max="220" step="5" oninput="sync('cspd',this.value)"><input type="number" id="cspd" step="5" oninput="sync('cspd_r',this.value)"></div>
  <div class="btns">
    <button class="b-apply" onclick="apply(0)">Apply Live</button>
    <button class="b-save" onclick="apply(1)">Apply &amp; Save</button>
  </div>
  <div id="msg" style="font-size:12px;color:#34d399;margin-top:8px;min-height:16px"></div>
</div>

<script>
const barsEl = document.getElementById('bars');
const rawsEl = document.getElementById('raws');
for (let i = 0; i < 8; i++) {
  const isAdc2 = (i === 0 || i === 7);
  barsEl.innerHTML += `<div class="col"><div id="b${i}" class="bar ${isAdc2?'adc2':''}" style="height:4%"></div><div class="lbl">S${i}</div></div>`;
  rawsEl.innerHTML += `<div class="sub"><b id="r${i}">-</b><br><span id="mm${i}">-</span></div>`;
}
let loaded = false;
function sync(id, val){ document.getElementById(id).value = val; }

function updateModePill(mode){
  const p = document.getElementById('mpill');
  if (mode == 1) {
    p.textContent = 'WHITE LINE / BLACK';
    p.className = 'mode-pill m-wht';
  } else {
    p.textContent = 'BLACK LINE / WHITE';
    p.className = 'mode-pill m-blk';
  }
}

async function launch(a){
  try {
    await fetch('/cmd?a=' + a);
    const st = document.getElementById('st');
    const bn = document.getElementById('banner');
    st.className = 'badge off';
    if (a === 'start') {
      st.textContent = 'RUNNING (WI-FI OFF)';
      bn.innerHTML = '<b>Wi-Fi turned OFF for full 8-sensor run.</b> Press <b>any button</b> on the robot to stop and bring Wi-Fi back.';
    } else {
      st.textContent = 'CALIBRATING (WI-FI OFF)';
      bn.innerHTML = '<b>Wi-Fi turned OFF for 8-sensor Auto-Cal (~4s).</b> Place robot on canvas beside the line. Wi-Fi will restart automatically when finished.';
    }
  } catch(e){}
}

async function apply(save){
  const q = new URLSearchParams({
    kp: document.getElementById('kp').value,
    ki: document.getElementById('ki').value,
    kd: document.getElementById('kd').value,
    base: document.getElementById('base').value,
    cslow: document.getElementById('cslow').value,
    max: document.getElementById('max').value,
    minp: document.getElementById('minp').value,
    tspd: document.getElementById('tspd').value,
    inch: document.getElementById('inch').value,
    cspd: document.getElementById('cspd').value,
    prio: document.getElementById('prio').value,
    tmode: document.getElementById('tmode').value,
    save: save
  });
  await fetch('/set?' + q.toString());
  updateModePill(document.getElementById('tmode').value);
  document.getElementById('msg').textContent = save ? 'Applied & saved to flash!' : 'Applied live!';
  setTimeout(()=>document.getElementById('msg').textContent='', 2000);
}

async function pollNow(){
  try {
    const r = await fetch('/status');
    const d = await r.json();
    const st = document.getElementById('st');
    st.textContent = 'TUNING (WI-FI ON)';
    st.className = 'badge on';
    document.getElementById('err').textContent = d.err.toFixed(1);
    document.getElementById('cnote').textContent = 'Cal: ' + d.cnote;
    updateModePill(d.tmode);
    for (let i = 0; i < 8; i++) {
      const isAdc2 = (i === 0 || i === 7);
      document.getElementById('b'+i).style.height = isAdc2 ? '12%' : (Math.max(4, d.s[i]/10) + '%');
      document.getElementById('r'+i).textContent = (d.raw[i] < 0) ? 'ADC2' : d.raw[i];
      document.getElementById('mm'+i).textContent = d.mn[i] + '-' + d.mx[i];
    }
    if (!loaded) {
      ['kp','ki','kd','base','cslow','max','minp','tspd','inch','cspd'].forEach(k=>{ sync(k, d[k]); sync(k+'_r', d[k]); });
      document.getElementById('prio').value = d.prio;
      document.getElementById('tmode').value = d.tmode;
      loaded = true;
    }
  } catch(e){
    const st = document.getElementById('st');
    if (st.textContent.indexOf('WI-FI ON') !== -1) {
      st.textContent = 'DISCONNECTED';
      st.className = 'badge off';
    }
  }
}
pollNow();
setInterval(pollNow, 400);
</script>
</body>
</html>
)rawliteral";

// ================= WEB SERVER ROUTES =================
void handleRoot() {
  server.send_P(200, "text/html", DASHBOARD_HTML);
}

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
  server.send(200, "application/json", json);
}

void handleSet() {
  if (server.hasArg("kp"))    Kp        = server.arg("kp").toFloat();
  if (server.hasArg("ki"))    Ki        = server.arg("ki").toFloat();
  if (server.hasArg("kd"))    Kd        = server.arg("kd").toFloat();
  if (server.hasArg("base"))  baseSpeed = constrain(server.arg("base").toInt(), 0, 255);
  if (server.hasArg("cslow")) curveSlow = constrain(server.arg("cslow").toFloat(), 0.0f, 1.5f);
  if (server.hasArg("max"))   maxSpeed  = constrain(server.arg("max").toInt(), 0, 255);
  if (server.hasArg("minp"))  minSpeed  = constrain(server.arg("minp").toInt(), -255, 0);
  if (server.hasArg("tspd"))  turnSpeed = constrain(server.arg("tspd").toInt(), 60, 255);
  if (server.hasArg("inch"))  inchMs    = constrain(server.arg("inch").toInt(), 20, 800);
  if (server.hasArg("cspd"))  calSpeed  = constrain(server.arg("cspd").toInt(), 60, 255);
  if (server.hasArg("prio"))  priority  = constrain(server.arg("prio").toInt(), 0, 2);
  if (server.hasArg("tmode")) trackMode = constrain(server.arg("tmode").toInt(), 0, 1);
  if (server.hasArg("save") && server.arg("save").toInt() == 1) {
    saveSettings();
  }
  server.send(200, "text/plain", "OK");
}

void handleCmd() {
  String a = server.arg("a");
  if (a == "start") {
    pendingAction = ACT_RUN;
    pendingAtMs   = millis() + WIFI_GRACE_MS;
  } else if (a == "cal") {
    pendingAction = ACT_CAL;
    pendingAtMs   = millis() + WIFI_GRACE_MS;
  }
  server.send(200, "text/plain", "OK");
}

// ================= BUTTON HANDLER =================
void pollButtons() {
  if (millis() - lastBtnMs < 40) return;
  lastBtnMs = millis();

  bool swL = (digitalRead(SW_LEFT)  == LOW);
  bool swM = (digitalRead(SW_MID)   == LOW);
  bool swR = (digitalRead(SW_RIGHT) == LOW);

  bool pressedL = (swL && !prevSwLeft);
  bool pressedM = (swM && !prevSwMid);
  bool pressedR = (swR && !prevSwRight);

  if (pressedL || pressedM || pressedR) {
    if (isRunning || isCalibrating) {
      stopAll();
    } else if (pressedL) {
      priority = PRIORITY_LEFT;
      beginRun();
    } else if (pressedM) {
      beginCalibration();
    } else if (pressedR) {
      priority = PRIORITY_RIGHT;
      beginRun();
    }
  }

  prevSwLeft  = swL;
  prevSwMid   = swM;
  prevSwRight = swR;
}

// ================= SETUP & LOOP =================
void setup() {
  Serial.begin(115200);
  analogReadResolution(10);
  analogSetAttenuation(ADC_11db);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  pinMode(SW_LEFT,  INPUT_PULLUP);
  pinMode(SW_MID,   INPUT_PULLUP);
  pinMode(SW_RIGHT, INPUT_PULLUP);

  initDRV8833PWM();
  coastMotors();

  for (int i = 0; i < 8; i++) {
    pinMode(S_PIN[i], INPUT);
  }

  loadSettings();

  server.on("/", handleRoot);
  server.on("/status", handleStatus);
  server.on("/set", handleSet);
  server.on("/cmd", handleCmd);

  enableWiFi();
}

void loop() {
  if (finishBraking && (millis() - finishStartMs) >= FINISH_BRAKE_MS) {
    coastMotors();
    finishBraking = false;
    enableWiFi();
  }
  if (finished && !isRunning && !isCalibrating) {
    digitalWrite(LED_PIN, ((millis() - finishStartMs) / 200u) % 2 == 0);
  }

  if (wifiEnabled) {
    server.handleClient();
  }

  pollButtons();

  if (pendingAction != ACT_NONE && millis() >= pendingAtMs) {
    PendingAction act = pendingAction;
    pendingAction = ACT_NONE;
    if (act == ACT_RUN) beginRun();
    else if (act == ACT_CAL) beginCalibration();
    return;
  }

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