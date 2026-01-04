#include <Arduino.h>
#include <math.h>
#include <stdlib.h>

// ==================== PINS (UNCHANGED) ====================
const int vcc_pin = 42;

// Front ultrasonic
const int front_Trig = 11;
const int front_Echo = 13;

// Side sensor A (AUTOPARK right)
const int sideA_Trig = 8;
const int sideA_Echo = 10;

// Side sensor B (BLIND SPOT right, also used as autopark LEFT sensor)
const int sideB_Trig = 52;
const int sideB_Echo = 53;

const int buzzer_Pin = 34;

// Motor pins (UNCHANGED)
#define FL_EN 2
#define FL_IN1 48
#define FL_IN2 46
#define FR_EN 3
#define FR_IN1 47
#define FR_IN2 49
#define LR_EN 4
#define LR_IN1 22
#define LR_IN2 24
#define RR_EN 5
#define RR_IN1 28
#define RR_IN2 26

// ==================== POWER CAP (UNCHANGED) ====================
const float MAX_POWER = 0.45f;

// ==================== TRIMS (UNCHANGED VALUES) ====================
// Autopark trims
float AP_TRIM_FL = 1.12f;
float AP_TRIM_FR = 0.98f;
float AP_TRIM_LR = 1.15f;
float AP_TRIM_RR = 0.98f;

// Cruise trims
float CR_TRIM_FL = 0.98f;
float CR_TRIM_FR = 1.00f;
float CR_TRIM_LR = 0.93f;
float CR_TRIM_RR = 1.00f;

// ==================== AUTOPARK CONFIG (FROM YOUR SKETCH) ====================
const float AP_POWER = 0.50f;

const float CAR_LENGTH_CM = 25.5f;
const unsigned long ONE_L_MS = 583;

const float CM_PER_MS_FWD = CAR_LENGTH_CM / (float)ONE_L_MS;
const float MS_PER_CM_FWD = (float)ONE_L_MS / CAR_LENGTH_CM;

const float SCAN_DIST_CM = 1.4f * CAR_LENGTH_CM;
const unsigned long SCAN_MS_CONT = (unsigned long)(SCAN_DIST_CM * MS_PER_CM_FWD + 0.5f);
const float STEP_COMP = 1.8f;
const unsigned long SCAN_MOVE_TARGET_MS = (unsigned long)(SCAN_MS_CONT * STEP_COMP + 0.5f);

const float PARK_MOVE_CM = 0.9f * CAR_LENGTH_CM;
const unsigned long PARK_MOVE_MS = (unsigned long)(PARK_MOVE_CM * MS_PER_CM_FWD + 0.5f);

const float CAR_WIDTH_CM = 15.0f;
const float STRAFE_SCALE = 3.6f;
const float MS_PER_CM_STRAFE = MS_PER_CM_FWD * STRAFE_SCALE;
const unsigned long PARK_SIDE_MS = (unsigned long)(CAR_WIDTH_CM * MS_PER_CM_STRAFE + 0.5f);

const float DEPTH_OK_CM   = 16.0f;
const float DEPTH_HYST_CM = 1.0f;

const float MIN_GAP_CM    = 26.0f;
const float FRONT_STOP_CM = 10.0f;

const unsigned long BURST_MOVE_MS = 135;
const unsigned long BURST_STOP_MS = 125;
const unsigned long MEASURE_SETTLE_MS = 25;
const unsigned long SCAN_GRACE_MOVE_MS = 300;

const int EDGE_CONFIRM_POINTS = 2;
const int DEPTH_CONFIRM_POINTS = 3;

const unsigned long EXIT_TO_PARK_BACK_MS = PARK_MOVE_MS + 30;
const unsigned long DEPTH_ADJUST_STEP_MS = 80;
const int DEPTH_ADJUST_STEPS_MAX = 6;
const unsigned long BETWEEN_MS = 250;

// ==================== AUTOPARK STATE MACHINE ====================
// ✅ MUST be above any functions that use it
enum APStage {
  AP_IDLE = 0,
  AP_SCANNING,
  AP_RETURNING,
  AP_POSITIONING,
  AP_DEPTHCHECK,
  AP_STRAFE,
  AP_DONE,
  AP_ABORT
};

// ✅ Forward declaration fixes Arduino auto-prototype issue
void ap_setStage(APStage s, float prog);

// ==================== AUTOPARK GLOBALS ====================
bool ap_active = false;
bool ap_cancel = false;
char ap_side = 'R';          // 'R' or 'L'
APStage ap_stage = AP_IDLE;
unsigned long ap_stageStart = 0;
float ap_progress = 0.0f;

unsigned long ap_enterMs = 0, ap_exitMs = 0, ap_totalMs = 0;
bool ap_enterFound = false, ap_exitFound = false;

// Candidate confirm variables (scan)
bool ap_startOpen = false;
bool ap_openState = false;
bool ap_candActive = false;
bool ap_candToOpen = false;
int ap_candCount = 0;
unsigned long ap_candStartMs = 0;
unsigned long ap_moved = 0;
unsigned long ap_limit = 0;

// ==================== ULTRASONIC ====================
const unsigned long PULSE_TIMEOUT_US = 30000UL;

float pingCM(int trig, int echo) {
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);

  unsigned long d = pulseIn(echo, HIGH, PULSE_TIMEOUT_US);
  if (d == 0) return -1.0f;
  return (d * 0.0343f) / 2.0f;
}

float readMedian3(int trig, int echo) {
  float a = pingCM(trig, echo); delayMicroseconds(120);
  float b = pingCM(trig, echo); delayMicroseconds(120);
  float c = pingCM(trig, echo);

  if (a < 0) a = 400;
  if (b < 0) b = 400;
  if (c < 0) c = 400;

  if (a > b) { float t=a; a=b; b=t; }
  if (b > c) { float t=b; b=c; c=t; }
  if (a > b) { float t=a; a=b; b=t; }

  return (b >= 399) ? -1.0f : b;
}

// ==================== MOTORS ====================
float clampf(float x, float lo, float hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

void setMotor(int IN1, int IN2, int EN, float p) {
  p = clampf(p, -1.0f, 1.0f);
  int pwm = constrain((int)(fabs(p) * 255.0f), 0, 255);

  digitalWrite(IN1, p > 0 ? HIGH : LOW);
  digitalWrite(IN2, p < 0 ? HIGH : LOW);
  analogWrite(EN, pwm);
}

void stopRobot() {
  setMotor(FL_IN1, FL_IN2, FL_EN, 0);
  setMotor(FR_IN1, FR_IN2, FR_EN, 0);
  setMotor(LR_IN1, LR_IN2, LR_EN, 0);
  setMotor(RR_IN1, RR_IN2, RR_EN, 0);
}

void mecanumDrive(float vx, float vy, float wz, float maxP, int mode) {
  float fl = vy + vx + wz;
  float fr = vy - vx - wz;
  float lr = vy - vx + wz;
  float rr = vy + vx - wz;

  float m = fabs(fl);
  if (fabs(fr) > m) m = fabs(fr);
  if (fabs(lr) > m) m = fabs(lr);
  if (fabs(rr) > m) m = fabs(rr);
  if (m > 1.0f) { fl/=m; fr/=m; lr/=m; rr/=m; }

  maxP = clampf(maxP, 0.0f, MAX_POWER);
  fl *= maxP; fr *= maxP; lr *= maxP; rr *= maxP;

  float tFL, tFR, tLR, tRR;
  if (mode == 1) {
    tFL = CR_TRIM_FL; tFR = CR_TRIM_FR; tLR = CR_TRIM_LR; tRR = CR_TRIM_RR;
  } else {
    tFL = AP_TRIM_FL; tFR = AP_TRIM_FR; tLR = AP_TRIM_LR; tRR = AP_TRIM_RR;
  }

  fl *= tFL; fr *= tFR; lr *= tLR; rr *= tRR;

  fl = clampf(fl, -MAX_POWER, MAX_POWER);
  fr = clampf(fr, -MAX_POWER, MAX_POWER);
  lr = clampf(lr, -MAX_POWER, MAX_POWER);
  rr = clampf(rr, -MAX_POWER, MAX_POWER);

  setMotor(FL_IN1, FL_IN2, FL_EN, fl);
  setMotor(FR_IN1, FR_IN2, FR_EN, fr);
  setMotor(LR_IN1, LR_IN2, LR_EN, lr);
  setMotor(RR_IN1, RR_IN2, RR_EN, rr);
}

// ==================== BUZZER (non-blocking) ====================
int g_buzzerLevel = 0;
unsigned long g_buzzT = 0;
bool g_buzzOn = false;

void buzzerUpdate() {
  unsigned long now = millis();

  if (g_buzzerLevel <= 0) {
    noTone(buzzer_Pin);
    g_buzzOn = false;
    return;
  }
  if (g_buzzerLevel >= 3) {
    tone(buzzer_Pin, 1000);
    g_buzzOn = true;
    return;
  }

  unsigned long period = (g_buzzerLevel == 1) ? 300 : 150;

  if (now - g_buzzT >= period) {
    g_buzzT = now;
    g_buzzOn = !g_buzzOn;
    if (g_buzzOn) tone(buzzer_Pin, 1000);
    else noTone(buzzer_Pin);
  }
}

// ==================== AUTOPARK HELPERS ====================
float ap_sideDist() {
  if (ap_side == 'R') return readMedian3(sideA_Trig, sideA_Echo);
  return readMedian3(sideB_Trig, sideB_Echo);
}

float ap_frontDist() {
  return readMedian3(front_Trig, front_Echo);
}

bool ap_updateOpenState(bool currentOpen, float d) {
  if (!currentOpen && d >= (DEPTH_OK_CM + DEPTH_HYST_CM)) return true;
  if ( currentOpen && d <= (DEPTH_OK_CM - DEPTH_HYST_CM)) return false;
  return currentOpen;
}

// ✅ Now APStage type is known here
void ap_setStage(APStage s, float prog) {
  ap_stage = s;
  ap_stageStart = millis();
  ap_progress = prog;

  Serial1.print("AP,");
  Serial1.print(ap_active ? 1 : 0);
  Serial1.print(",");
  Serial1.print((int)ap_stage);
  Serial1.print(",");
  Serial1.print(ap_progress, 1);
  Serial1.print(",");
  Serial1.println(ap_side == 'R' ? "right" : "left");
}

void ap_driveAngle(float angleDeg, float pwr) {
  float rad = angleDeg * PI / 180.0f;
  float vy = cos(rad);
  float vx = sin(rad);
  mecanumDrive(vx, vy, 0.0f, pwr, 2);
}

unsigned long ap_burstMove(float angleDeg, unsigned long moveMs) {
  unsigned long start = millis();
  while (millis() - start < moveMs) {
    if (ap_cancel) break;
    if ((int)angleDeg == 0) {
      float df = ap_frontDist();
      if (df > 0 && df < FRONT_STOP_CM) break;
    }
    ap_driveAngle(angleDeg, AP_POWER);
    delay(10);
  }
  stopRobot();
  unsigned long actual = millis() - start;
  if (actual > moveMs + 20) actual = moveMs;
  return actual;
}

unsigned long ap_stepMove(float angleDeg, unsigned long targetMoveMs) {
  unsigned long moved = 0;
  while (moved < targetMoveMs && !ap_cancel) {
    unsigned long remaining = targetMoveMs - moved;
    unsigned long chunk = (remaining < BURST_MOVE_MS) ? remaining : BURST_MOVE_MS;
    moved += ap_burstMove(angleDeg, chunk);
    delay(BURST_STOP_MS);
  }
  return moved;
}

bool ap_depthOKStable(unsigned long timeoutMs) {
  unsigned long start = millis();
  int ok = 0;
  while (millis() - start < timeoutMs) {
    if (ap_cancel) return false;
    float d = ap_sideDist();
    if (d > 0 && d >= DEPTH_OK_CM) ok++;
    else ok = 0;
    if (ok >= DEPTH_CONFIRM_POINTS) return true;
    delay(60);
  }
  return false;
}

bool ap_adjustDepthIntoGapIfNeeded() {
  for (int i=0;i<DEPTH_ADJUST_STEPS_MAX;i++) {
    if (ap_cancel) return false;
    float d = ap_sideDist();
    if (d > 0 && d >= DEPTH_OK_CM) return true;
    ap_burstMove(0, DEPTH_ADJUST_STEP_MS);
    delay(120);
  }
  return false;
}

void ap_scanForwardEdgesStep(unsigned long baseTargetMoveMs) {
  float d0 = ap_sideDist();
  if (d0 <= 0) d0 = 400.0f;

  ap_startOpen = (d0 >= DEPTH_OK_CM);
  ap_openState = ap_startOpen;

  ap_enterFound = false;
  ap_exitFound  = false;
  ap_enterMs = 0;
  ap_exitMs  = 0;

  ap_moved = 0;
  ap_limit = baseTargetMoveMs;

  ap_candActive = false;
  ap_candToOpen = false;
  ap_candCount = 0;
  ap_candStartMs = 0;

  while (!ap_cancel) {
    if (ap_enterFound && !ap_exitFound && ap_openState && ap_limit == baseTargetMoveMs) {
      ap_limit = baseTargetMoveMs + SCAN_GRACE_MOVE_MS;
    }

    if (ap_moved >= ap_limit) break;

    unsigned long remaining = ap_limit - ap_moved;
    unsigned long chunk = (remaining < BURST_MOVE_MS) ? remaining : BURST_MOVE_MS;

    unsigned long actualChunk = ap_burstMove(0, chunk);
    ap_moved += actualChunk;

    delay(MEASURE_SETTLE_MS);

    float d = ap_sideDist();
    if (d <= 0) d = 400.0f;

    bool proposed = ap_updateOpenState(ap_openState, d);
    unsigned long approxEdge = (ap_moved > actualChunk/2) ? (ap_moved - actualChunk/2) : ap_moved;

    if (proposed != ap_openState) {
      bool toOpen = proposed;

      if (!ap_startOpen && !ap_enterFound && !toOpen) {
        // ignore
      } else if (ap_enterFound && toOpen) {
        // ignore reopening
      } else {
        if (!ap_candActive || ap_candToOpen != toOpen) {
          ap_candActive = true;
          ap_candToOpen = toOpen;
          ap_candCount = 1;
          ap_candStartMs = approxEdge;
        } else {
          ap_candCount++;
        }

        if (ap_candCount >= EDGE_CONFIRM_POINTS) {
          if (!ap_startOpen && !ap_enterFound && ap_candToOpen) {
            ap_enterFound = true;
            ap_enterMs = ap_candStartMs;
          } else if (!ap_exitFound && (ap_startOpen || ap_enterFound) && !ap_candToOpen) {
            ap_exitFound = true;
            ap_exitMs = ap_candStartMs;
          }

          ap_openState = ap_candToOpen;
          ap_candActive = false;
          ap_candCount = 0;

          if (!ap_startOpen && ap_enterFound && ap_exitFound) break;
          if ( ap_startOpen && ap_exitFound) break;
        }
      }
    } else {
      ap_candActive = false;
      ap_candCount = 0;
    }

    delay(BURST_STOP_MS);
  }

  if (ap_startOpen) {
    ap_enterFound = true;
    ap_enterMs = 0;
  }

  ap_totalMs = ap_moved;
}

bool ap_runOnce() {
  ap_setStage(AP_SCANNING, 10.0f);

  ap_scanForwardEdgesStep(SCAN_MOVE_TARGET_MS);
  if (ap_cancel) return false;
  if (!ap_enterFound) return false;

  unsigned long gapMoveMs = 0;
  if (ap_exitFound && ap_exitMs > ap_enterMs) gapMoveMs = ap_exitMs - ap_enterMs;
  else gapMoveMs = (ap_totalMs > ap_enterMs) ? (ap_totalMs - ap_enterMs) : 0;

  float gapCm = (float)gapMoveMs * CM_PER_MS_FWD;
  if (gapCm < MIN_GAP_CM) return false;

  ap_setStage(AP_RETURNING, 35.0f);

  unsigned long refMoveMs = ap_exitFound ? ap_exitMs : ap_totalMs;
  unsigned long backToRef = (ap_totalMs > refMoveMs) ? (ap_totalMs - refMoveMs) : 0;

  ap_stepMove(180, backToRef);
  delay(BETWEEN_MS);
  if (ap_cancel) return false;

  ap_setStage(AP_POSITIONING, 55.0f);
  ap_stepMove(180, EXIT_TO_PARK_BACK_MS);
  delay(200);
  if (ap_cancel) return false;

  ap_setStage(AP_DEPTHCHECK, 70.0f);
  if (!ap_depthOKStable(900)) {
    if (!ap_adjustDepthIntoGapIfNeeded()) return false;
  }
  if (ap_cancel) return false;

  ap_setStage(AP_STRAFE, 85.0f);

  float angle = (ap_side == 'R') ? 90.0f : 270.0f;
  unsigned long t0 = millis();
  while (millis() - t0 < PARK_SIDE_MS) {
    if (ap_cancel) return false;
    ap_driveAngle(angle, AP_POWER);
    delay(10);
  }
  stopRobot();

  ap_setStage(AP_DONE, 100.0f);
  return true;
}

// ==================== COMMAND PARSING (UART from ESP32) ====================
static char cmdBuf[128];
static uint8_t cmdLen = 0;

float g_vx = 0, g_vy = 0, g_wz = 0, g_maxP = 0;
int g_mode = 0;
unsigned long g_lastCmdMs = 0;

float parseFloatField(char *&p) {
  while (*p == ',' || *p == ' ') p++;
  char *end = p;
  while (*end && *end != ',') end++;
  char saved = *end;
  *end = '\0';
  float v = (float)atof(p);
  *end = saved;
  p = end;
  return v;
}

int parseIntField(char *&p) {
  while (*p == ',' || *p == ' ') p++;
  char *end = p;
  long v = strtol(p, &end, 10);
  p = end;
  return (int)v;
}

void handleLine(char *line) {
  if (line[0] == 'D') {
    char *p = line + 1;
    float vx = parseFloatField(p);
    float vy = parseFloatField(p);
    float wz = parseFloatField(p);
    float maxP = parseFloatField(p);
    int mode = parseIntField(p);
    int buzz = parseIntField(p);

    g_vx = clampf(vx, -1.0f, 1.0f);
    g_vy = clampf(vy, -1.0f, 1.0f);
    g_wz = clampf(wz, -1.0f, 1.0f);
    g_maxP = clampf(maxP, 0.0f, MAX_POWER);
    g_mode = mode;
    g_buzzerLevel = constrain(buzz, 0, 3);

    g_lastCmdMs = millis();
    return;
  }

  if (line[0] == 'A') {
    if (strstr(line, "CANCEL")) {
      ap_cancel = true;
      return;
    }

    if (strstr(line, "START")) {
      ap_cancel = false;
      ap_active = true;

      if (strstr(line, ",L")) ap_side = 'L';
      else ap_side = 'R';

      ap_setStage(AP_SCANNING, 5.0f);
      bool ok = ap_runOnce();

      ap_active = false;
      ap_cancel = false;

      if (!ok) ap_setStage(AP_ABORT, 0.0f);
      return;
    }
  }
}

// ==================== TELEMETRY (UART to ESP32) ====================
unsigned long g_lastTelemMs = 0;

void sendTelemetry() {
  unsigned long now = millis();
  if (now - g_lastTelemMs < 50) return;
  g_lastTelemMs = now;

  float front = readMedian3(front_Trig, front_Echo);
  float rightCm = readMedian3(sideA_Trig, sideA_Echo);
  float leftCm  = readMedian3(sideB_Trig, sideB_Echo);
  float yawDeg = 0.0f;

  Serial1.print("T,");
  Serial1.print(now);
  Serial1.print(",");
  Serial1.print(front, 1);
  Serial1.print(",");
  Serial1.print(rightCm, 1);
  Serial1.print(",");
  Serial1.print(leftCm, 1);
  Serial1.print(",");
  Serial1.println(yawDeg, 1);
}

void readCommands() {
  while (Serial1.available()) {
    char c = (char)Serial1.read();
    if (c == '\n' || c == '\r') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = 0;
        handleLine(cmdBuf);
        cmdLen = 0;
      }
    } else {
      if (cmdLen < sizeof(cmdBuf) - 1) cmdBuf[cmdLen++] = c;
    }
  }
}

void setup() {
  Serial1.begin(115200);

  pinMode(vcc_pin, OUTPUT);
  digitalWrite(vcc_pin, HIGH);

  int pins[] = {
    FL_EN, FL_IN1, FL_IN2,
    FR_EN, FR_IN1, FR_IN2,
    LR_EN, LR_IN1, LR_IN2,
    RR_EN, RR_IN1, RR_IN2
  };
  for (int i = 0; i < 12; i++) pinMode(pins[i], OUTPUT);

  pinMode(front_Trig, OUTPUT);
  pinMode(front_Echo, INPUT);

  pinMode(sideA_Trig, OUTPUT);
  pinMode(sideA_Echo, INPUT);

  pinMode(sideB_Trig, OUTPUT);
  pinMode(sideB_Echo, INPUT);

  pinMode(buzzer_Pin, OUTPUT);

  stopRobot();
  g_lastCmdMs = millis();
}

void loop() {
  readCommands();

  unsigned long now = millis();
  if (!ap_active) {
    if (now - g_lastCmdMs > 200) {
      stopRobot();
      g_buzzerLevel = 0;
    } else {
      mecanumDrive(g_vx, g_vy, g_wz, g_maxP, g_mode);
    }
  }

  buzzerUpdate();
  sendTelemetry();
}
