/*
 * controller.ino — ESP32 2-Axis Servo & Laser Controller
 * =======================================================
 * Receives error signals from detector.py over Serial (115200 baud):
 *   ERR,<err_x>,<err_y>,<in_zone>\n
 *   NO_DETECT\n
 *
 * Hardware pins (ESP32):
 *   - D18 (GPIO 18) : Yaw servo   (left / right)
 *   - D19 (GPIO 19) : Pitch servo (up / down)
 *   - D23 (GPIO 23) : Laser module (LOW = ON for PNP transistor, HIGH = OFF)
 *
 * Uses the ESP32Servo library for 50 Hz servo PWM control.
 */

#include <Arduino.h>
#include <ESP32Servo.h>

// ── Pin Definitions ──────────────────────────────────────────────────────────
const int YAW_PIN   = 18;  // D18
const int PITCH_PIN = 19;  // D19
const int LASER_PIN = 23;  // D23

// ── Servo Pulse Configuration (50 Hz standard servo signal) ───────────────────
const int SERVO_FREQ_HZ = 50;
const int SERVO_MIN_US  = 500;
const int SERVO_MAX_US  = 2400;

Servo yawServo;
Servo pitchServo;

// ── Serial Configuration ─────────────────────────────────────────────────────
const long SERIAL_BAUD = 115200;
const unsigned long WATCHDOG_TIMEOUT_MS = 500;  // turn laser OFF if signal stops

// ── Servo Limits & Initial Angles ────────────────────────────────────────────
const float YAW_MIN   = 0.0f;
const float YAW_MAX   = 180.0f;
const float PITCH_MIN = 0.0f;
const float PITCH_MAX = 180.0f;

float yawAngle   = 90.0f;
float pitchAngle = 90.0f;

// ── Closed-Loop Adaptive PD Control Tuning ──────────────────────────────────
// Flip sign (+1 or -1) of KP and KD together if a servo moves opposite to target.
const float KP_YAW       = -0.018f; // proportional gain (deg per px of err_x)
const float KP_PITCH     = -0.018f; // proportional gain (deg per px of err_y)
const float KD_YAW       = -0.008f; // derivative damping (same sign as KP)
const float KD_PITCH     = -0.008f; // derivative damping (same sign as KP)
const float MAX_STEP     =  2.5f;   // max degrees per frame when far from center
const float MIN_STEP_FACTOR = 0.20f;// minimum speed factor near center (20% of MAX_STEP)
const float SLOW_ZONE_PX = 120.0f;  // distance (px) below which speed scales down
const int   DEADBAND_PX  = 12;      // stop moving when within this many px of center

int prevErrX = 0;
int prevErrY = 0;
bool hasPrevErr = false;

// ── Searching Phase Configuration (180-degree pan-tilt sweep on NO_DETECT) ──
const float SEARCH_YAW_MIN     =   5.0f;
const float SEARCH_YAW_MAX     = 175.0f;
const float SEARCH_PITCH_MIN   =  70.0f;
const float SEARCH_PITCH_MAX   = 140.0f;
const float SEARCH_YAW_STEP    =   1.2f;  // degrees per search tick
const float SEARCH_PITCH_STEP  =  15.0f;  // pitch step at each yaw turnaround
const unsigned long SEARCH_INTERVAL_MS = 25;

bool isSearching = false;
int searchYawDir = 1;
int searchPitchDir = 1;
unsigned long lastSearchMs = 0;

String serialBuffer = "";
unsigned long lastPacketMs = 0;

void setLaser(bool active) {
  digitalWrite(LASER_PIN, active ? LOW : HIGH);
}

float clampFloat(float val, float minVal, float maxVal) {
  if (val < minVal) return minVal;
  if (val > maxVal) return maxVal;
  return val;
}

void writeServoAngle(Servo &servo, float angle) {
  float clamped = clampFloat(angle, 0.0f, 180.0f);
  servo.write((int)roundf(clamped));
}

float computeAxisStep(int err, int prevErr, bool useDeriv, float kp, float kd, bool inZone) {
  if (abs(err) <= DEADBAND_PX) {
    return 0.0f;
  }

  // Scale max step down smoothly as displacement from center shrinks
  float distFactor = clampFloat(abs(err) / SLOW_ZONE_PX, MIN_STEP_FACTOR, 1.0f);
  if (inZone) {
    distFactor *= 0.5f;  // extra gentle fine-centering inside the target zone
  }
  float maxAllowedStep = MAX_STEP * distFactor;

  float pTerm = kp * err;
  float dTerm = useDeriv ? (kd * (err - prevErr)) : 0.0f;
  return clampFloat(pTerm + dTerm, -maxAllowedStep, maxAllowedStep);
}

void updateServos(int errX, int errY, bool inZone) {
  float stepYaw   = computeAxisStep(errX, prevErrX, hasPrevErr, KP_YAW,   KD_YAW,   inZone);
  float stepPitch = computeAxisStep(errY, prevErrY, hasPrevErr, KP_PITCH, KD_PITCH, inZone);

  prevErrX = errX;
  prevErrY = errY;
  hasPrevErr = true;

  yawAngle   = clampFloat(yawAngle + stepYaw, YAW_MIN, YAW_MAX);
  pitchAngle = clampFloat(pitchAngle + stepPitch, PITCH_MIN, PITCH_MAX);

  writeServoAngle(yawServo, yawAngle);
  writeServoAngle(pitchServo, pitchAngle);
}

void resetErrorHistory() {
  prevErrX = 0;
  prevErrY = 0;
  hasPrevErr = false;
}

void centerServos(float yawOffset = 0.0f, float pitchOffset = 0.0f) {
  yawAngle   = clampFloat(90.0f + yawOffset, YAW_MIN, YAW_MAX);
  pitchAngle = clampFloat(90.0f + pitchOffset, PITCH_MIN, PITCH_MAX);
  writeServoAngle(yawServo, yawAngle);
  writeServoAngle(pitchServo, pitchAngle);
}

void updateSearchSweep() {
  unsigned long now = millis();
  if (now - lastSearchMs < SEARCH_INTERVAL_MS) {
    return;
  }
  lastSearchMs = now;

  yawAngle += searchYawDir * SEARCH_YAW_STEP;
  if (yawAngle >= SEARCH_YAW_MAX) {
    yawAngle = SEARCH_YAW_MAX;
    searchYawDir = -1;
    pitchAngle += searchPitchDir * SEARCH_PITCH_STEP;
  } else if (yawAngle <= SEARCH_YAW_MIN) {
    yawAngle = SEARCH_YAW_MIN;
    searchYawDir = 1;
    pitchAngle += searchPitchDir * SEARCH_PITCH_STEP;
  }

  if (pitchAngle >= SEARCH_PITCH_MAX) {
    pitchAngle = SEARCH_PITCH_MAX;
    searchPitchDir = -1;
  } else if (pitchAngle <= SEARCH_PITCH_MIN) {
    pitchAngle = SEARCH_PITCH_MIN;
    searchPitchDir = 1;
  }

  writeServoAngle(yawServo, yawAngle);
  writeServoAngle(pitchServo, pitchAngle);
}

void processLine(String line) {
  line.trim();
  if (line.length() == 0) {
    return;
  }

  if (line == "CENTER") {
    isSearching = false;
    setLaser(false);
    resetErrorHistory();
    centerServos(0.0f, 0.0f);
    lastPacketMs = millis();
    return;
  }

  if (line.startsWith("CENTER,")) {
    // Expected format: CENTER,<yaw_offset>,<pitch_offset>
    int firstComma  = line.indexOf(',');
    int secondComma = line.indexOf(',', firstComma + 1);
    if (firstComma > 0 && secondComma > firstComma) {
      float yawOffset   = line.substring(firstComma + 1, secondComma).toFloat();
      float pitchOffset = line.substring(secondComma + 1).toFloat();
      isSearching = false;
      setLaser(false);
      resetErrorHistory();
      centerServos(yawOffset, pitchOffset);
      lastPacketMs = millis();
    }
    return;
  }

  if (line == "HOLD") {
    // Brief missed-frame grace period -> pause servos without resetting laser
    isSearching = false;
    lastPacketMs = millis();
    return;
  }

  if (line == "NO_DETECT") {
    // No object targeted -> keep laser OFF and enter searching sweep
    setLaser(false);
    resetErrorHistory();
    isSearching = true;
    lastPacketMs = millis();
    return;
  }

  if (line.startsWith("ERR,")) {
    // Expected format: ERR,<err_x>,<err_y>,<in_zone>
    int firstComma  = line.indexOf(',');
    int secondComma = line.indexOf(',', firstComma + 1);
    int thirdComma  = line.indexOf(',', secondComma + 1);

    if (firstComma > 0 && secondComma > firstComma && thirdComma > secondComma) {
      int errX   = line.substring(firstComma + 1, secondComma).toInt();
      int errY   = line.substring(secondComma + 1, thirdComma).toInt();
      int inZone = line.substring(thirdComma + 1).toInt();

      isSearching = false;
      lastPacketMs = millis();

      updateServos(errX, errY, inZone == 1);

      // Laser active only when object is targeted AND inside the zone
      setLaser(inZone == 1);
    }
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);

  pinMode(LASER_PIN, OUTPUT);
  setLaser(false);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);

  yawServo.setPeriodHertz(SERVO_FREQ_HZ);
  pitchServo.setPeriodHertz(SERVO_FREQ_HZ);
  yawServo.attach(YAW_PIN, SERVO_MIN_US, SERVO_MAX_US);
  pitchServo.attach(PITCH_PIN, SERVO_MIN_US, SERVO_MAX_US);

  centerServos();

  lastPacketMs = millis();
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n') {
      processLine(serialBuffer);
      serialBuffer = "";
    } else if (c != '\r') {
      serialBuffer += c;
    }
  }

  // Safety watchdog: stop searching and turn laser OFF if Python disconnects
  if (millis() - lastPacketMs > WATCHDOG_TIMEOUT_MS) {
    isSearching = false;
    setLaser(false);
  } else if (isSearching) {
    updateSearchSweep();
  }
}
