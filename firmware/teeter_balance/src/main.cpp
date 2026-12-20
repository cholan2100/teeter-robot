#include <Arduino.h>
#include <EEPROM.h>
#include <Wire.h>
#include "visualize.h"

// Arduino Nano (ATmega328P) port of teeter_balance.ino.
// D9/D10 (Timer1 OC1A/OC1B) drive the HG7881/L9110 with 20 kHz PWM.
// A4/A5 are the MPU-6050 I2C bus.  D2 is an optional wheel-sensor input.
//
// ---------------------------------------------------------------------------
// MCU MOUNT AND ROBOT ORIENTATION (current Nano hardware, SNAP_BODY = 1)
// ---------------------------------------------------------------------------
// GY-521 / MPU-6050 chip axes on the robot (verified against the live viewer):
//   chip +X = down the stick (towards the wheels)
//   chip +Y = backward (opposite the direction the robot balances and drives)
//   chip +Z = left, along the wheel axle (right-handed: X cross Y = Z)
//
// readImu() maps those chip axes into the software axes used by the control
// loop and the visualizer:
//   soft X = chip +X = down the stick
//   soft Y = -chip Z = right, along the wheel axle
//   soft Z = chip +Y = backward (the forward/back balance plane)
//
// The robot balances in the soft X-Z plane (chip X-Y plane), rotating about
// the physical wheel axle = chip +Z = soft -Y.  Tilting FORWARD makes soft
// acc[2] (chip +Y) positive and is positive pitch for the PID.  Therefore:
//   balance pitch     = atan2(soft acc[2], sqrt(acc[0]^2 + acc[1]^2))
//   balance pitch rate = -(soft gyr[1] - gyroBias[1]) = +(chip gz - bias)
//   balance angle 0   = upright; trim 0 means upright
// In tools/visualize.py this same quantity is called "roll" and appears in
// the "Axle tilt is positive (+Z)" panel.  The visualizer's "pitch" / "Wheel
// travel plane" panel uses soft acc[1] (-chip Z = right axle direction), i.e.
// sideways tilt.  If readImu() axes are ever changed, change the controller
// pitch/rate axis and the visualizer panel labels together.
//
// The MPU has a large accelerometer zero-g offset on this board.  readImu()
// subtracts accelBias[], estimated at startup while the robot is held
// upright and still (setup/calibrateGyro assume upright = gravity -soft X).
// ---------------------------------------------------------------------------

const uint8_t PIN_M1 = 9;      // Timer1 OC1A, 20 kHz PWM
const uint8_t PIN_M2 = 10;     // Timer1 OC1B, 20 kHz PWM
const uint8_t PIN_IR = 2;
const uint8_t PIN_LED = LED_BUILTIN;
const uint8_t MPU = 0x68;
const bool MOTOR_OUTPUT_ENABLED = true;

const uint32_t TICK_US = 2500;
// Timer1 fast PWM (mode 14, TOP = ICR1): 16 MHz / (1 + 799) = 20 kHz.
const uint16_t MOTOR_PWM_TOP = 799;
const float V_MOTOR_MAX = 6.0f;
// 2S 18650 pack measured 8.17 V.  Duty is NOT scaled (the tuned gains live in
// duty units at this voltage), but the speed model needs the real pack
// voltage: wnoload is specified at 6 V, so at 8.17 V u = 1 gives 21 * 8.17/6
// = 28.6 rad/s.  Without this vEst under-reads wheel speed by 1.36x.
const float V_BATTERY_DEFAULT = 8.17f;
float batteryVoltage = V_BATTERY_DEFAULT;
const float RATE_TAU = 0.015f;   // 15 ms low-pass on pitch rate (about 11 Hz)
// Match teeter_web/original balancer: let go past 22 deg instead of fighting a
// large initial swing with the motor and tumbling the robot (was 45 deg here).
const float ARM_DEG = 5.0f, FALL_DEG = 22.0f;
const uint32_t ARM_MS = 500;
const float ACC_LSB = 8192.0f, GYR_LSB = 65.5f;
const float FILTER_TAU = 0.5f;
const float ACC_GATE_G = 0.25f;
const float WHEEL_R = 0.0325f;
const float WHEEL_NOLOAD_6V = 21.0f;
const float V_EST_TAU = 0.08f;
const float U_X_MAX = 0.10f;

const float RAD_PER_EDGE = 2.0f * PI / 32.0f;
const uint32_t IR_LOCKOUT_US = 1000;
const uint32_t IR_STOP_US = 250000;
const uint16_t IR_CONFIRM = 8;
const float IR_MAX_RATIO = 1.6f;
const uint8_t IR_STRIKES = 10;
const uint8_t IR_FAULT_EDGES = 6;
const uint16_t IR_CAL_NOISE = 4;

struct Gains { float kp, kd, ki, kv, kx, tc; };
struct Config { uint32_t version; Gains g[2]; float deadzone, trimDeg, wNoload; int8_t dir; uint8_t wheelMode; };
// Real snap-body tuning: kp 1.6 was too slow, kp 1.9/kd 0.18 made a few
// quick oscillations and fell (underdamped), while kp 2.0/kd 0.26/dz 0.03
// chattered.  This sits between: moderate P and more damping than 0.18.
// CFG_VERSION 13: kx 0.1372 -> 0.  The 30 s stream 1 capture showed xEst
// (model-only speed, no wheel sensor edges, fixed 6 V wnl) drifting to the
// +0.5 m clamp in ~17 s and the kx term holding a permanent ~+0.07 bias that
// walked the robot forward.  Zeroing kx removes that outer position loop;
// the inner balance + velocity loop stays as tuned (kp 1.60, kd 0.30).
// CFG_VERSION 14: with the speed model now voltage-corrected (28.6 rad/s at
// 8.17 V instead of 21), the velocity loop's effective gain rose by 1.36x and
// the back-and-forth rocking got faster.  kv scaled by 6/8.17 (2.02 -> 1.48)
// restores the tuned loop gain kv * wMax (was 2.02 * 21, now 1.48 * 28.6).
// CFG_VERSION 15: trimDeg -1.5.  The front-mounted charging module shifts
// the COM forward, causing a one-sided forward creep at trim 0; -1.5 deg
// verified on the robot to greatly reduce it.
const uint32_t CFG_VERSION = 15;
const Config DEFAULTS = {CFG_VERSION,
                         {{1.60f, 0.30f, 0.18f, 1.48f, 0.0f, 0.0f},
                          {1.60f, 0.30f, 0.18f, 1.48f, 0.0f, 0.0f}},
                         0.015f, -1.5f, WHEEL_NOLOAD_6V, 1, 0};
Config cfg = DEFAULTS;
const char *SET_NAME[2] = {"imu", "ir"};
uint8_t editSet = 0;

bool imuOk = false, armed = false, stream = false, viewEnabled = false, visualizeEnabled = false;
// One-time manual calibration sampled with the robot held upright and still
// on 2026-12-19 after cleaning up wiring/I2C (400 raw MPU samples, soft body
// frame, see orientation block). Boot uses these constants directly; no
// calibration runs in setup(). Type "cal" in the serial terminal to
// recalibrate in RAM for this session.
float gyroBias[3] = {-0.06937509f, -0.00306198f, -0.01730136f};
float accelBias[3] = {0.009349f, 0.106886f, 0.038069f};
float pitch = 0, pitchRate = 0, pitchRateFilt = 0;
float viewPitch = 0, viewRoll = 0, viewYaw = 0, accelMagnitude = 0;
bool accelViewValid = false;
float viewAccelZero = 1.0f;
float viewPitchZero = 0, viewRollZero = 0, viewControllerPitchZero = 0;
bool viewZeroSet = true;
float integ = 0, xEst = 0, vEst = 0, vCorr = 0, vUsed = 0, uPrev = 0, uOut = 0, pitchPrevX = 0;
uint32_t uprightSince = 0;

void updateViewFromAccel(const float acc[3]);
float angleDiff(float a, float b);

float viewPitchAngle(const float acc[3]) {
  return atan2f(acc[1], sqrtf(acc[0] * acc[0] + acc[2] * acc[2]));
}

float viewRollAngle(const float acc[3]) {
  return atan2f(acc[2], sqrtf(acc[0] * acc[0] + acc[1] * acc[1]));
}

bool setViewLevel(const float acc[3]) {
  float magnitude = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
  if (magnitude < 0.1f) return false;
  viewAccelZero = magnitude;
  viewPitchZero = viewPitchAngle(acc);
  viewRollZero = viewRollAngle(acc);
  viewControllerPitchZero = viewPitchZero;
  viewZeroSet = true;
  viewYaw = 0;
  updateViewFromAccel(acc);
  return true;
}

void updateViewFromAccel(const float acc[3]) {
  accelMagnitude = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
  float rawPitch = viewPitchAngle(acc);
  float rawRoll = viewRollAngle(acc);
  viewPitch = viewZeroSet ? angleDiff(rawPitch, viewPitchZero) : rawPitch;
  viewRoll = viewZeroSet ? angleDiff(rawRoll, viewRollZero) : rawRoll;
  float reference = viewZeroSet ? viewAccelZero : 1.0f;
  accelViewValid = fabsf(accelMagnitude - reference) < fmaxf(ACC_GATE_G, reference * 0.25f);
}

void motorPwmBegin() {
  pinMode(PIN_M1, OUTPUT);
  pinMode(PIN_M2, OUTPUT);
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;
  ICR1 = MOTOR_PWM_TOP;
  // Fast PWM mode 14 (TOP = ICR1), non-inverting on OC1A (D9) and OC1B (D10),
  // prescaler 1 -> 16 MHz / 800 = 20 kHz (above audible range).
  TCCR1A = _BV(COM1A1) | _BV(COM1B1) | _BV(WGM11);
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS10);
  OCR1A = 0;
  OCR1B = 0;
}

void applyMotor(float u) {
  if (!MOTOR_OUTPUT_ENABLED) {
    OCR1A = 0;
    OCR1B = 0;
    return;
  }
  u = constrain(cfg.dir * u, -1.0f, 1.0f);
  uint16_t on = (uint16_t)lroundf(fabsf(u) * MOTOR_PWM_TOP);
  if (u > 0.0f) {
    OCR1A = on;
    OCR1B = 0;
  } else if (u < 0.0f) {
    OCR1A = 0;
    OCR1B = on;
  } else {
    OCR1A = 0;
    OCR1B = 0;
  }
}

void coast() { applyMotor(0); }

enum { IR_UNKNOWN = 0, IR_OK = 1, IR_FAILED = 2 };
const char *IR_NAME[3] = {"unknown", "OK", "FAILED"};
volatile uint32_t irCount = 0, irT0 = 0, irT1 = 0, irT2 = 0;
uint32_t irPrevN = 0, irDn = 0;
uint8_t irStatus = IR_UNKNOWN, irStrikes = 0;
uint32_t irFaults = 0;
uint16_t irGood = 0;
bool irNoisy = false, irWatch = false;
float irRel = 0, irSign = 1, irQuiet = 0;

void isrIr() {
  uint32_t t = micros();
  if (t - irT0 > IR_LOCKOUT_US) {
    irCount++;
    irT2 = irT1;
    irT1 = irT0;
    irT0 = t;
  }
}

void updateIr(uint32_t nowUs, float wModel) {
  float dt = TICK_US * 1e-6f;
  uint32_t n, t0, t2;
  noInterrupts();
  n = irCount;
  t0 = irT0;
  t2 = irT2;
  interrupts();

  irDn = n - irPrevN;
  irPrevN = n;
  if (irDn > 0) {
    irQuiet = 0;
    uint32_t span = t0 - t2;
    float w = span > 0 ? 2.0f * RAD_PER_EDGE / (span * 1e-6f) : 1e9f;
    if (w <= IR_MAX_RATIO * cfg.wNoload) {
      irRel = w;
      irGood += irDn > 1000 ? 1000 : irDn;
      if (irStrikes) irStrikes--;
    } else if (++irStrikes >= IR_STRIKES) {
      irStatus = IR_FAILED;
    }
    if (irStatus == IR_UNKNOWN && irGood >= IR_CONFIRM) irStatus = IR_OK;
  } else {
    uint32_t since = nowUs - t0;
    if (since < 1) since = 1;
    irRel = since > IR_STOP_US ? 0.0f : fminf(irRel, RAD_PER_EDGE / (since * 1e-6f));
    if (irStatus == IR_OK) {
      irQuiet += fabsf(wModel) * dt;
      if (irQuiet > IR_FAULT_EDGES * RAD_PER_EDGE) {
        irStatus = IR_UNKNOWN;
        irGood = 0;
        irFaults++;
      }
    }
  }
}

bool irPresent() { return irStatus == IR_OK && cfg.wheelMode == 0; }
float irSigned() { return irSign * irRel; }
float irTakeDx() { return irSign * (float)irDn * RAD_PER_EDGE; }
void irSetSign(float w) {
  if (w > 0.005f) irSign = 1;
  else if (w < -0.005f) irSign = -1;
}

bool wr8(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool rd(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU, (uint8_t)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

bool initImu() {
  return wr8(0x6B, 0x01)
      && wr8(0x19, 0x00)
      && wr8(0x1A, 0x02)
      && wr8(0x1B, 0x08)
      && wr8(0x1C, 0x08);
}

int16_t be16(const uint8_t *b) {
  return (int16_t)(((uint16_t)b[0] << 8) | b[1]);
}

uint8_t readReg(uint8_t reg) {
  uint8_t v = 0xFF;
  if (!rd(reg, &v, 1)) return 0xFF;
  return v;
}

#ifndef SNAP_BODY
#define SNAP_BODY 1
#endif
#ifndef FLAT_PLATE_BODY
#define FLAT_PLATE_BODY 0
#endif

bool readImu(float acc[3], float gyr[3]) {
  uint8_t b[14];
  if (!rd(0x3B, b, 14)) return false;
  float ax = be16(b) / ACC_LSB, ay = be16(b + 2) / ACC_LSB, az = be16(b + 4) / ACC_LSB;
  float gx = be16(b + 8) / GYR_LSB, gy = be16(b + 10) / GYR_LSB, gz = be16(b + 12) / GYR_LSB;
#if SNAP_BODY
  // See "MCU MOUNT AND ROBOT ORIENTATION" at the top of this file.
  // soft X = chip +X (down stick), soft Y = -chip Z (right axle),
  // soft Z = chip +Y (backward; forward/back balance tilt).
  acc[0] = ax; acc[1] = -az; acc[2] = ay;
  gyr[0] = gx * DEG_TO_RAD; gyr[1] = -gz * DEG_TO_RAD; gyr[2] = gy * DEG_TO_RAD;
#elif FLAT_PLATE_BODY
  acc[0] = ay; acc[1] = az; acc[2] = ax;
  gyr[0] = gy * DEG_TO_RAD; gyr[1] = gz * DEG_TO_RAD; gyr[2] = gx * DEG_TO_RAD;
#else
  acc[0] = az; acc[1] = -ay; acc[2] = ax;
  gyr[0] = gz * DEG_TO_RAD; gyr[1] = -gy * DEG_TO_RAD; gyr[2] = gx * DEG_TO_RAD;
#endif
  for (uint8_t k = 0; k < 3; k++) acc[k] -= accelBias[k];
  return true;
}

// Forward/back balance angle (positive = leaning forward).  Uses soft acc[2]
// = chip +Y = physical backward component; see orientation block at top.
// This matches the visualizer's "Axle tilt is positive (+Z)" / roll channel.
float accelPitch(const float a[3]) {
  return atan2f(a[2], sqrtf(a[0] * a[0] + a[1] * a[1]));
}

float angleDiff(float a, float b) {
  float d = a - b;
  while (d > PI) d -= 2.0f * PI;
  while (d < -PI) d += 2.0f * PI;
  return d;
}

bool calibrateGyro() {
  for (int attempt = 0; attempt < 5; attempt++) {
    double s[3] = {0, 0, 0}, s2[3] = {0, 0, 0};
    double sa[3] = {0, 0, 0}, sa2[3] = {0, 0, 0};
    int n = 0;
    float a[3], g[3];
    uint32_t e0 = irCount;
    for (int i = 0; i < 400; i++) {
      if (readImu(a, g)) {
        for (int k = 0; k < 3; k++) {
          s[k] += g[k];
          s2[k] += g[k] * g[k];
          sa[k] += a[k];
          sa2[k] += a[k] * a[k];
        }
        n++;
      }
      delayMicroseconds(2500);
    }
    if (n < 300) continue;
    bool still = true, accelStill = true;
    float avgAcc[3];
    for (int k = 0; k < 3; k++) {
      double m = s[k] / n;
      if (s2[k] / n - m * m > 2.5e-4) still = false;
      double am = sa[k] / n;
      avgAcc[k] = am;
      if (sa2[k] / n - am * am > 0.01) accelStill = false;
    }
    if (!still || !accelStill) {
      Serial.println(F("cal: it moved, trying again"));
      continue;
    }
    for (int k = 0; k < 3; k++) {
      float expected = k == 0 ? -1.0f : 0.0f;
      float correction = avgAcc[k] - expected;
      accelBias[k] += correction;
      avgAcc[k] -= correction;
    }
    if (setViewLevel(avgAcc)) accelViewValid = true;
    for (int k = 0; k < 3; k++) gyroBias[k] = s[k] / n;
    pitch = accelPitch(avgAcc);
    uint32_t e = irCount - e0;
    irNoisy = e > IR_CAL_NOISE;
    if (irNoisy) {
      irStatus = IR_FAILED;
      Serial.print(F("wheel sensor: "));
      Serial.print(e);
      Serial.println(F(" edges while still: floating input? IMU only"));
    } else if (irStatus == IR_FAILED) {
      irStatus = IR_UNKNOWN;
      irGood = 0;
      irStrikes = 0;
    }
    Serial.print(F("cal samples "));
    Serial.print(n);
    Serial.print(F(" gyroBias {"));
    for (int k = 0; k < 3; k++) {
      Serial.print(gyroBias[k], 8);
      Serial.print(k < 2 ? F(", ") : F("}"));
    }
    Serial.print(F(" accelBias {"));
    for (int k = 0; k < 3; k++) {
      Serial.print(accelBias[k], 6);
      Serial.print(k < 2 ? F(", ") : F("}"));
    }
    Serial.println();
    return true;
  }
  return false;
}

void pidReset() {
  integ = 0;
  xEst = 0;
  vEst = 0;
  vCorr = 0;
  uPrev = 0;
  pitchRateFilt = 0;
  pitchPrevX = pitch;
}

void speedModel(float u) {
  float dt = TICK_US * 1e-6f;
  float wMax = cfg.wNoload * batteryVoltage / V_MOTOR_MAX;
  vEst += (u * wMax * WHEEL_R - vEst) * dt / V_EST_TAU;
}

float pidStep() {
  float dt = TICK_US * 1e-6f;
  float th = angleDiff(pitch, cfg.trimDeg * DEG_TO_RAD);
  speedModel(uPrev);
  float dx = irTakeDx();
  const Gains &g = cfg.g[irPresent() ? 1 : 0];
  if (irPresent()) {
    float vm = WHEEL_R * (irSigned() + pitchRate);
    if (g.tc > 0) vCorr += (vm - vEst - vCorr) * dt / g.tc;
    vUsed = vEst + vCorr;
    xEst = constrain(xEst + WHEEL_R * (dx + pitch - pitchPrevX), -0.5f, 0.5f);
  } else {
    vUsed = vEst;
    xEst = constrain(xEst + vEst * dt, -0.5f, 0.5f);
  }
  pitchPrevX = pitch;
  integ = constrain(integ + th * dt, -0.2f, 0.2f);
  float u = g.kp * th + g.kd * pitchRateFilt + g.ki * integ + g.kv * vUsed
          + constrain(g.kx * xEst, -U_X_MAX, U_X_MAX);
  u = constrain(u, -1.0f, 1.0f);
  uPrev = u;
  irSetSign(vEst / WHEEL_R - pitchRate);
  if (fabsf(u) > 0.005f) u += (u > 0 ? cfg.deadzone : -cfg.deadzone);
  return constrain(u, -1.0f, 1.0f);
}

void help() {
  Serial.println(F(
    "edit <imu|ir>               select gain set\n"
    "kp|kd|ki|kv|kx|tc <value>   set gain\n"
    "dz <value>                  dead-zone compensation\n"
    "wnl <rad/s>                 motor no-load speed at 6 V\n"
    "vbatt <V>                   battery voltage for the speed model\n"
    "trim <deg>                  balance trim\n"
    "trim here                   use the current angle as balance trim\n"
    "dir <1|-1>                  flip motor direction\n"
    "wheel <auto|off>            IR sensor mode\n"
    "ir | irw <0|1>              IR status / watch\n"
    "show | save | defaults      display / EEPROM / restore\n"
    "stream <0|1>                50 Hz CSV\n"
    "view <0|1>                  live ASCII cross view from the IMU\n"
    "viz <0|1>                   send live orientation to the Python viewer\n"
    "vzero                       set current pose as upright view reference\n"
    "diag                        MPU registers, raw counts, I2C scan\n"
    "motor <u> <ms>              bench test (motor output locked)\n"
    "cal                         recalibrate gyro and upright accel"));
}

void showIr() {
  uint32_t n;
  noInterrupts();
  n = irCount;
  interrupts();
  Serial.print(F("wheel sensor "));
  Serial.print(IR_NAME[irStatus]);
  if (irNoisy) Serial.print(F(" (floating input)"));
  if (cfg.wheelMode) Serial.print(F(", forced off"));
  else if (irPresent()) Serial.print(F(", in use"));
  Serial.print(F(" | edges "));
  Serial.print(n);
  Serial.print(F(" D0 "));
  Serial.print(digitalRead(PIN_IR));
  Serial.print(F(" | wheel "));
  Serial.print(irRel, 2);
  Serial.print(F(" rad/s ("));
  Serial.print(irSigned(), 2);
  Serial.print(F(" signed) | x "));
  Serial.print(xEst, 3);
  Serial.println(F(" m"));
}

void show() {
  for (int k = 0; k < 2; k++) {
    Serial.print(k == editSet ? "* " : "  ");
    Serial.print(SET_NAME[k]);
    Serial.print(F(" kp "));
    Serial.print(cfg.g[k].kp, 3);
    Serial.print(F(" kd "));
    Serial.print(cfg.g[k].kd, 3);
    Serial.print(F(" ki "));
    Serial.print(cfg.g[k].ki, 3);
    Serial.print(F(" kv "));
    Serial.print(cfg.g[k].kv, 3);
    Serial.print(F(" kx "));
    Serial.print(cfg.g[k].kx, 3);
    Serial.print(F(" tc "));
    Serial.println(cfg.g[k].tc, 2);
  }
  Serial.print(F("dz "));
  Serial.print(cfg.deadzone, 3);
  Serial.print(F(" wnl "));
  Serial.print(cfg.wNoload, 1);
  Serial.print(F(" vbat "));
  Serial.print(batteryVoltage, 2);
  Serial.print(F(" trim "));
  Serial.print(cfg.trimDeg, 2);
  Serial.print(F(" dir "));
  Serial.print(cfg.dir);
  Serial.print(F(" wheel "));
  Serial.print(cfg.wheelMode ? "off" : "auto");
  Serial.print(F(" | pitch "));
  Serial.print(pitch * RAD_TO_DEG, 1);
  Serial.print(armed ? F(" deg armed") : F(" deg waiting"));
  Serial.println(MOTOR_OUTPUT_ENABLED ? F(" motors enabled") : F(" motors locked"));
  showIr();
}

void drawViewLine(char grid[15][25], int x0, int y0, int x1, int y1) {
  int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
  int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
  int err = dx + dy;
  char mark = x0 == x1 ? '|' : y0 == y1 ? '-' :
              ((x1 - x0) * (y1 - y0) > 0 ? '\\' : '/');
  for (;;) {
    if (x0 >= 0 && x0 < 25 && y0 >= 0 && y0 < 15) {
      grid[y0][x0] = grid[y0][x0] == ' ' ? mark : '+';
    }
    if (x0 == x1 && y0 == y1) break;
    int e2 = 2 * err;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
  }
}

void drawView() {
  char grid[15][25];
  memset(grid, ' ', sizeof(grid));
  const int cx = 12, cy = 7;
  float sx = sinf(viewPitch), sy = cosf(viewPitch);
  int footX = cx - (int)lroundf(sx * 5.0f);
  int footY = cy + (int)lroundf(sy * 5.0f);
  int headX = cx + (int)lroundf(sx * 5.0f);
  int headY = cy - (int)lroundf(sy * 5.0f);

  drawViewLine(grid, footX, footY, headX, headY);
  int headDotX = cx + (int)lroundf(sx * 6.0f);
  int headDotY = cy - (int)lroundf(sy * 6.0f);
  if (headDotX >= 0 && headDotX < 25 && headDotY >= 0 && headDotY < 15) {
    grid[headDotY][headDotX] = 'O';
  }

  Serial.print(F("\033[2J\033[H"));
  Serial.print(F("MPU stick view (+X down, +Y back, +Z axle) pitch "));
  Serial.print(viewPitch * RAD_TO_DEG, 1);
  Serial.print(F(" deg  roll "));
  Serial.print(viewRoll * RAD_TO_DEG, 1);
  Serial.print(F(" deg  |a| "));
  Serial.print(accelMagnitude, 2);
  Serial.print(F(" g  "));
  Serial.print(!viewZeroSet ? F("ZERO VIEW") : accelViewValid ? F("STABLE") : F("ACCEL CHANGED"));
  Serial.print(F("  "));
  Serial.println(MOTOR_OUTPUT_ENABLED ? (armed ? F("ARMED") : F("WAITING")) : F("MOTOR LOCKED"));
  for (uint8_t y = 0; y < 15; y++) {
    Serial.write(grid[y], 25);
    Serial.println();
  }
  Serial.println(F("view 0 to stop"));
}

uint32_t benchUntil = 0, benchHalf = 0, benchN = 0, benchT = 0;
float benchU = 0;

void benchReport() {
  uint32_t n, t;
  noInterrupts();
  n = irCount;
  t = irT0;
  interrupts();
  if (!benchT || n - benchN < 4 || t == benchT) {
    Serial.println(F("bench: no wheel edges"));
    return;
  }
  float w = (n - benchN) * RAD_PER_EDGE / ((t - benchT) * 1e-6f);
  Serial.print(F("bench: wheel "));
  Serial.print(w, 1);
  Serial.print(F(" rad/s ("));
  Serial.print(w * 60.0f / (2.0f * PI), 0);
  Serial.print(F(" rpm) at u "));
  Serial.print(benchU, 2);
  Serial.print(F(" edges "));
  Serial.println(n - benchN);
  if (fabsf(benchU) > 0.99f) {
    Serial.print(F("No-load speed: type wnl "));
    Serial.print(w, 1);
    Serial.println(F(" then save"));
  }
}

void handleLine(String s) {
  s.trim();
  if (!s.length()) return;
  int sp = s.indexOf(' ');
  String c = sp < 0 ? s : s.substring(0, sp);
  String a = sp < 0 ? "" : s.substring(sp + 1);
  float v = a.toFloat();
  Gains &g = cfg.g[editSet];

  if (c == "kp") g.kp = v;
  else if (c == "kd") g.kd = v;
  else if (c == "ki") g.ki = v;
  else if (c == "kv") g.kv = v;
  else if (c == "kx") g.kx = v;
  else if (c == "tc") g.tc = v;
  else if (c == "edit") editSet = a == "ir" ? 1 : 0;
  else if (c == "dz") cfg.deadzone = v;
  else if (c == "wnl") cfg.wNoload = constrain(v, 5.0f, 60.0f);
  else if (c == "vbatt") batteryVoltage = constrain(v, 4.0f, 12.0f);
  else if (c == "trim") cfg.trimDeg = a == "here" ? pitch * RAD_TO_DEG : v;
  else if (c == "dir") cfg.dir = v < 0 ? -1 : 1;
  else if (c == "wheel") cfg.wheelMode = a == "off" ? 1 : 0;
  else if (c == "ir") { showIr(); return; }
  else if (c == "irw") { irWatch = v != 0; return; }
  else if (c == "raw") {
    float acc[3], gyr[3];
    if (readImu(acc, gyr)) {
      Serial.print(F("body acc "));
      Serial.print(acc[0], 3);
      Serial.print(',');
      Serial.print(acc[1], 3);
      Serial.print(',');
      Serial.print(acc[2], 3);
      Serial.print(F(" gyr "));
      Serial.print(gyr[0] * RAD_TO_DEG, 1);
      Serial.print(',');
      Serial.print(gyr[1] * RAD_TO_DEG, 1);
      Serial.print(',');
      Serial.print(gyr[2] * RAD_TO_DEG, 1);
      Serial.print(F(" pitch "));
      Serial.print(pitch * RAD_TO_DEG, 2);
      Serial.print(F(" waiting? "));
      Serial.println(armed ? 0 : 1);
    } else {
      Serial.println(F("MPU read failed"));
    }
    return;
  }
  else if (c == "diag") {
    Serial.print(F("WHO_AM_I 0x"));
    Serial.println(readReg(0x75), HEX);
    Serial.print(F("PWR_MGMT_1 0x"));
    Serial.print(readReg(0x6B), HEX);
    Serial.print(F(" CONFIG 0x"));
    Serial.print(readReg(0x1A), HEX);
    Serial.print(F(" GYRO_CFG 0x"));
    Serial.print(readReg(0x1B), HEX);
    Serial.print(F(" ACCEL_CFG 0x"));
    Serial.println(readReg(0x1C), HEX);
    uint8_t b[14];
    if (rd(0x3B, b, 14)) {
      Serial.print(F("raw acc "));
      Serial.print(be16(b));
      Serial.print(',');
      Serial.print(be16(b + 2));
      Serial.print(',');
      Serial.print(be16(b + 4));
      Serial.print(F(" raw gyr "));
      Serial.print(be16(b + 8));
      Serial.print(',');
      Serial.print(be16(b + 10));
      Serial.print(',');
      Serial.println(be16(b + 12));
    } else {
      Serial.println(F("raw read failed"));
    }
    Serial.print(F("I2C:"));
    for (uint8_t addr = 1; addr < 127; addr++) {
      Wire.beginTransmission(addr);
      if (Wire.endTransmission() == 0) {
        Serial.print(F(" 0x"));
        Serial.print(addr, HEX);
      }
    }
    Serial.println();
    return;
  }
  else if (c == "save") {
    EEPROM.put(0, cfg);
    Serial.println(F("saved"));
  } else if (c == "defaults") {
    cfg = DEFAULTS;
  } else if (c == "stream") {
    stream = v != 0;
  } else if (c == "viz") {
    visualizeEnabled = v != 0;
    Serial.println(visualizeEnabled ? F("VIZ streaming on") : F("VIZ streaming off"));
  } else if (c == "view") {
    viewEnabled = v != 0;
    if (viewEnabled) {
      float acc[3], gyr[3];
      if (!readImu(acc, gyr)) {
        Serial.println(F("view unavailable: MPU read failed"));
        viewEnabled = false;
        return;
      }
      updateViewFromAccel(acc);
      drawView();
    }
  } else if (c == "vzero") {
    float acc[3], gyr[3];
    if (!readImu(acc, gyr)) {
      Serial.println(F("view zero failed: MPU read failed"));
      return;
    }
    if (!setViewLevel(acc)) {
      Serial.println(F("view zero failed: gravity direction invalid"));
      return;
    }
    accelViewValid = true;
    Serial.print(F("view zero set; reference |a| "));
    Serial.print(viewAccelZero, 2);
    Serial.println(F(" g"));
    return;
  } else if (c == "cal") {
    armed = false;
    coast();
    Serial.println(calibrateGyro() ? F("gyro ok") : F("gyro cal failed"));
  } else if (c == "motor") {
    if (!MOTOR_OUTPUT_ENABLED) {
      coast();
      Serial.println(F("motor output disabled"));
      return;
    }
    int sp2 = a.indexOf(' ');
    benchU = constrain(a.toFloat(), -1.0f, 1.0f);
    uint32_t ms = sp2 < 0 ? 1000 : constrain(a.substring(sp2 + 1).toInt(), 0, 5000);
    benchUntil = millis() + ms;
    benchHalf = millis() + ms / 2;
    benchT = 0;
    armed = false;
    return;
  } else if (c == "help") {
    help();
    return;
  } else if (c != "show") {
    Serial.println(F("? type help"));
    return;
  }
  show();
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_IR, INPUT);
  motorPwmBegin();
  attachInterrupt(digitalPinToInterrupt(PIN_IR), isrIr, CHANGE);
  coast();

  EEPROM.get(0, cfg);
  if (cfg.version != CFG_VERSION) cfg = DEFAULTS;

  Wire.begin();
  Wire.setClock(400000L);
  Wire.setWireTimeout(3000, true);
  delay(100);

  imuOk = initImu();
  if (!imuOk) Serial.println(F("MPU-6050 not found: check A4 SDA, A5 SCL, VCC, GND"));
  if (imuOk) Serial.println(F("using stored MPU calibration (type cal to recalibrate)"));
  Serial.println(MOTOR_OUTPUT_ENABLED ? F("motors enabled")
                                      : F("MOTOR OUTPUT DISABLED (calibration mode)"));
  digitalWrite(PIN_LED, imuOk);
  help();
  show();
}

void loop() {
  static uint32_t next = micros();
  static String line;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      handleLine(line);
      line = "";
    } else {
      line += ch;
    }
  }

  if ((int32_t)(micros() - next) < 0) return;
  next += TICK_US;
  static uint16_t tick = 0;
  tick++;
  uint32_t now = millis();
  uint32_t nowUs = micros();
  float dt = TICK_US * 1e-6f;

  float acc[3], gyr[3];
  if (!imuOk || !readImu(acc, gyr)) {
    armed = false;
    coast();
    digitalWrite(PIN_LED, (now / 100) & 1);
    return;
  }

  // soft gyr[1] = -chip gz, so -gyr[1] is rotation about chip +Z (the wheel
  // axle), positive when leaning forward.  Matches accelPitch() sign.
  pitchRate = -(gyr[1] - gyroBias[1]);
  pitchRateFilt += (pitchRate - pitchRateFilt) * dt / (RATE_TAU + dt);
  pitch += pitchRate * dt;
  pitch = angleDiff(pitch, 0);
  viewYaw += (gyr[0] - gyroBias[0]) * dt;
  viewYaw = angleDiff(viewYaw, 0);
  updateViewFromAccel(acc);
  float an = accelMagnitude;
  if (fabsf(an - 1.0f) < ACC_GATE_G) {
    float ap = accelPitch(acc);
    pitch += angleDiff(ap, pitch) * dt / FILTER_TAU;
  }
  updateIr(nowUs, vEst / WHEEL_R - pitchRate);

  float th = fabsf(angleDiff(pitch, cfg.trimDeg * DEG_TO_RAD) * RAD_TO_DEG);
  if (benchUntil) {
    if (now < benchUntil) {
      applyMotor(benchU);
      uOut = benchU;
      speedModel(benchU);
      irSetSign(vEst / WHEEL_R - pitchRate);
      if (!benchT && now >= benchHalf) {
        noInterrupts();
        benchN = irCount;
        benchT = irT0;
        interrupts();
        if (!benchT) benchT = 1;
      }
    } else {
      benchUntil = 0;
      coast();
      uOut = 0;
      benchReport();
    }
  } else if (armed) {
    if (th > FALL_DEG) {
      armed = false;
      coast();
      uOut = 0;
      uprightSince = 0;
      Serial.println(F("fallen: let go"));
    } else {
      uOut = pidStep();
      applyMotor(uOut);
    }
  } else {
    coast();
    uOut = 0;
    speedModel(0);
    irSetSign(vEst / WHEEL_R - pitchRate);
    if (MOTOR_OUTPUT_ENABLED && th < ARM_DEG) {
      if (!uprightSince) uprightSince = now ? now : 1;
      else if (now - uprightSince > ARM_MS) {
        armed = true;
        pidReset();
        Serial.println(irPresent() ? F("armed, wheel sensor in use") : F("armed"));
      }
    } else {
      uprightSince = 0;
    }
  }

  digitalWrite(PIN_LED, armed ? HIGH : (now / 250) & 1);
  if (stream && tick % 8 == 0) {
    uint32_t n;
    noInterrupts();
    n = irCount;
    interrupts();
    Serial.print(now);
    Serial.print(',');
    Serial.print(pitch * RAD_TO_DEG, 2);
    Serial.print(',');
    Serial.print(pitchRate * RAD_TO_DEG, 1);
    Serial.print(',');
    Serial.print(uOut, 3);
    Serial.print(',');
    Serial.print(vUsed, 3);
    Serial.print(',');
    Serial.print(xEst, 3);
    Serial.print(',');
    Serial.print(irStatus);
    Serial.print(',');
    Serial.println(n);
  }
  if (irWatch && tick % 80 == 0) showIr();
  if (viewEnabled && tick % 80 == 0) drawView();
  if (visualizeEnabled && tick % 12 == 0) {
    visualizeWrite(viewPitch * RAD_TO_DEG, viewRoll * RAD_TO_DEG,
                   viewYaw * RAD_TO_DEG, accelMagnitude,
                   acc[0], acc[1], acc[2]);
  }
}
