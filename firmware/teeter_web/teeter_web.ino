// Teeter balancer with a web page for tuning: teeter_balance.ino plus WiFi. Same filter, same PID, same serial
// commands; the page (web_ui.ino) only sends those commands and plots what the robot reports.
// Board: "ESP32 Dev Module" (esp32 core 2.x or 3.x). Run on the snap-body robot, 2026-12-04: PID balance, the page,
// joining WiFi, the two-pose IMU mounting and driving. Also run on the robot: the policy, handed over from the PID (balances, with jitter).
//
// Use: power on holding it upright and still (gyro calibration, LED goes to a slow blink). Join the WiFi network
// "teeter" (password in web_ui.ino), open http://192.168.4.1. The motor is OFF until you press Enable on
// the page. Then hold it within 5 degrees of upright for half a second and it takes over; past 22 degrees it lets
// go. STOP on the page (or the space bar) cuts the motor at once.
//
// Differences from teeter_balance.ino, all outside the control law:
//   stop | go          balance disabled / enabled. Starts disabled.
//   orient up | fwd    learn how the GY-521 is mounted, in two poses: "orient up" with the robot held upright,
//                      then "orient fwd" with it tilted about 30 degrees forward. Any of the 24 square mountings.
//                      Saved. The page walks you through it. "mount <0|1|2>" sets a known body instead (2 snap,
//                      the default until you calibrate; 0 and 1 are the archived clamshell and flat-plate bodies).
//   drive <m/s>        roll forward (+) or back (-) while balancing. It is a speed target fed into the PID's speed
//                      and position terms; with no drive command for half a second it returns to 0, so the page
//                      resends while a button is held. One motor, both wheels: no steering. With the target at 0
//                      the control law is teeter_balance.ino's, unchanged. sim.py does not simulate driving.
//   ctl <pid|rl>       who drives the motor: the PID, or the learned policy in policy.h (rl/). The policy
//                      always runs alongside ("shadow"): the page plots what it would have commanded, so you can
//                      compare before you hand over. Arming, the 22 degree cut-off and STOP are the same for both.
//   WiFi               joins your network if wifi_secrets.h exists (see wifi_secrets.h.example), else it is its
//                      own access point. "ip" prints the address.
//   battchk <0|1>      0 = ignore the battery reading (no divider on GPIO 36): no cut-off, and u is scaled for a
//                      7.4 V pack instead of the measured one. Saved.
//   The page gets 50 Hz samples from a ring buffer; /log.csv downloads the last 20 s.
// The web server runs in its own task on core 0, next to WiFi. The 400 Hz loop stays alone on core 1 and takes
// the page's commands from a queue, so nothing on the page can stall a control tick.
#include <Wire.h>
#include <Preferences.h>
#include "policy.h"

// ---------------------------------------------------------------- pins
const uint8_t PIN_M1 = 25, PIN_M2 = 26;       // MX1508 IN1, IN2 (motor A)
const uint8_t PIN_SDA = 21, PIN_SCL = 22;     // MPU-6050 (GY-521), powered from 3V3
const uint8_t PIN_BATT = 36;                  // VP: battery through 100k over 33k
const uint8_t PIN_IR = 34;                    // TCRT5000 module D0, module on 3V3. Input only, no internal pull:
                                              // the pull-down on the board holds it low when the sensor is unplugged
const uint8_t PIN_LED = 2;
const uint8_t CH_M1 = 0, CH_M2 = 1;
const uint8_t MPU = 0x68;

// ---------------------------------------------------------------- fixed numbers
const uint32_t TICK_US = 2500;                // 400 Hz
const uint32_t MOTOR_PWM_HZ = 20000;
const uint8_t  MOTOR_BITS = 10;
const uint32_t MOTOR_MAX = (1u << MOTOR_BITS) - 1;
const float    V_MOTOR_MAX = 6.0f;            // u = 1 means 6.0 V average at the motor, whatever the battery is at
const float    BATT_DIV = (100.0f + 33.0f) / 33.0f;
const uint16_t LOW_BATT_MV = 6400;            // 3.2 V per cell
const float    ARM_DEG = 5.0f, FALL_DEG = 22.0f;
const uint32_t ARM_MS = 500;
const float    ACC_LSB = 8192.0f, GYR_LSB = 65.5f;   // +-4 g, +-500 dps
const float    FILTER_TAU = 0.5f;             // complementary filter: gyro below 0.5 s, accelerometer above
const float    ACC_GATE_G = 0.25f;            // ignore the accelerometer when it reads more than 0.25 g off 1 g
const float    WHEEL_R = 0.0325f;
const float    WHEEL_NOLOAD_6V = 21.0f;       // rad/s (200 rpm) at 6 V, default for the speed model. Measure it at
                                              // bring-up step 3 and set it with "wnl"
const float    V_EST_TAU = 0.08f;
const float    U_X_MAX = 0.10f;               // the position term never asks for more than this much command
// Wheel sensor: 16 windows, both edges counted = 32 edges per wheel turn. Magnitude only.
const float    RAD_PER_EDGE = 2.0f * PI / 32.0f;
const uint32_t IR_LOCKOUT_US = 1000;          // ignore edges closer than 1 ms (comparator chatter); top speed is ~9 ms/edge
const uint32_t IR_STOP_US = 250000;           // no edge for 250 ms = stopped
const uint16_t IR_CONFIRM = 8;                // believable edges before the sensor is trusted
const float    IR_MAX_RATIO = 1.6f;           // faster than 1.6 x no-load speed is not a wheel
const uint8_t  IR_STRIKES = 10;               // ... that many times in a row: noise, sensor off
const uint8_t  IR_FAULT_EDGES = 6;            // the model says the wheel turned this many edges on the body with no
                                              // edge seen: distrust the sensor until IR_CONFIRM fresh edges
const uint16_t IR_CAL_NOISE = 4;              // more edges than this while the gyro calibrates: floating input

struct Gains { float kp, kd, ki, kv, kx, tc; };
struct Config { uint32_t version; Gains g[2]; float deadzone, trimDeg, wNoload; int8_t dir; uint8_t wheelMode; };
const uint32_t CFG_VERSION = 2;
// Defaults = out/gains.json from sim.py tune. g[0] "imu" (IMU only), g[1] "ir" (wheel sensor fitted and trusted).
// Units: u per rad, per rad/s, per rad s, per m/s, per m; tc in s (0 = speed from the model only).
const Config DEFAULTS = {CFG_VERSION,
                         {{1.62f, 0.37f, 0.0f, 2.4202f, 0.1372f, 0.0f},      // imu
                          {1.791f, 0.304f, 0.0f, 2.086f, 0.539f, 0.0f}},     // ir
                         0.10f, 0.0f, WHEEL_NOLOAD_6V, 1, 0};
Config cfg = DEFAULTS;
Preferences prefs;
const char *SET_NAME[2] = {"imu", "ir"};
uint8_t editSet = 0;                          // which gain set kp..tc change

bool imuOk = false, armed = false, stream = false, lowBatt = false, irWatch = false;
float gyroBias[3] = {0, 0, 0};
float pitch = 0, pitchRate = 0, vbat = 0;
float integ = 0, xEst = 0, vEst = 0, vCorr = 0, vUsed = 0, uPrev = 0, uOut = 0, pitchPrevX = 0;
uint32_t uprightSince = 0, lowSince = 0;
bool enabled = false, battChk = true, quietCmd = false;     // web sketch: see the top of the file
// How the chip sits on the robot: row i is body axis i (x forward, y left, z up) written in chip axes, entries
// 0 or +-1. Default: the snap body. Set by "orient up" + "orient fwd", or by "mount".
int8_t ROT[3][3] = {{0, -1, 0}, {0, 0, -1}, {1, 0, 0}};
const int8_t ROT_PRESET[3][3][3] = {{{0, 0, 1}, {0, -1, 0}, {1, 0, 0}},      // 0 clamshell core (archived): chip forward, x up
                                    {{0, 1, 0}, {0, 0, 1}, {1, 0, 0}},       // 1 flat plate (archived): chip faces left, x up
                                    {{0, -1, 0}, {0, 0, -1}, {1, 0, 0}}};    // 2 snap: chip faces right, x up
uint32_t benchUntil = 0, benchHalf = 0, benchN = 0, benchT = 0;  float benchU = 0;
float vTarget = 0, vRef = 0;                                // drive: asked-for speed, and the ramped one the PID sees
uint32_t driveUntil = 0;
const float DRIVE_MAX = 0.40f, DRIVE_ACC = 0.30f;           // m/s, m/s^2
const uint32_t DRIVE_HOLD_MS = 500;
uint8_t orientStep = 0;                                     // 0 idle, 1 upright captured, 2 done, 3 failed
char orientMsg[120] = "";
float orientUp[3] = {0, 0, 0};

// ---------------------------------------------------------------- PWM, core 2.x and 3.x
void pwmAttach(uint8_t pin, uint8_t ch) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(pin, MOTOR_PWM_HZ, MOTOR_BITS, ch);
#else
  ledcSetup(ch, MOTOR_PWM_HZ, MOTOR_BITS);  ledcAttachPin(pin, ch);
#endif
}
void pwmWrite(uint8_t pin, uint8_t ch, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch;  ledcWrite(pin, duty);
#else
  (void)pin;  ledcWrite(ch, duty);
#endif
}
// Slow decay: one input held high, the other PWMed low, so the off-time brakes and the average motor voltage is
// duty x battery. u = 0 shorts the motor, the same as 0 V in the simulator.
void drive(float u) {
  float vb = battChk && vbat > 5.0f ? vbat : 7.4f;      // no divider (battchk 0): the pin floats, use the nominal pack
  float d = constrain(cfg.dir * u * V_MOTOR_MAX / vb, -1.0f, 1.0f);
  uint32_t on = (uint32_t)lroundf(fabsf(d) * MOTOR_MAX);
  if (d >= 0) { pwmWrite(PIN_M1, CH_M1, MOTOR_MAX);  pwmWrite(PIN_M2, CH_M2, MOTOR_MAX - on); }
  else        { pwmWrite(PIN_M2, CH_M2, MOTOR_MAX);  pwmWrite(PIN_M1, CH_M1, MOTOR_MAX - on); }
}
void coast() { pwmWrite(PIN_M1, CH_M1, 0);  pwmWrite(PIN_M2, CH_M2, 0); }

// ---------------------------------------------------------------- IR wheel sensor
// The ISR counts edges with a lockout and keeps the last three edge times. Every tick, updateIr(): speed = two
// edges / the time across the last two (one window plus one bar, so uneven printed windows still read right); with
// no new edge the estimate can only fall (one edge / time since the last edge) and is 0 after 250 ms.
// The sensor cannot tell direction. The sign is the direction the wheel should be turning ON THE BODY: the motor
// model's speed minus the pitch rate. (Taking the sign of the last command instead fails at a standstill:
// most edges come from the body rocking over the wheel, against the command, and sim.py finds that rule counts
// about half of them the wrong way and drifts 2 m in 60 s; see out/sim.md, "Where the direction comes from".)
// Detection: UNKNOWN (use the motor model) -> OK after 8 believable edges. OK -> UNKNOWN again when the model says
// the wheel has turned 6 edges' worth on the body with no edge (unplugged, misaligned, dead): it falls back to the
// IMU-only gains at once and needs 8 fresh edges to be trusted again. FAILED (latched until a clean "cal") when the
// input is not a wheel: edges while the gyro calibrates (floating input) or 10 implausibly fast edges in a row.
enum { IR_UNKNOWN = 0, IR_OK = 1, IR_FAILED = 2 };
const char *IR_NAME[3] = {"unknown", "OK", "FAILED"};
volatile uint32_t irCount = 0, irT0 = 0, irT1 = 0, irT2 = 0;
uint32_t irPrevN = 0, irDn = 0;
uint8_t irStatus = IR_UNKNOWN, irStrikes = 0;
uint32_t irFaults = 0;                       // times it went quiet while the wheel should have turned
uint16_t irGood = 0;
bool irNoisy = false;
float irRel = 0, irSign = 1, irQuiet = 0;

void IRAM_ATTR isrIr() {
  uint32_t t = micros();
  if (t - irT0 > IR_LOCKOUT_US) { irCount = irCount + 1;  irT2 = irT1;  irT1 = irT0;  irT0 = t; }
}
void updateIr(uint32_t nowUs, float wModel) {
  const float dt = TICK_US * 1e-6f;
  uint32_t n, t0, t2;
  noInterrupts();  n = irCount;  t0 = irT0;  t2 = irT2;  interrupts();
  irDn = n - irPrevN;  irPrevN = n;
  if (irDn > 0) {
    irQuiet = 0;
    uint32_t span = t0 - t2;
    float w = span > 0 ? 2.0f * RAD_PER_EDGE / (span * 1e-6f) : 1e9f;
    if (w <= IR_MAX_RATIO * cfg.wNoload) { irRel = w;  irGood += irDn > 1000 ? 1000 : irDn;  if (irStrikes) irStrikes--; }
    else if (++irStrikes >= IR_STRIKES) irStatus = IR_FAILED;
    if (irStatus == IR_UNKNOWN && irGood >= IR_CONFIRM) irStatus = IR_OK;
  } else {
    uint32_t since = nowUs - t0;
    if (since < 1) since = 1;
    irRel = since > IR_STOP_US ? 0.0f : fminf(irRel, RAD_PER_EDGE / (since * 1e-6f));
    if (irStatus == IR_OK) {
      irQuiet += fabsf(wModel) * dt;
      if (irQuiet > IR_FAULT_EDGES * RAD_PER_EDGE) { irStatus = IR_UNKNOWN;  irGood = 0;  irFaults++; }
    }
  }
}
bool irPresent() { return irStatus == IR_OK && cfg.wheelMode == 0; }
float irSigned() { return irSign * irRel; }
float irTakeDx() { return irSign * (float)irDn * RAD_PER_EDGE; }     // rad of wheel since the last tick
void irSetSign(float w) { if (w > 0.005f) irSign = 1; else if (w < -0.005f) irSign = -1; }

// ---------------------------------------------------------------- IMU
bool wr8(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU);  Wire.write(reg);  Wire.write(val);
  return Wire.endTransmission() == 0;
}
bool rd(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(MPU);  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, (size_t)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = (uint8_t)Wire.read();
  return true;
}
bool initImu() {
  return wr8(0x6B, 0x01)      // wake, PLL on gyro X
      && wr8(0x19, 0x00)      // 1 kHz
      && wr8(0x1A, 0x02)      // DLPF 2: about 94 Hz, 3 ms delay
      && wr8(0x1B, 0x08)      // +-500 dps
      && wr8(0x1C, 0x08);     // +-4 g
}
inline int16_t be16(const uint8_t *b) { return (int16_t)(((uint16_t)b[0] << 8) | b[1]); }
// Body frame: x forward, y left, z up. ROT turns chip readings into body readings.
bool readRaw(float a[3], float g[3]) {                      // chip axes: g, deg/s
  uint8_t b[14];
  if (!rd(0x3B, b, 14)) return false;
  for (int k = 0; k < 3; k++) { a[k] = be16(b + 2 * k) / ACC_LSB;  g[k] = be16(b + 8 + 2 * k) / GYR_LSB; }
  return true;
}
bool readImu(float acc[3], float gyr[3]) {
  float a[3], g[3];
  if (!readRaw(a, g)) return false;
  for (int i = 0; i < 3; i++) {
    acc[i] = ROT[i][0] * a[0] + ROT[i][1] * a[1] + ROT[i][2] * a[2];
    gyr[i] = (ROT[i][0] * g[0] + ROT[i][1] * g[1] + ROT[i][2] * g[2]) * DEG_TO_RAD;
  }
  return true;
}
// Pitch, + = leaning forward: at rest the accelerometer reads (-sin p, 0, cos p) g in the body frame.
float accelPitch(const float a[3]) { return atan2f(-a[0], a[2]); }

bool calibrateGyro() {      // hold it still: 1 s of samples, thrown away if it moved
  for (int attempt = 0; attempt < 5; attempt++) {
    double s[3] = {0, 0, 0}, s2[3] = {0, 0, 0}, sp = 0;  int n = 0;
    float a[3], g[3];
    uint32_t e0 = irCount;
    for (int i = 0; i < 400; i++) {
      if (readImu(a, g)) { for (int k = 0; k < 3; k++) { s[k] += g[k];  s2[k] += g[k] * g[k]; }  sp += accelPitch(a);  n++; }
      delayMicroseconds(2500);
    }
    if (n < 300) continue;
    bool still = true;
    for (int k = 0; k < 3; k++) { double m = s[k] / n;  if (s2[k] / n - m * m > 2.5e-4) still = false; }
    if (still) {
      for (int k = 0; k < 3; k++) gyroBias[k] = s[k] / n;
      pitch = sp / n;
      // Held still, motor off: the wheel should not move. Edges now mean the input is floating or noisy.
      uint32_t e = irCount - e0;
      irNoisy = e > IR_CAL_NOISE;
      if (irNoisy) { irStatus = IR_FAILED;  Serial.printf("wheel sensor: %lu edges while still: floating input? IMU only\n", (unsigned long)e); }
      else if (irStatus == IR_FAILED) { irStatus = IR_UNKNOWN;  irGood = 0;  irStrikes = 0; }
      return true;
    }
    Serial.println("gyro cal: it moved, trying again");
  }
  return false;
}

// ---------------------------------------------------------------- learning the IMU mounting
// Two poses, accelerometer only. Upright: gravity lies along the chip axis that is the robot's up. Tilted forward:
// the reading moves towards minus the robot's forward axis (at rest it is (-sin p, 0, cos p) in the body frame).
// The answer is snapped to the nearest chip axis, so a hand that is a few degrees off does not matter.
bool orientCapture(float out[3]) {                          // 0.3 s average of the raw accelerometer; false if it moved
  double s[3] = {0, 0, 0}, s2 = 0;  int n = 0;  float a[3], g[3];
  for (int i = 0; i < 120; i++) {
    if (readRaw(a, g)) { for (int k = 0; k < 3; k++) s[k] += a[k];  s2 += g[0] * g[0] + g[1] * g[1] + g[2] * g[2];  n++; }
    delayMicroseconds(2500);
  }
  if (n < 90) { snprintf(orientMsg, sizeof orientMsg, "IMU not answering");  return false; }
  for (int k = 0; k < 3; k++) out[k] = s[k] / n;
  float norm = sqrtf(out[0] * out[0] + out[1] * out[1] + out[2] * out[2]);
  if (fabsf(norm - 1.0f) > 0.15f || s2 / n > 3.0f * 100.0f) {     // more than about 10 deg/s rms: it is moving
    snprintf(orientMsg, sizeof orientMsg, "It moved. Hold it still and try again");  return false; }
  return true;
}
void orientDescribe() {                                     // "chip x points down, y forward, z left"
  const char *POS[3] = {"forward", "left", "up"}, *NEG[3] = {"back", "right", "down"}, *AX = "xyz";
  int n = snprintf(orientMsg, sizeof orientMsg, "Chip");
  for (int k = 0; k < 3; k++)
    for (int i = 0; i < 3; i++)
      if (ROT[i][k]) n += snprintf(orientMsg + n, sizeof orientMsg - n, "%s %c points %s", k ? "," : "", AX[k], ROT[i][k] > 0 ? POS[i] : NEG[i]);
}
void orientCmd(const String &a) {
  enabled = false;  armed = false;  benchUntil = 0;  coast();  uOut = 0;
  if (a == "up") {
    orientStep = 3;
    if (!orientCapture(orientUp)) return;
    int k = fabsf(orientUp[0]) > fabsf(orientUp[1]) ? 0 : 1;  if (fabsf(orientUp[2]) > fabsf(orientUp[k])) k = 2;
    if (fabsf(orientUp[k]) < 0.85f) { snprintf(orientMsg, sizeof orientMsg, "Not upright: no chip axis is within 30 degrees of vertical");  return; }
    orientStep = 1;  snprintf(orientMsg, sizeof orientMsg, "Upright recorded");
  } else if (a == "fwd" && orientStep == 1) {
    float t[3];
    orientStep = 3;
    if (!orientCapture(t)) return;
    int kz = fabsf(orientUp[0]) > fabsf(orientUp[1]) ? 0 : 1;  if (fabsf(orientUp[2]) > fabsf(orientUp[kz])) kz = 2;
    int ka = (kz + 1) % 3, kb = (kz + 2) % 3;               // the two horizontal chip axes
    if (fabsf(t[kb]) > fabsf(t[ka])) { int q = ka;  ka = kb;  kb = q; }
    if (fabsf(t[ka]) < 0.17f) { snprintf(orientMsg, sizeof orientMsg, "Not tilted enough: lean it about 30 degrees forward");  return; }
    if (fabsf(t[ka]) < 2.0f * fabsf(t[kb])) { snprintf(orientMsg, sizeof orientMsg, "Tilted diagonally: lean it straight forward, not sideways");  return; }
    int8_t z[3] = {0, 0, 0}, x[3] = {0, 0, 0};
    z[kz] = orientUp[kz] > 0 ? 1 : -1;
    x[ka] = t[ka] > 0 ? -1 : 1;                             // leaning forward reads minus forward
    for (int k = 0; k < 3; k++) { ROT[0][k] = x[k];  ROT[2][k] = z[k]; }
    ROT[1][0] = z[1] * x[2] - z[2] * x[1];  ROT[1][1] = z[2] * x[0] - z[0] * x[2];  ROT[1][2] = z[0] * x[1] - z[1] * x[0];   // y = z cross x
    prefs.putBytes("rot", ROT, sizeof ROT);
    calibrateGyro();                                        // new axes: new bias, new starting pitch
    orientStep = 2;  orientDescribe();
  } else if (a == "fwd") { orientStep = 3;  snprintf(orientMsg, sizeof orientMsg, "Do the upright pose first");
  } else { orientStep = 0;  orientDescribe(); }
  if (!quietCmd) Serial.println(orientMsg);
}

// ---------------------------------------------------------------- PID
// u = kp th + kd th_dot + ki int(th) + kv v + kx x, all gains positive, th = pitch - trim.
// kv and kx have the same sign as kp: to stop a forward drift the wheels first speed up, the body tips back, and
// then they slow down. v is the motor model: the last command times the no-load speed, lagged 80 ms. Without the
// sensor x is its integral, which stops a runaway but does not hold position. With the sensor x is counted: wheel
// edges (relative to the body) plus the change in pitch, so it holds position. The sensor's speed is too coarse
// and too late to balance on, so v stays the model, corrected towards the measured speed over tc s if tc > 0.
void pidReset() { vTarget = 0;  vRef = 0;  integ = 0;  xEst = 0;  vEst = 0;  vCorr = 0;  uPrev = 0;  pitchPrevX = pitch; }
void speedModel(float u) {      // every tick, armed or not, so detection and the sign always have a model speed
  const float dt = TICK_US * 1e-6f;
  vEst += (u * cfg.wNoload * WHEEL_R - vEst) * dt / V_EST_TAU;
}
float pidStep() {
  const float dt = TICK_US * 1e-6f;
  float th = pitch - cfg.trimDeg * DEG_TO_RAD;
  speedModel(uPrev);
  float dx = irTakeDx();
  // Drive: the speed target ramps, and the position target moves with it, so kv and kx both pull towards it.
  if (millis() > driveUntil) vTarget = 0;
  vRef += constrain(vTarget - vRef, -DRIVE_ACC * dt, DRIVE_ACC * dt);
  const Gains &g = cfg.g[irPresent() ? 1 : 0];
  if (irPresent()) {                                     // ground speed = wheel relative to the body + pitch rate
    float vm = WHEEL_R * (irSigned() + pitchRate);
    if (g.tc > 0) vCorr += (vm - vEst - vCorr) * dt / g.tc;
    vUsed = vEst + vCorr;
    xEst = constrain(xEst + WHEEL_R * (dx + pitch - pitchPrevX) - vRef * dt, -0.5f, 0.5f);
  } else {
    vUsed = vEst;
    xEst = constrain(xEst + (vEst - vRef) * dt, -0.5f, 0.5f);
  }
  pitchPrevX = pitch;
  integ = constrain(integ + th * dt, -0.2f, 0.2f);
  float u = g.kp * th + g.kd * pitchRate + g.ki * integ + g.kv * (vUsed - vRef) + constrain(g.kx * xEst, -U_X_MAX, U_X_MAX);
  u = constrain(u, -1.0f, 1.0f);
  uPrev = u;
  irSetSign(vEst / WHEEL_R - pitchRate);
  if (fabsf(u) > 0.005f) u += (u > 0 ? cfg.deadzone : -cfg.deadzone);    // step over the motor's dead zone
  return constrain(u, -1.0f, 1.0f);
}

// ---------------------------------------------------------------- policy (policy.h, trained in rl/)
// The inputs are computed here exactly as rl/env.py's Firmware class computes them; change one, change the other.
// Every tick: the policy's own motor model (fixed 21 rad/s, it does not follow "wnl") and position. Every 4th tick
// (100 Hz): a frame of six numbers, three frames stacked, one pass through the network.
#ifdef POLICY_POLICY_PLACEHOLDER
const bool POLICY_LOADED = false;
#else
const bool POLICY_LOADED = true;
#endif
const float P_W_MODEL = 21.0f, P_SCALE[6] = {1.0f, 1 / 5.0f, 1 / 0.5f, 1 / 0.25f, 1 / 0.3f, 1.0f};
uint8_t ctlMode = 0;                           // 0 PID drives, 1 policy drives
float pPv = 0, pPx = 0, uPol = 0, uApplied = 0, pObs[18];
uint8_t pTick = 0;  bool pFresh = true;  uint32_t pUs = 0;
void policyReset() { pPv = 0;  pPx = 0;  uPol = 0;  uApplied = 0;  pTick = 3;  pFresh = true; }
void policyTick(float th) {                    // uApplied: the command sent to the motor over the last tick
  const float dt = TICK_US * 1e-6f;
  pPv += (uApplied * P_W_MODEL * WHEEL_R - pPv) * dt / V_EST_TAU;
  pPx = constrain(pPx + (pPv - vRef) * dt, -0.5f, 0.5f);
  if (++pTick < 4) return;
  pTick = 0;
  if (!POLICY_LOADED) return;
  uint32_t t0 = micros();
  float f[6] = {th, pitchRate, pPv, pPx, vRef, uApplied};
  for (int i = 0; i < 6; i++) f[i] *= P_SCALE[i];
  if (pFresh) { for (int k = 0; k < 3; k++) memcpy(pObs + 6 * k, f, sizeof f);  pFresh = false; }
  else { memmove(pObs + 6, pObs, 12 * sizeof(float));  memcpy(pObs, f, sizeof f); }       // newest first
  static float h0[POLICY_HID], h1[POLICY_HID];
  for (int j = 0; j < POLICY_HID; j++) { float a = POLICY_B0[j];  for (int i = 0; i < POLICY_OBS; i++) a += POLICY_W0[j][i] * pObs[i];  h0[j] = tanhf(a); }
  for (int j = 0; j < POLICY_HID; j++) { float a = POLICY_B1[j];  for (int i = 0; i < POLICY_HID; i++) a += POLICY_W1[j][i] * h0[i];  h1[j] = tanhf(a); }
  float a = POLICY_B2[0];  for (int i = 0; i < POLICY_HID; i++) a += POLICY_W2[0][i] * h1[i];
  uPol = constrain(a, -1.0f, 1.0f);
  pUs = micros() - t0;
}

// ---------------------------------------------------------------- serial
void help() {
  Serial.println(
    "edit <imu|ir>               which gain set the next five commands change (imu: no sensor, ir: sensor)\n"
    "kp|kd|ki|kv|kx|tc <value>   gains of that set\n"
    "dz <value>                  dead-zone compensation\n"
    "wnl <rad/s>                 motor no-load speed at 6 V, for the speed model (bring-up step 3)\n"
    "trim <deg>                  balance point (+ if it creeps forward)\n"
    "dir <1|-1>                  flip if the wheels drive the wrong way\n"
    "wheel <auto|off>            use the wheel sensor when it works, or never (IMU only)\n"
    "ir | irw <0|1>              wheel sensor: one line now, or 5 lines a second\n"
    "show | save | defaults      print, store in flash, restore\n"
    "stream <0|1>                CSV at 50 Hz: ms,pitch_deg,rate_dps,u,v,x,ir,edges,vbat\n"
    "motor <u> <ms>              bench: run the motor at u (-1..1) for ms, robot off the ground\n"
    "cal                         recalibrate the gyro (hold it still)\n"
    "stop | go                   balance off / on (starts off)\n"
    "orient up | orient fwd      learn the IMU mounting: held upright, then tilted 30 degrees forward\n"
    "mount <0|1|2>               or set a known body: 2 snap (0, 1: archived bodies)\n"
    "drive <m/s>                 roll forward (+) or back (-) for half a second; resend to keep going\n"
    "ctl <pid|rl>                who drives: the PID or the learned policy\n"
    "ip                          the address of the tuning page\n"
    "battchk <0|1>               0: ignore the battery reading (no divider fitted)");
}
void showIr() {
  uint32_t n;  noInterrupts();  n = irCount;  interrupts();
  Serial.printf("wheel sensor %s%s%s | quiet spells %lu | edges %lu  D0 %d | wheel on body %.2f rad/s (%+.2f signed) | ground %.3f m/s  x %.3f m\n",
                IR_NAME[irStatus], irNoisy ? " (floating input)" : "", cfg.wheelMode ? ", forced off" : irPresent() ? ", in use" : "",
                (unsigned long)irFaults, (unsigned long)n, digitalRead(PIN_IR), irRel, irSigned(), vUsed, xEst);
}
void show() {
  for (int k = 0; k < 2; k++)
    Serial.printf("%s%-3s kp %.3f kd %.3f ki %.3f kv %.3f kx %.3f tc %.2f%s\n", k == editSet ? "*" : " ", SET_NAME[k],
                  cfg.g[k].kp, cfg.g[k].kd, cfg.g[k].ki, cfg.g[k].kv, cfg.g[k].kx, cfg.g[k].tc,
                  (irPresent() ? 1 : 0) == k ? "  <- in use" : "");
  Serial.printf("dz %.3f wnl %.1f rad/s trim %.2f dir %d wheel %s | pitch %.1f deg vbat %.2f V %s%s\n",
                cfg.deadzone, cfg.wNoload, cfg.trimDeg, cfg.dir, cfg.wheelMode ? "off" : "auto", pitch * RAD_TO_DEG, vbat,
                armed ? "armed" : "waiting", lowBatt ? " LOW BATTERY" : "");
  showIr();
}
void handleLine(String s) {
  s.trim();  if (!s.length()) return;
  int sp = s.indexOf(' ');
  String c = sp < 0 ? s : s.substring(0, sp), a = sp < 0 ? "" : s.substring(sp + 1);
  float v = a.toFloat();
  Gains &g = cfg.g[editSet];
  if (c == "kp") g.kp = v; else if (c == "kd") g.kd = v; else if (c == "ki") g.ki = v;
  else if (c == "kv") g.kv = v; else if (c == "kx") g.kx = v; else if (c == "tc") g.tc = v;
  else if (c == "edit") editSet = a == "ir" ? 1 : 0;
  else if (c == "dz") cfg.deadzone = v; else if (c == "wnl") cfg.wNoload = constrain(v, 5.0f, 60.0f);
  else if (c == "trim") cfg.trimDeg = v; else if (c == "dir") cfg.dir = v < 0 ? -1 : 1;
  else if (c == "wheel") cfg.wheelMode = a == "off" ? 1 : 0;
  else if (c == "ir") { showIr();  return; }
  else if (c == "irw") { irWatch = v != 0;  return; }
  else if (c == "save") { prefs.putBytes("cfg", &cfg, sizeof(cfg));  Serial.println("saved"); }
  else if (c == "defaults") cfg = DEFAULTS;
  else if (c == "stream") stream = v != 0;
  else if (c == "cal") { armed = false;  coast();  Serial.println(calibrateGyro() ? "gyro ok" : "gyro cal failed"); }
  else if (c == "motor") {
    int sp2 = a.indexOf(' ');
    benchU = constrain(a.toFloat(), -1.0f, 1.0f);
    uint32_t ms = sp2 < 0 ? 1000 : constrain(a.substring(sp2 + 1).toInt(), 0, 5000);
    benchUntil = millis() + ms;  benchHalf = millis() + ms / 2;  benchT = 0;
    armed = false;
    return;
  }
  else if (c == "stop") { enabled = false;  armed = false;  benchUntil = 0;  coast();  uOut = 0;  if (!quietCmd) Serial.println("stopped");  return; }
  else if (c == "go") { enabled = true;  uprightSince = 0;  if (!quietCmd) Serial.println("enabled");  return; }
  else if (c == "drive") { vTarget = constrain(v, -DRIVE_MAX, DRIVE_MAX);  driveUntil = millis() + DRIVE_HOLD_MS;  return; }
  else if (c == "ctl") {
    if (a == "rl" && !POLICY_LOADED) { if (!quietCmd) Serial.println("no policy: policy.h is the placeholder");  return; }
    ctlMode = a == "rl" ? 1 : 0;  if (!quietCmd) Serial.println(ctlMode ? "policy drives" : "PID drives");  return; }
  else if (c == "orient") { orientCmd(a);  return; }
  else if (c == "mount") { memcpy(ROT, ROT_PRESET[constrain((int)v, 0, 2)], sizeof ROT);  prefs.putBytes("rot", ROT, sizeof ROT);
                           armed = false;  coast();  calibrateGyro();  orientStep = 0;  orientDescribe();  return; }
  else if (c == "ip") { webInfo();  return; }
  else if (c == "battchk") { battChk = v != 0;  prefs.putBool("battchk", battChk);  lowBatt = false;  lowSince = 0;  return; }
  else if (c == "help") { help();  return; }
  else if (c != "show") { if (!quietCmd) Serial.println("? type help");  return; }
  if (!quietCmd) show();       // from the page: no printing, 300 characters at 115200 baud would cost ten ticks
}
// End of a bench run: the wheel speed over its second half, from the sensor. At u = 1 this is the no-load speed.
void benchReport() {
  uint32_t n, t;  noInterrupts();  n = irCount;  t = irT0;  interrupts();
  if (!benchT || n - benchN < 4 || t == benchT) { Serial.println("bench: no wheel edges. Count turns by eye to get the no-load speed"); return; }
  float w = (n - benchN) * RAD_PER_EDGE / ((t - benchT) * 1e-6f);
  Serial.printf("bench: wheel %.1f rad/s (%.0f rpm) at u %.2f, from %lu edges", w, w * 60.0f / (2.0f * PI), benchU, (unsigned long)(n - benchN));
  if (fabsf(benchU) > 0.99f) Serial.printf(". No-load speed: type  wnl %.1f  then save\n", w); else Serial.println();
}

// ---------------------------------------------------------------- setup and loop
void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_IR, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_IR), isrIr, CHANGE);
  pwmAttach(PIN_M1, CH_M1);  pwmAttach(PIN_M2, CH_M2);  coast();
  analogSetPinAttenuation(PIN_BATT, ADC_11db);
  prefs.begin("teeter", false);
  Config c;
  if (prefs.getBytes("cfg", &c, sizeof(c)) == sizeof(c) && c.version == CFG_VERSION) cfg = c;
  int8_t r[3][3];
  if (prefs.getBytes("rot", r, sizeof r) == sizeof r) memcpy(ROT, r, sizeof ROT);
  orientDescribe();
  battChk = prefs.getBool("battchk", true);
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  Wire.setTimeOut(3);
  delay(100);
  imuOk = initImu();
  if (!imuOk) Serial.println("MPU-6050 not found: check SDA 21, SCL 22, 3V3, GND");
  vbat = analogReadMilliVolts(PIN_BATT) * BATT_DIV / 1000.0f;
  if (imuOk) {
    Serial.println("hold it upright and still...");
    if (!calibrateGyro()) Serial.println("gyro cal failed: type cal");
  }
  digitalWrite(PIN_LED, imuOk);
  help();  show();
  webBegin();
}

void loop() {
  static uint32_t next = micros();
  static String line;
  while (Serial.available()) { char ch = Serial.read();  if (ch == '\n' || ch == '\r') { handleLine(line);  line = ""; } else line += ch; }
  webCommands();
  if ((int32_t)(micros() - next) < 0) return;
  next += TICK_US;
  const float dt = TICK_US * 1e-6f;
  static uint16_t tick = 0;  tick++;
  uint32_t now = millis(), nowUs = micros();

  if (tick % 40 == 0) {                                   // battery, 10 Hz, smoothed
    float vb = analogReadMilliVolts(PIN_BATT) * BATT_DIV / 1000.0f;
    vbat += (vb - vbat) * 0.2f;
    if (battChk && vbat > 3.0f && vbat * 1000 < LOW_BATT_MV) { if (!lowSince) lowSince = now;  if (now - lowSince > 2000) lowBatt = true; }
    else lowSince = 0;
  }

  float acc[3], gyr[3];
  if (!imuOk || !readImu(acc, gyr)) { armed = false;  coast();  digitalWrite(PIN_LED, (now / 100) & 1);  return; }
  pitchRate = gyr[1] - gyroBias[1];
  pitch += pitchRate * dt;
  float an = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
  if (fabsf(an - 1.0f) < ACC_GATE_G) pitch += (accelPitch(acc) - pitch) * dt / FILTER_TAU;
  updateIr(nowUs, vEst / WHEEL_R - pitchRate);             // last tick's model speed, on the body, as sim.py

  float th = fabsf(pitch * RAD_TO_DEG - cfg.trimDeg);
  if (benchUntil) {                                        // bench: open loop, wheels off the ground
    if (now < benchUntil) {
      drive(benchU);  uOut = benchU;  speedModel(benchU);  irSetSign(vEst / WHEEL_R - pitchRate);
      if (!benchT && now >= benchHalf) { noInterrupts();  benchN = irCount;  benchT = irT0;  interrupts();  if (!benchT) benchT = 1; }
    } else { benchUntil = 0;  coast();  uOut = 0;  benchReport(); }
  } else if (lowBatt) {
    armed = false;  coast();  uOut = 0;  speedModel(0);  digitalWrite(PIN_LED, (now / 500) & 1);
  } else if (armed) {
    if (th > FALL_DEG) { armed = false;  coast();  uOut = 0;  uprightSince = 0;  Serial.println("fallen: let go"); }
    else {
      float uPid = pidStep();                              // always runs: it ramps the drive target and keeps its state warm
      policyTick(pitch - cfg.trimDeg * DEG_TO_RAD);
      if (ctlMode == 1 && POLICY_LOADED) { uOut = uPol;  uPrev = uPol;  uApplied = uPol; }   // the PID's motor model follows what was sent
      else { uOut = uPid;  uApplied = uPrev; }
      drive(uOut);
    }
  } else {
    coast();  uOut = 0;  speedModel(0);  irSetSign(vEst / WHEEL_R - pitchRate);
    if (enabled && th < ARM_DEG) {
      if (!uprightSince) uprightSince = now ? now : 1;
      else if (now - uprightSince > ARM_MS) { armed = true;  pidReset();  policyReset();  Serial.println(irPresent() ? "armed, wheel sensor in use" : "armed"); }
    } else uprightSince = 0;
  }
  if (!lowBatt) digitalWrite(PIN_LED, armed ? HIGH : (now / 250) & 1);
  if (tick % 8 == 0) webSample(now);
  if (stream && tick % 8 == 0) {
    uint32_t n;  noInterrupts();  n = irCount;  interrupts();
    Serial.printf("%lu,%.2f,%.1f,%.3f,%.3f,%.3f,%d,%lu,%.2f\n", (unsigned long)now, pitch * RAD_TO_DEG, pitchRate * RAD_TO_DEG, uOut,
                  vUsed, xEst, irStatus, (unsigned long)n, vbat);
  }
  if (irWatch && tick % 80 == 0) showIr();
}
