// ServoHub-8 rev 1.1 firmware: ESP32-C3 + PCA9685 (0x40) + INA219 (0x41) + MPU-6050 (0x68)
// License: MIT
//
// Serial commands (115200 baud, one per line):
//   S<ch> <deg> [ms]   move servo ch (0-7) to deg (0-180) in ms (default 500)
//   ON / OFF           enable / disable all PWM outputs
//   RST                clear a latched fault (outputs stay off until ON)
#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// Pin map, same as hardware/ServoHub-8.kicad_sch rev 1.1
static constexpr int PIN_SCL     = 0;
static constexpr int PIN_SDA     = 1;
static constexpr int PIN_LED_FLT = 3;
static constexpr int PIN_OE_DRV  = 4;  // drives OE_N through 1 k, HIGH = outputs off
static constexpr int PIN_OE_SENSE= 5;  // reads OE_N; the E-STOP button ties it to 3.3 V
static constexpr int PIN_LED_RUN = 6;

static constexpr uint8_t ADDR_PCA = 0x40, ADDR_INA = 0x41, ADDR_IMU = 0x68;
static constexpr float   SHUNT_OHM = 0.020f;
static constexpr float   LIMIT_MA  = 2600.0f;  // buck converter is rated 3 A
static constexpr uint8_t TRIP_SAMPLES = 3;     // consecutive 2 ms samples above the limit
static constexpr uint8_t NUM_CH = 8;
static constexpr float   PULSE_MIN_US = 500.0f, PULSE_MAX_US = 2500.0f, FRAME_US = 20000.0f;

struct Joint { float cur = 90, start = 90, target = 90; uint32_t t0 = 0, dur = 0; };
static Joint joints[NUM_CH];
static bool  outputsOn = false, faultLatched = false, pcaOk = false, inaOk = false, imuOk = false;
static const char* faultReason = "";
static float busV = 0, currentMa = 0, pitchDeg = 0, rollDeg = 0;
static uint8_t overCount = 0;

static bool wr8(uint8_t a, uint8_t reg, uint8_t v) {
  Wire.beginTransmission(a); Wire.write(reg); Wire.write(v);
  return Wire.endTransmission() == 0;
}
static bool wr16(uint8_t a, uint8_t reg, uint16_t v) {
  Wire.beginTransmission(a); Wire.write(reg); Wire.write(v >> 8); Wire.write(v & 0xFF);
  return Wire.endTransmission() == 0;
}
static bool rd(uint8_t a, uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(a); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(a, n) != n) return false;
  for (uint8_t i = 0; i < n; ++i) buf[i] = Wire.read();
  return true;
}

static void setOutputs(bool on) {
  if (on && (faultLatched || !pcaOk || !inaOk)) return;
  outputsOn = on;
  digitalWrite(PIN_OE_DRV, on ? LOW : HIGH);
  digitalWrite(PIN_LED_RUN, on ? HIGH : LOW);
}
static void trip(const char* why) {
  digitalWrite(PIN_OE_DRV, HIGH);
  outputsOn = false; faultLatched = true; faultReason = why;
  digitalWrite(PIN_LED_RUN, LOW); digitalWrite(PIN_LED_FLT, HIGH);
  Serial.printf("{\"fault\":\"%s\",\"ma\":%.0f}\n", why, currentMa);
}

static bool pcaBegin() {
  bool ok = wr8(ADDR_PCA, 0x00, 0x10);          // sleep, needed to change the prescaler
  ok &= wr8(ADDR_PCA, 0xFE, 121);               // 25 MHz / (4096 * 50 Hz) - 1
  ok &= wr8(ADDR_PCA, 0x01, 0x04);              // totem pole, outputs low when OE is high
  ok &= wr8(ADDR_PCA, 0x00, 0x20);              // wake up, register auto-increment
  delayMicroseconds(600);
  return ok;
}
static bool pcaWrite(uint8_t ch, float deg) {
  deg = constrain(deg, 0.0f, 180.0f);
  float us = PULSE_MIN_US + (PULSE_MAX_US - PULSE_MIN_US) * deg / 180.0f;
  uint16_t off = (uint16_t)lroundf(us * 4096.0f / FRAME_US);
  Wire.beginTransmission(ADDR_PCA);
  Wire.write(0x06 + 4 * ch); Wire.write(0); Wire.write(0); Wire.write(off & 0xFF); Wire.write(off >> 8);
  return Wire.endTransmission() == 0;
}

static bool inaBegin() { return wr16(ADDR_INA, 0x00, 0x099F); }  // 16 V, +/-80 mV shunt, 12 bit, continuous
static bool inaRead() {
  uint8_t b[2];
  if (!rd(ADDR_INA, 0x01, b, 2)) return false;
  currentMa = (int16_t)((b[0] << 8) | b[1]) * 0.01f / SHUNT_OHM;   // 10 uV per LSB
  if (!rd(ADDR_INA, 0x02, b, 2)) return false;
  busV = (((b[0] << 8) | b[1]) >> 3) * 0.004f;
  return true;
}

static bool imuBegin() {
  uint8_t id = 0;
  if (!rd(ADDR_IMU, 0x75, &id, 1)) return false;
  return wr8(ADDR_IMU, 0x6B, 0x01) && wr8(ADDR_IMU, 0x1A, 0x03) && wr8(ADDR_IMU, 0x1B, 0x08) && wr8(ADDR_IMU, 0x1C, 0x08);
}
static void imuUpdate(float dt) {
  uint8_t b[14];
  if (!rd(ADDR_IMU, 0x3B, b, 14)) { imuOk = false; return; }
  auto w = [&](int i) { return (float)(int16_t)((b[i] << 8) | b[i + 1]); };
  float ax = w(0), ay = w(2), az = w(4), gx = w(8) / 65.5f, gy = w(10) / 65.5f;
  float accPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG, accRoll = atan2f(ay, az) * RAD_TO_DEG;
  pitchDeg = 0.98f * (pitchDeg + gy * dt) + 0.02f * accPitch;
  rollDeg  = 0.98f * (rollDeg  + gx * dt) + 0.02f * accRoll;
}

static void handleLine(String s) {
  s.trim(); s.toUpperCase();
  if (s == "ON") setOutputs(true);
  else if (s == "OFF") setOutputs(false);
  else if (s == "RST") { faultLatched = false; faultReason = ""; overCount = 0; digitalWrite(PIN_LED_FLT, LOW); }
  else if (s.startsWith("S")) {
    int ch = -1, ms = 500; float deg = 0;
    if (sscanf(s.c_str() + 1, "%d %f %d", &ch, &deg, &ms) >= 2 && ch >= 0 && ch < NUM_CH) {
      Joint& j = joints[ch];
      j.start = j.cur; j.target = constrain(deg, 0.0f, 180.0f); j.t0 = millis(); j.dur = max(ms, 20);
    }
  }
}

void setup() {
  digitalWrite(PIN_OE_DRV, HIGH); pinMode(PIN_OE_DRV, OUTPUT); digitalWrite(PIN_OE_DRV, HIGH);
  pinMode(PIN_OE_SENSE, INPUT);
  pinMode(PIN_LED_RUN, OUTPUT); pinMode(PIN_LED_FLT, OUTPUT);
  Serial.begin(115200);
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  pcaOk = pcaBegin(); inaOk = inaBegin(); imuOk = imuBegin();
  for (uint8_t c = 0; c < NUM_CH; ++c) pcaOk &= pcaWrite(c, joints[c].cur);
  Serial.printf("{\"boot\":\"ServoHub-8\",\"rev\":\"1.1\",\"pca\":%d,\"ina\":%d,\"imu\":%d}\n", pcaOk, inaOk, imuOk);
  if (!pcaOk || !inaOk) digitalWrite(PIN_LED_FLT, HIGH);
}

void loop() {
  static uint32_t tFast = 0, tMove = 0, tLog = 0;
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') { handleLine(line); line = ""; } else if (line.length() < 48) line += c;
  }
  uint32_t now = millis();

  if (now - tFast >= 2) {
    tFast = now;
    if (outputsOn && digitalRead(PIN_OE_SENSE) == HIGH) trip("ESTOP");
    if (inaOk && !inaRead()) { inaOk = false; trip("INA219_LOST"); }
    overCount = currentMa > LIMIT_MA ? overCount + 1 : 0;
    if (outputsOn && overCount >= TRIP_SAMPLES) trip("OVERCURRENT");
  }
  if (now - tMove >= 20) {
    float dt = (now - tMove) / 1000.0f; tMove = now;
    for (uint8_t c = 0; c < NUM_CH; ++c) {
      Joint& j = joints[c];
      if (!j.dur) continue;
      float u = min(1.0f, (now - j.t0) / (float)j.dur);
      j.cur = j.start + (j.target - j.start) * u * u * (3.0f - 2.0f * u);
      if (!pcaWrite(c, j.cur) && outputsOn) { pcaOk = false; trip("PCA9685_LOST"); }
      if (u >= 1.0f) j.dur = 0;
    }
    if (imuOk) imuUpdate(dt);
  }
  if (now - tLog >= 100) {
    tLog = now;
    Serial.printf("{\"ms\":%lu,\"v\":%.2f,\"ma\":%.0f,\"pitch\":%.1f,\"roll\":%.1f,\"imu\":%d,\"out\":%d,\"fault\":\"%s\"}\n",
                  (unsigned long)now, busV, currentMa, pitchDeg, rollDeg, imuOk, outputsOn, faultReason);
  }
}
