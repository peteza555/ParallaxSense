// ParallaxSense — Sensor Node A (สวมที่คอ/ศีรษะ)
// MPU6050 (I2C) + BH1750 (I2C, lux) หรือโมดูลแสง LDR 3 ขา -> ESP-NOW -> Gateway
// แยกงานเป็น 3 FreeRTOS task (imu / comms / light) ดู namespace rtos (E1)
//
// ต่อสาย (MPU6050 กับ BH1750 ใช้สาย I2C ร่วมกัน ต่อขนานกันได้เลย):
//   MPU6050 : VCC -> 3V3, GND -> GND, SDA -> GPIO21, SCL -> GPIO22, AD0 -> GND (address 0x68)
//   BH1750  : VCC -> 3V3, GND -> GND, SDA -> GPIO21, SCL -> GPIO22, ADDR -> ไม่ต่อ/GND (address 0x23)
//   (ถ้าใช้โมดูล LDR 3 ขาแทน: VCC -> 3V3, GND -> GND, สัญญาณ -> LIGHT_PIN แล้วตั้ง LIGHT_BH1750=0)
//   ตั้งค่าเซนเซอร์แสงได้ที่ platformio.ini [env:node_a] build_flags

#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#include <math.h>
#include "packet.h"
#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "Missing include/secrets.h -> copy include/secrets.h.example to include/secrets.h and fill in real values"
#endif

// ---------------- Config ----------------
static const int      PIN_SDA            = 21;
static const int      PIN_SCL            = 22;
static const uint32_t IMU_PERIOD_US      = 10000;  // อ่าน IMU 100 Hz ให้ filter แม่น
static const uint32_t SEND_INTERVAL_MS   = 200;    // ส่งให้ gateway 5 Hz
static const uint32_t STATS_INTERVAL_MS  = 2000;
static const uint32_t RESCAN_AFTER_FAILS = 15;     // ส่งไม่ถึงติดกัน 15 ครั้ง -> หา channel ใหม่
static const uint32_t IMU_REINIT_AFTER   = 50;     // อ่าน IMU พลาดติดกัน 50 ครั้ง -> init ใหม่

// ---------------- FreeRTOS (E1) ----------------
// 3 task บน core 1 (Wi-Fi/ESP-NOW ของระบบอยู่ core 0):
//   imu   prio 3 : อ่าน MPU6050 ทุก 10 ms (vTaskDelayUntil) + filter + calibrate
//                  สูงสุดเพราะ complementary filter ต้องการ dt สม่ำเสมอ 100 Hz พลาดรอบ = มุมเพี้ยน
//   comms prio 2 : ส่ง ESP-NOW ทุก 200 ms + สแกน channel ใหม่เมื่อส่งไม่ถึง
//                  ต่ำกว่า imu เพราะ WiFi.scanNetworks บล็อกได้ ~2 s (เดิมอยู่ loop เดียวกัน IMU จึงหยุดตอนสแกน)
//   light prio 1 : อ่าน BH1750 ทุก 200 ms — เซนเซอร์ช้า (วัดรอบละ ~120 ms) ค่าช้าไปเล็กน้อยไม่กระทบ
// สื่อสารกัน:
//   attitudeBox / lightBox : queue ยาว 1 แบบ mailbox (xQueueOverwrite / xQueuePeek) = ค่าล่าสุดเสมอ ไม่ต้องรอคิว
//   i2cMutex               : MPU6050 กับ BH1750 ใช้สาย I2C ร่วมกัน -> ห้ามสอง task คุยพร้อมกัน
//   events                 : event group สั่ง calibrate จาก ISR ปุ่ม BOOT (CAL_BUTTON) และคำสั่ง gateway (CAL_GATEWAY)
//   task notification      : onRecv ปลุก comms ให้ตอบ ACK ของคำสั่งทันที ไม่ต้องรอรอบ 200 ms (E4)
namespace rtos {
const UBaseType_t PRIO_IMU = 3, PRIO_COMMS = 2, PRIO_LIGHT = 1;
const EventBits_t CAL_BUTTON = 1 << 0, CAL_GATEWAY = 1 << 1;

TaskHandle_t       comms       = nullptr;
SemaphoreHandle_t  i2cMutex    = nullptr;
EventGroupHandle_t events      = nullptr;
QueueHandle_t      attitudeBox = nullptr;
QueueHandle_t      lightBox    = nullptr;
volatile uint32_t  imuMaxGapUs = 0;  // ช่วงห่างของรอบ IMU ที่ยาวที่สุด (วัดความสม่ำเสมอ) รีเซ็ตทุกครั้งที่พิมพ์สถิติ

struct Attitude {
  float pitch, roll, gyro;
  bool  ok;  // อ่าน IMU ได้และ filter พร้อม (ระหว่าง calibrate = false)
};
struct LightReading {
  float value;
  bool  ok;
};

// ล็อกสาย I2C ระหว่างคุยกับอุปกรณ์หนึ่งรอบ (ปลดเองเมื่อออกจาก scope) ก่อนสร้าง task ยังไม่มี mutex = ไม่ต้องล็อก
struct I2cLock {
  bool ok;
  I2cLock() : ok(!i2cMutex || xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(50)) == pdTRUE) {}
  ~I2cLock() {
    if (ok && i2cMutex) xSemaphoreGive(i2cMutex);
  }
};
}  // namespace rtos

// ---------------- MPU6050: driver ระดับ register (จุดเริ่มของ E8) ----------------
namespace mpu {
const uint8_t ADDR             = 0x68;
const uint8_t REG_SMPLRT_DIV   = 0x19;
const uint8_t REG_CONFIG       = 0x1A;
const uint8_t REG_GYRO_CONFIG  = 0x1B;
const uint8_t REG_ACCEL_CONFIG = 0x1C;
const uint8_t REG_ACCEL_XOUT_H = 0x3B;
const uint8_t REG_PWR_MGMT_1   = 0x6B;
const uint8_t REG_WHO_AM_I     = 0x75;
const float   ACCEL_LSB_PER_G  = 16384.0f;  // ช่วง ±2 g
const float   GYRO_LSB_PER_DPS = 131.0f;    // ช่วง ±250 dps

struct Sample {
  float ax, ay, az;  // g
  float gx, gy, gz;  // deg/s
};

bool writeReg(uint8_t reg, uint8_t val) {
  rtos::I2cLock lock;
  if (!lock.ok) return false;
  Wire.beginTransmission(ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t reg, uint8_t *buf, int len) {
  rtos::I2cLock lock;
  if (!lock.ok) return false;
  Wire.beginTransmission(ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;  // repeated start
  if (Wire.requestFrom((int)ADDR, len) != len) return false;
  for (int i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

bool begin() {
  uint8_t who = 0;
  if (!readRegs(REG_WHO_AM_I, &who, 1)) return false;
  // ของแท้ได้ 0x68; บอร์ด clone บางรุ่นได้ 0x70/0x72/0x98 แต่ใช้ register ชุดเดียวกัน
  Serial.printf("[MPU] WHO_AM_I = 0x%02X\n", who);
  bool ok = writeReg(REG_PWR_MGMT_1, 0x01)      // ปลุกจาก sleep, ใช้ clock จาก PLL gyro X
         && writeReg(REG_SMPLRT_DIV, 9)         // 1 kHz / (1 + 9) = 100 Hz
         && writeReg(REG_CONFIG, 0x03)          // DLPF ~44 Hz ลด noise
         && writeReg(REG_GYRO_CONFIG, 0x00)     // ±250 dps
         && writeReg(REG_ACCEL_CONFIG, 0x00);   // ±2 g
  delay(50);
  return ok;
}

static inline int16_t be16(const uint8_t *b) { return (int16_t)((b[0] << 8) | b[1]); }

bool read(Sample &s) {
  uint8_t b[14];  // ACCEL_X..Z (6), TEMP (2), GYRO_X..Z (6)
  if (!readRegs(REG_ACCEL_XOUT_H, b, sizeof(b))) return false;
  s.ax = be16(&b[0]) / ACCEL_LSB_PER_G;
  s.ay = be16(&b[2]) / ACCEL_LSB_PER_G;
  s.az = be16(&b[4]) / ACCEL_LSB_PER_G;
  s.gx = be16(&b[8]) / GYRO_LSB_PER_DPS;
  s.gy = be16(&b[10]) / GYRO_LSB_PER_DPS;
  s.gz = be16(&b[12]) / GYRO_LSB_PER_DPS;
  return true;
}
}  // namespace mpu

// ---------------- เซนเซอร์แสง: BH1750 (lux) หรือโมดูล LDR 3 ขา ----------------
// ตั้งค่าผ่าน build_flags ใน platformio.ini:
//   LIGHT_BH1750       1 = ใช้ BH1750 ทาง I2C (ไม่สนค่า LIGHT_* ด้านล่าง), 0 = ใช้โมดูล LDR
//   LIGHT_ENABLED      1 = ต่อแล้ว, 0 = ยังไม่ต่อ (gateway จะไม่ส่ง a_light)
//   LIGHT_PIN          ขาที่ต่อสัญญาณ
//   LIGHT_DIGITAL_ONLY 1 = อ่านแบบ digital สว่าง/มืด (ใช้ขา GPIO ไหนก็ได้ เช่น 19)
//                      0 = อ่านแบบ analog 0-100% (ต้องเป็น ADC1: GPIO32-39 เพราะ ADC2 ใช้ไม่ได้ตอนเปิด ESP-NOW)
//   LIGHT_INVERT       1 = เอามือบังแล้วค่ากลับด้าน
#ifndef LIGHT_ENABLED
#define LIGHT_ENABLED 0
#endif
#ifndef LIGHT_PIN
#define LIGHT_PIN 19
#endif
#ifndef LIGHT_DIGITAL_ONLY
#define LIGHT_DIGITAL_ONLY 1
#endif
#ifndef LIGHT_INVERT
#define LIGHT_INVERT 0
#endif
#ifndef LIGHT_BH1750
#define LIGHT_BH1750 0
#endif

namespace light {
const bool  BH1750        = LIGHT_BH1750;
const bool  ENABLED       = LIGHT_ENABLED || LIGHT_BH1750;
const int   PIN           = LIGHT_PIN;
const bool  DIGITAL_ONLY  = LIGHT_DIGITAL_ONLY;
const bool  INVERT        = LIGHT_INVERT;
const float FULL_SCALE_MV = 3100.0f;  // ADC ของ ESP32 อ่านได้สูงสุดราว 3.1 V

// BH1750 ระดับ register: ส่ง opcode 1 byte, อ่านค่าดิบ 2 byte (big-endian), lux = raw / 1.2
const uint8_t  BH_ADDRS[]   = {0x23, 0x5C};  // ขา ADDR ไม่ต่อ/GND = 0x23, ต่อ 3V3 = 0x5C -> ลองทั้งคู่
const uint8_t  BH_POWER_ON  = 0x01;
const uint8_t  BH_CONT_HRES = 0x10;  // วัดต่อเนื่อง ละเอียด 1 lx, ได้ค่าใหม่ทุก ~120 ms
const uint32_t BH_RETRY_MS  = 5000;  // หาไม่เจอ/หลุด -> ลองใหม่ทุก 5 วินาที (เสียบสายทีหลังได้)
uint8_t  bhAddr = 0x23;
bool     bhOk = false;
uint32_t bhLastTry = 0;

bool bhCmd(uint8_t op) {
  rtos::I2cLock lock;
  if (!lock.ok) return false;
  Wire.beginTransmission(bhAddr);
  Wire.write(op);
  return Wire.endTransmission() == 0;
}

bool bhBegin() {
  bhLastTry = millis();
  for (uint8_t a : BH_ADDRS) {
    bhAddr = a;
    bhOk = bhCmd(BH_POWER_ON) && bhCmd(BH_CONT_HRES);
    if (bhOk) return true;
  }
  return false;
}

// พิมพ์ทุก address ที่ตอบบนสาย I2C (ช่วยหาว่าต่อสายถูกไหม: MPU6050 = 0x68, BH1750 = 0x23 หรือ 0x5C)
void scanI2c() {
  Serial.print("[I2C] scan:");
  int found = 0;
  for (uint8_t a = 0x08; a < 0x78; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf(" 0x%02X", a);
      found++;
    }
  }
  Serial.println(found ? "" : " nothing (check SDA D21 / SCL D22 / 3V3 / GND)");
}

void begin() {
  if (BH1750) bhBegin();
  else if (ENABLED && DIGITAL_ONLY) pinMode(PIN, INPUT);
}

const char *unit() { return BH1750 ? "lx" : "%"; }

// คืนค่าความสว่าง 0-100% (100 = สว่างสุด) — เป็นค่าสัมพัทธ์ ไม่ใช่ lux
float readPercent() {
  float pct;
  if (DIGITAL_ONLY) {
    pct = digitalRead(PIN) ? 100.0f : 0.0f;
  } else {
    uint32_t sumMv = 0;
    for (int i = 0; i < 8; i++) sumMv += analogReadMilliVolts(PIN);  // เฉลี่ย 8 ครั้งลด noise
    pct = constrain(sumMv / 8.0f / FULL_SCALE_MV * 100.0f, 0.0f, 100.0f);
  }
  return INVERT ? 100.0f - pct : pct;
}

// อ่านค่าล่าสุด: true = ได้ค่าจริง (BH1750 -> lux, LDR -> %)
bool read(float &out) {
  if (BH1750) {
    if (!bhOk) {
      if (millis() - bhLastTry < BH_RETRY_MS || !bhBegin()) return false;
      Serial.printf("[I2C] BH1750 found at 0x%02X\n", bhAddr);  // เสียบ/แก้สายตอนเครื่องเปิดอยู่ก็เจอเอง
    }
    uint16_t raw;
    {
      rtos::I2cLock lock;
      if (!lock.ok) return false;  // IMU ใช้สายอยู่นานผิดปกติ -> ข้ามรอบนี้
      if (Wire.requestFrom((int)bhAddr, 2) != 2) {
        bhOk = false;
        return false;
      }
      raw = (uint16_t)Wire.read() << 8;
      raw |= Wire.read();
    }
    out = raw / 1.2f;
    return true;
  }
  if (!ENABLED) return false;
  out = readPercent();
  return true;
}
}  // namespace light

// ---------------- Attitude (complementary filter) ----------------
static float pitchDeg = 0, rollDeg = 0, gyroMag = 0;
static bool  attitudeReady = false;

static float wrap180(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

void updateAttitude(const mpu::Sample &s, float dt) {
  float accPitch = atan2f(-s.ax, sqrtf(s.ay * s.ay + s.az * s.az)) * RAD_TO_DEG;
  float accRoll  = atan2f(s.ay, s.az) * RAD_TO_DEG;
  gyroMag = sqrtf(s.gx * s.gx + s.gy * s.gy + s.gz * s.gz);
  if (!attitudeReady) {
    pitchDeg = accPitch;
    rollDeg  = accRoll;
    attitudeReady = true;
    return;
  }
  const float alpha = 0.96f;  // เชื่อ gyro ระยะสั้น, accel ระยะยาว
  // เขียนแบบ g + (1-alpha)*(acc - g) แล้ว wrap ส่วนต่างให้อยู่ใน ±180
  // ไม่งั้นตอนมุมข้าม ±180 (เช่น -179 -> +179) ค่าจะเฉลี่ยผิดและไหลเกิน ±180
  float gPitch = wrap180(pitchDeg + s.gy * dt);
  float gRoll  = wrap180(rollDeg + s.gx * dt);
  pitchDeg = wrap180(gPitch + (1.0f - alpha) * wrap180(accPitch - gPitch));
  rollDeg  = wrap180(gRoll + (1.0f - alpha) * wrap180(accRoll - gRoll));
}

// ---------------- Calibration ----------------
// 1) gyro bias : วางนิ่ง ~2 วินาที เฉลี่ยค่า gyro (ควรเป็น 0) แล้วลบออกทุก sample ไม่งั้นมุมค่อย ๆ ไหล
// 2) ท่าอ้างอิง: เก็บทิศแรงโน้มถ่วงตอน "นั่งตัวตรง" แล้วหมุนทุก sample ให้ทิศนั้นเป็นแกน +Z
//    => นั่งตรง = pitch/roll 0° ไม่ว่าจะติดบอร์ดเอียง/ตะแคงแค่ไหนในกล่อง
// ทำตอนบูต และทุกครั้งที่กดปุ่ม BOOT (GPIO0) — ISR แค่ตั้ง flag แล้วไปทำต่อใน loop (deferred processing)
//
// ตั้งค่าใน platformio.ini [env:node_a] ถ้าก้มหน้าแล้วค่าไปขยับผิดช่อง:
//   IMU_SWAP_PITCH_ROLL=1  ก้มหน้าแล้ว roll เปลี่ยนแทน pitch
//   IMU_INVERT_PITCH=1     ก้มหน้าแล้ว pitch ติดลบ (อยากให้ก้ม = บวก)
//   IMU_INVERT_ROLL=1      เอียงขวาแล้ว roll ติดลบ
#ifndef IMU_SWAP_PITCH_ROLL
#define IMU_SWAP_PITCH_ROLL 0
#endif
#ifndef IMU_INVERT_PITCH
#define IMU_INVERT_PITCH 0
#endif
#ifndef IMU_INVERT_ROLL
#define IMU_INVERT_ROLL 0
#endif

namespace calib {
const int      PIN_BUTTON   = 0;     // ปุ่ม BOOT บนบอร์ด ESP32 DevKit
const int      SAMPLES      = 200;   // 200 x 10 ms = 2 วินาที
const float    STILL_DPS    = 3.0f;  // gyro แกว่งเกินนี้ = ยังขยับอยู่
const int      MAX_TRIES    = 5;

float bias[3] = {0, 0, 0};                      // deg/s
float R[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};  // หมุนทิศ gravity ตอนนั่งตรง -> +Z
volatile uint32_t lastPressMs = 0;

// ISR ปุ่ม BOOT: แค่ตั้ง bit ใน event group (deferred processing) แล้ว imu task ไป calibrate เอง
void IRAM_ATTR onButton() {
  uint32_t now = millis();
  if (now - lastPressMs > 500 && rtos::events) {  // debounce
    lastPressMs = now;
    BaseType_t woken = pdFALSE;
    xEventGroupSetBitsFromISR(rtos::events, rtos::CAL_BUTTON, &woken);
    portYIELD_FROM_ISR(woken);
  }
}

static void rotate(float v[3]) {
  float x = v[0], y = v[1], z = v[2];
  for (int i = 0; i < 3; i++) v[i] = R[i][0] * x + R[i][1] * y + R[i][2] * z;
}

// ใช้กับทุก sample ก่อนเข้า filter
void apply(mpu::Sample &s) {
  float a[3] = {s.ax, s.ay, s.az};
  float g[3] = {s.gx - bias[0], s.gy - bias[1], s.gz - bias[2]};
  rotate(a);
  rotate(g);
  s.ax = a[0]; s.ay = a[1]; s.az = a[2];
  s.gx = g[0]; s.gy = g[1]; s.gz = g[2];
}

// สร้าง R ที่หมุนเวกเตอร์หนึ่งหน่วย u ไปเป็น (0,0,1) ด้วยสูตร Rodrigues
static void alignToZ(const float u[3]) {
  float c = u[2];  // cos มุมระหว่าง u กับ +Z
  if (c < -0.9999f) {  // คว่ำพอดี: หมุน 180° รอบแกน X
    float flip[3][3] = {{1, 0, 0}, {0, -1, 0}, {0, 0, -1}};
    memcpy(R, flip, sizeof(R));
    return;
  }
  // v = u x z = (uy, -ux, 0), K = [v]x, R = I + K + K^2 / (1 + c)
  float vx = u[1], vy = -u[0];
  float K[3][3] = {{0, 0, vy}, {0, 0, -vx}, {-vy, vx, 0}};
  float k = 1.0f / (1.0f + c);
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) {
      float k2 = 0;
      for (int m = 0; m < 3; m++) k2 += K[i][m] * K[m][j];
      R[i][j] = (i == j ? 1.0f : 0.0f) + K[i][j] + k2 * k;
    }
}

// วัดนิ่ง ๆ 2 วินาที: ได้ gyro bias + ทิศ gravity -> ตั้ง R ใหม่ แล้วให้ filter เริ่มใหม่จากท่านี้
bool run() {
  Serial.println("[CAL] keep still and sit straight for 2 s ...");
  for (int attempt = 1; attempt <= MAX_TRIES; attempt++) {
    double sa[3] = {0, 0, 0}, sg[3] = {0, 0, 0};
    float gmin[3] = {1e9, 1e9, 1e9}, gmax[3] = {-1e9, -1e9, -1e9};
    int n = 0;
    for (int i = 0; i < SAMPLES; i++) {
      mpu::Sample s;
      if (mpu::read(s)) {
        float g[3] = {s.gx, s.gy, s.gz};
        sa[0] += s.ax; sa[1] += s.ay; sa[2] += s.az;
        for (int k = 0; k < 3; k++) {
          sg[k] += g[k];
          gmin[k] = min(gmin[k], g[k]);
          gmax[k] = max(gmax[k], g[k]);
        }
        n++;
      }
      delay(10);
    }
    if (n < SAMPLES / 2) {
      Serial.println("[CAL] FAIL: MPU6050 not responding");
      return false;
    }
    float spread = 0;
    for (int k = 0; k < 3; k++) spread = max(spread, gmax[k] - gmin[k]);
    bool still = spread < 2 * STILL_DPS;
    if (!still && attempt < MAX_TRIES) {
      Serial.printf("[CAL] moving (gyro spread %.1f dps) -> try again %d/%d\n", spread, attempt + 1, MAX_TRIES);
      continue;
    }

    float a[3] = {(float)(sa[0] / n), (float)(sa[1] / n), (float)(sa[2] / n)};
    float mag = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    if (mag < 0.5f) {
      Serial.println("[CAL] FAIL: accel reads ~0 g");
      return false;
    }
    for (int k = 0; k < 3; k++) {
      bias[k] = (float)(sg[k] / n);
      a[k] /= mag;
    }
    alignToZ(a);
    attitudeReady = false;  // filter เริ่มใหม่จากท่าอ้างอิง -> pitch/roll ~ 0
    Serial.printf("[CAL] %s gyro bias=(%.2f, %.2f, %.2f) dps | gravity=(%.2f, %.2f, %.2f) |g|=%.2f | mount tilt=%.0f deg\n",
                  still ? "OK" : "WARN (was moving, accepted anyway)", bias[0], bias[1], bias[2], a[0], a[1],
                  a[2], mag, acosf(constrain(a[2], -1.0f, 1.0f)) * RAD_TO_DEG);
    if (mag < 0.85f || mag > 1.15f) Serial.println("[CAL] warn: |g| far from 1.0 -> check MPU6050 wiring/mounting");
    return true;
  }
  return false;
}

void begin() {
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_BUTTON), onButton, FALLING);
}
}  // namespace calib

// ค่าที่ส่งออก (หลังสลับแกน/กลับเครื่องหมายตาม build flag)
static float outPitch() {
  float v = IMU_SWAP_PITCH_ROLL ? rollDeg : pitchDeg;
  return IMU_INVERT_PITCH ? -v : v;
}
static float outRoll() {
  float v = IMU_SWAP_PITCH_ROLL ? pitchDeg : rollDeg;
  return IMU_INVERT_ROLL ? -v : v;
}

// ---------------- ESP-NOW ----------------
static uint8_t gatewayMac[6] = GATEWAY_MAC;
static int32_t currentChannel = 0;
static volatile uint32_t sendOk = 0, sendFail = 0, consecutiveFail = 0;

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
// Arduino-ESP32 3.3+ (ESP-IDF 5.5) เปลี่ยน signature ของ send callback
void onSent(const esp_now_send_info_t *info, esp_now_send_status_t status) {
#else
void onSent(const uint8_t *mac, esp_now_send_status_t status) {
#endif
  if (status == ESP_NOW_SEND_SUCCESS) {
    sendOk++;
    consecutiveFail = 0;
  } else {
    sendFail++;
    consecutiveFail++;
  }
}

// คำสั่งจาก gateway (ทิศกลับของ ESP-NOW): รับเฉพาะจาก GATEWAY_MAC แล้วแค่ตั้ง flag ให้ loop ทำต่อ
static volatile uint32_t lastCmdId = 0;
static volatile uint32_t ackId = 0;   // E4: cmd_id ที่ต้องตอบ ACK (0 = ไม่มี) comms task เป็นคนส่ง
static volatile uint8_t  ackCmd = 0;

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  const uint8_t *mac = info->src_addr;
#else
void onRecv(const uint8_t *mac, const uint8_t *data, int len) {
#endif
  if (len != (int)sizeof(GatewayCommand) || memcmp(mac, gatewayMac, 6) != 0) return;
  GatewayCommand c;
  memcpy(&c, data, sizeof(c));
  if (c.version != CMD_VERSION || c.magic != CMD_MAGIC || c.cmd_id == 0) return;
  ackCmd = c.cmd;
  ackId  = c.cmd_id;                  // ตอบทุกครั้ง แม้เป็นคำสั่งซ้ำ (ACK รอบก่อนอาจหล่น)
  if (rtos::comms) xTaskNotifyGive(rtos::comms);  // ปลุก comms ให้ส่ง ACK (callback อยู่ใน Wi-Fi task ไม่ใช่ ISR)
  if (c.cmd_id == lastCmdId) return;  // ส่งซ้ำ = ทำครั้งเดียว
  lastCmdId = c.cmd_id;
  if (c.cmd == CMD_CALIBRATE && rtos::events) xEventGroupSetBits(rtos::events, rtos::CAL_GATEWAY);  // callback อยู่ใน Wi-Fi task
}

// ESP-NOW ต้องอยู่ channel เดียวกับ Wi-Fi ที่ gateway ต่ออยู่ จึงสแกนหา channel ของ hotspot
bool tuneToGatewayChannel() {
  Serial.printf("[NOW] scanning for \"%s\" ...\n", WIFI_SSID);
  int n = WiFi.scanNetworks(false, true);
  int32_t ch = 0;
  for (int i = 0; i < n; i++) {
    if (WiFi.SSID(i) == WIFI_SSID) {
      ch = WiFi.channel(i);
      break;
    }
  }
  WiFi.scanDelete();
  if (ch <= 0) {
    Serial.println("[NOW] SSID not found (hotspot off?) -> retry later");
    return false;
  }
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel((uint8_t)ch, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);
  currentChannel = ch;
  Serial.printf("[NOW] using channel %ld\n", (long)ch);
  return true;
}

bool setupEspNow() {
  if (esp_now_init() != ESP_OK) return false;
  esp_now_register_send_cb(onSent);
  esp_now_register_recv_cb(onRecv);
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, gatewayMac, 6);
  peer.channel = 0;  // 0 = ใช้ channel ปัจจุบันของ interface
  peer.ifidx   = WIFI_IF_STA;
  peer.encrypt = false;
  return esp_now_add_peer(&peer) == ESP_OK;
}

// ---------------- Tasks (E1) ----------------
// imu (prio 3): 100 Hz แบบ vTaskDelayUntil (ไม่ drift), รับคำสั่ง calibrate จาก event group, เขียนผลลง attitudeBox
void imuTask(void *) {
  uint32_t   errors = 0, lastUs = micros();
  TickType_t wake   = xTaskGetTickCount();
  for (;;) {
    EventBits_t cal = xEventGroupClearBits(rtos::events, rtos::CAL_BUTTON | rtos::CAL_GATEWAY);  // คืนค่าก่อนเคลียร์
    if (cal) {
      if (cal & rtos::CAL_GATEWAY) Serial.println("[CAL] requested by gateway button");
      rtos::Attitude busy = {0, 0, 0, false};
      xQueueOverwrite(rtos::attitudeBox, &busy);  // ระหว่าง calibrate บอก comms ว่ามุมยังใช้ไม่ได้
      calib::run();
      wake   = xTaskGetTickCount();
      lastUs = micros();
    }

    vTaskDelayUntil(&wake, pdMS_TO_TICKS(IMU_PERIOD_US / 1000));
    uint32_t nowUs = micros();
    uint32_t gap   = nowUs - lastUs;
    if (gap > rtos::imuMaxGapUs) rtos::imuMaxGapUs = gap;
    lastUs = nowUs;

    mpu::Sample s;
    bool ok = mpu::read(s);
    if (ok) {
      errors = 0;
      calib::apply(s);
      updateAttitude(s, gap / 1e6f);
    } else if (++errors >= IMU_REINIT_AFTER) {
      Serial.println("[MPU] read failing -> re-init");
      errors = 0;
      mpu::begin();
    }
    rtos::Attitude a = {outPitch(), outRoll(), gyroMag, ok && attitudeReady};
    xQueueOverwrite(rtos::attitudeBox, &a);
  }
}

// light (prio 1): อ่านเซนเซอร์แสงทุก 200 ms เขียนลง lightBox
void lightTask(void *) {
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    rtos::LightReading r = {0, false};
    r.ok = light::read(r.value);
    xQueueOverwrite(rtos::lightBox, &r);
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(SEND_INTERVAL_MS));
  }
}

// E4: ส่ง ACK ของคำสั่งล่าสุดกลับไป gateway
void sendPendingAck() {
  uint32_t id = ackId;
  if (!id) return;
  ackId = 0;
  CommandAck ack = {CMD_VERSION, ACK_MAGIC, NODE_A, ackCmd, id};
  esp_now_send(gatewayMac, (const uint8_t *)&ack, sizeof(ack));
}

// comms (prio 2): ทุก 200 ms อ่านค่าล่าสุดจาก mailbox (xQueuePeek ไม่ดึงออก) -> ส่ง ESP-NOW, สแกนใหม่เมื่อส่งไม่ถึง
// ระหว่างรอรอบถัดไป: รอ task notification จาก onRecv แทน vTaskDelayUntil -> มีคำสั่งเข้ามาก็ตอบ ACK ได้ทันที
void commsTask(void *) {
  const TickType_t period = pdMS_TO_TICKS(SEND_INTERVAL_MS);
  uint32_t   seq = 0, lastStatsMs = 0;
  TickType_t next = xTaskGetTickCount() + period;
  for (;;) {
    TickType_t left = next - xTaskGetTickCount();
    if ((int32_t)left > 0) {
      if (ulTaskNotifyTake(pdTRUE, left)) sendPendingAck();  // ถูกปลุกก่อนถึงรอบ = มีคำสั่ง
      continue;                                              // วนกลับไปเช็กเวลาที่เหลือ
    }
    next += period;
    if ((int32_t)(xTaskGetTickCount() - next) > 0) next = xTaskGetTickCount() + period;  // ช้าไปหลายรอบ (เช่นสแกน) ไม่ไล่ส่งย้อน
    sendPendingAck();
    rtos::Attitude     a = {0, 0, 0, false};
    rtos::LightReading l = {0, false};
    xQueuePeek(rtos::attitudeBox, &a, 0);
    xQueuePeek(rtos::lightBox, &l, 0);

    uint32_t   nowMs = millis();
    NodePacket p     = {};
    p.version      = PACKET_VERSION;
    p.node_id      = NODE_A;
    p.flags        = (a.ok ? FLAG_IMU_OK : 0) | (l.ok ? FLAG_LIGHT_OK : 0) | (l.ok && light::BH1750 ? FLAG_LIGHT_LUX : 0);
    p.seq          = ++seq;
    p.uptime_ms    = nowMs;
    p.pitch_deg    = a.pitch;
    p.roll_deg     = a.roll;
    p.gyro_mag_dps = a.gyro;
    p.light_pct    = l.ok ? l.value : 0;
    esp_err_t err = esp_now_send(gatewayMac, (const uint8_t *)&p, sizeof(p));
    if (err != ESP_OK) Serial.printf("[NOW] esp_now_send error %d\n", (int)err);

    if (consecutiveFail >= RESCAN_AFTER_FAILS) {  // สแกนบล็อก task นี้ ~2 s แต่ imu (prio สูงกว่า) ยังวิ่งต่อ
      consecutiveFail = 0;
      Serial.println("[NOW] gateway unreachable -> rescan channel");
      tuneToGatewayChannel();
      next = xTaskGetTickCount() + period;
    }

    if (nowMs - lastStatsMs >= STATS_INTERVAL_MS) {
      lastStatsMs = nowMs;
      uint32_t ok = sendOk, fail = sendFail;
      float    pdr = (ok + fail) ? 100.0f * ok / (ok + fail) : 0;
      char     lightStr[16];
      if (l.ok) snprintf(lightStr, sizeof(lightStr), "%.0f%s", l.value, light::unit());
      else snprintf(lightStr, sizeof(lightStr), "%s", light::ENABLED ? "n/a" : "off");
      uint32_t gapUs = rtos::imuMaxGapUs;
      rtos::imuMaxGapUs = 0;
      Serial.printf("[A] seq=%lu pitch=%.1f roll=%.1f gyro=%.1f light=%s | ch=%ld sent ok=%lu fail=%lu (%.1f%%) | imu max gap %.1f ms\n",
                    (unsigned long)seq, a.pitch, a.roll, a.gyro, lightStr, (long)currentChannel, (unsigned long)ok,
                    (unsigned long)fail, pdr, gapUs / 1000.0f);
    }
  }
}

// ---------------- Main ----------------
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== ParallaxSense Node A ===");

  // สร้าง object ของ RTOS ก่อนเริ่ม I2C/ISR (ISR และ callback ตรวจว่ามีแล้วก่อนใช้)
  rtos::i2cMutex    = xSemaphoreCreateMutex();
  rtos::events      = xEventGroupCreate();
  rtos::attitudeBox = xQueueCreate(1, sizeof(rtos::Attitude));
  rtos::lightBox    = xQueueCreate(1, sizeof(rtos::LightReading));

  Wire.begin(PIN_SDA, PIN_SCL, 100000);  // 100 kHz: สาย jumper ยาว + 2 อุปกรณ์ บน 400 kHz อ่าน BH1750 พลาด (ได้ 0xFFFF)
  light::scanI2c();
  bool imuOk = mpu::begin();
  light::begin();
  if (light::BH1750) {
    if (light::bhOk) Serial.printf("[I2C] MPU6050 %s | BH1750 OK at 0x%02X\n", imuOk ? "OK" : "FAIL", light::bhAddr);
    else Serial.printf("[I2C] MPU6050 %s | BH1750 not found at 0x23/0x5C (check SDA/SCL/3V3, will retry every 5 s)\n",
                       imuOk ? "OK" : "FAIL");
  } else if (light::ENABLED) {
    Serial.printf("[I2C] MPU6050 %s | light sensor on GPIO%d (%s)\n", imuOk ? "OK" : "FAIL", light::PIN,
                  light::DIGITAL_ONLY ? "digital" : "analog");
  } else {
    Serial.printf("[I2C] MPU6050 %s | light sensor disabled\n", imuOk ? "OK" : "FAIL");
  }
  calib::begin();
  if (imuOk) calib::run();
  Serial.println("[CAL] press BOOT button anytime to re-zero (sit straight first)");

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  Serial.printf("[NOW] my MAC = %s\n", WiFi.macAddress().c_str());
  while (!tuneToGatewayChannel()) delay(3000);
  if (!setupEspNow()) {
    Serial.println("[NOW] init failed -> restart");
    delay(1000);
    ESP.restart();
  }

  // core 1 (APP CPU) ทั้งหมด: core 0 เป็นของ Wi-Fi/ESP-NOW stack
  xTaskCreatePinnedToCore(imuTask, "imu", 4096, nullptr, rtos::PRIO_IMU, nullptr, 1);
  xTaskCreatePinnedToCore(commsTask, "comms", 6144, nullptr, rtos::PRIO_COMMS, &rtos::comms, 1);
  xTaskCreatePinnedToCore(lightTask, "light", 3072, nullptr, rtos::PRIO_LIGHT, nullptr, 1);
  Serial.printf("[RTOS] tasks: imu prio %u (10 ms) | comms prio %u (200 ms) | light prio %u (200 ms)\n",
                (unsigned)rtos::PRIO_IMU, (unsigned)rtos::PRIO_COMMS, (unsigned)rtos::PRIO_LIGHT);
}

// งานทั้งหมดอยู่ใน task แล้ว -> ลบ loopTask ของ Arduino ทิ้ง (ไม่กิน CPU วนเปล่า)
void loop() { vTaskDelete(nullptr); }
