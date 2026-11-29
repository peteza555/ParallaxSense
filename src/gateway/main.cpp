// ParallaxSense — Gateway (ESP32)
// รับ ESP-NOW จาก sensor node + อ่าน ultrasonic/PIR ของตัวเอง -> NETPIE2020 (MQTT shadow)
// + ยกธงด้วย servo เมื่อนั่งผิดท่า/ชิดจอเกินไปนานเกิน ALERT_AFTER_MS
//
// ต่อสาย (ใช้ขาฝั่งเดียวกับ VIN/GND ทั้งหมด = ฝั่งซ้ายของบอร์ด, VIN = 5V จาก USB แชร์กันผ่าน breadboard):
//   HC-SR04 : VCC -> VIN, GND -> GND, TRIG -> GPIO14
//             ECHO -> R 1kΩ -> GPIO13 -> R 2kΩ -> GND   (แบ่งแรงดัน 5V -> ~3.3V ห้ามต่อ ECHO ตรงเข้า ESP32)
//   PIR HC-SR501 : VCC -> VIN, GND -> GND, OUT -> GPIO27  (OUT เป็น 3.3V ต่อตรงได้)
//                  jumper ตั้ง H (retrigger), หมุน Time ไปทางน้อยสุด — firmware นับเวลาเอง
//   Servo SG90   : แดง -> VIN, น้ำตาล -> GND, ส้ม (สัญญาณ) -> GPIO26
//                  ถ้าบอร์ดรีเซ็ตตอน servo ขยับ: ใส่ C 470-1000µF คร่อม VIN-GND ใกล้ servo
//   ปุ่มหยุด (โมดูลปุ่ม 3 ขา) : VCC -> 3V3 (ห้าม VIN), GND -> GND, OUT -> GPIO25  ไม่ต้องใส่ R (มี pull-up บนโมดูล)
//                  กดแล้ว OUT เป็น HIGH แทน LOW -> ตั้ง STOP_BTN_ACTIVE_LOW=0 ใน platformio.ini
//   LED สถานะ    : LED บนบอร์ด (GPIO2) ติด = หยุดอยู่, กระพริบ = กำลัง calibrate
//
// library PubSubClient ติดตั้งให้อัตโนมัติจาก lib_deps ใน platformio.ini

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>  // ESP_ARDUINO_VERSION_MAJOR (แยก API core 2.x / 3.x)
#endif
#include <PubSubClient.h>
#include <Preferences.h>  // NVS: จำค่า selector ข้ามการรีบูต
#ifndef PIO_UNIT_TESTING
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include "netpie_ca.h"  // root CA ของ mqtt.netpie.io (E5)
#include <ArduinoOTA.h>  // E6: อัปโหลด firmware ผ่าน Wi-Fi
#endif
#include "packet.h"
#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "Missing include/secrets.h -> copy include/secrets.h.example to include/secrets.h and fill in real values"
#endif
#ifndef OTA_PASSWORD
#define OTA_PASSWORD ""  // ไม่ตั้งรหัส = ปิด OTA (ไม่เปิด OTA แบบไม่มีรหัส)
#endif
#ifndef DISCORD_WEBHOOK_URL
#define DISCORD_WEBHOOK_URL ""  // secrets.h รุ่นเก่ายังไม่มีบรรทัดนี้ = ปิดการแจ้งเตือน
#endif

// ---------------- Config ----------------
static const int      PIN_TRIG            = 14;
static const int      PIN_ECHO            = 13;
static const int      PIN_PIR             = 27;
static const int      PIN_SERVO           = 26;
#ifndef STOP_BTN_PIN
#define STOP_BTN_PIN 25
#endif
#ifndef STOP_BTN_ACTIVE_LOW
#define STOP_BTN_ACTIVE_LOW 1  // โมดูลแบบ KY-004: ปล่อย = HIGH, กด = LOW
#endif
static const int      PIN_STOP_BTN        = STOP_BTN_PIN;
static const int      PIN_STATUS_LED      = 2;      // LED บนบอร์ด ESP32 DevKit
static const uint32_t ULTRA_PERIOD_MS     = 100;
static const uint32_t PUBLISH_INTERVAL_MS = 1000;   // ถ้าเปลือง quota NETPIE ปรับเป็น 2000-5000
static const uint32_t NODE_TIMEOUT_MS     = 3000;   // ไม่ได้ยิน node เกินนี้ = offline
static const uint32_t MQTT_RETRY_MS       = 5000;
static const char    *MQTT_HOST           = "mqtt.netpie.io";
static const uint16_t MQTT_PORT           = 8883;   // MQTT over TLS ของ NETPIE + ตรวจ cert (E5); 1883 = ไม่เข้ารหัส
static const char    *TOPIC_SHADOW        = "@shadow/data/update";
static const char    *TOPIC_BATCH         = "@shadow/batch/update";          // ส่งข้อมูลย้อนหลัง (E4)
static const char    *TOPIC_PRIVATE       = "@private/#";                    // คำตอบของ NETPIE ถึง device นี้
static const char    *TOPIC_BATCH_RESP    = "@private/shadow/batch/update";  // = ACK ของ batch (ขึ้นต้นด้วย)
static const char    *TOPIC_AI            = "@msg/ai";  // ผลจาก ai/posture_ai.py บน laptop (device อื่นใน Group เดียวกัน)
// ลิงก์ตรงกับ laptop ใน hotspot เดียวกัน (UDP) ไม่ต้องผ่าน cloud ไม่ต้องมี device NETPIE ของ laptop
static const uint16_t LOCAL_TX_PORT       = 4210;   // gateway broadcast ข้อมูลทั้งหมดทุก 1 s -> dashboard
static const uint16_t LOCAL_RX_PORT       = 4211;   // laptop ส่งผล AI {"bad":..,"p":..,"present":..} มาที่นี่
static const uint32_t AI_TIMEOUT_MS       = 5000;       // ไม่ได้ยิน AI เกินนี้ = ไม่เอาผล AI มาคิด
static const int      MAX_NODES           = 4;

// เงื่อนไขยกธง (ปรับได้ตามที่ทดลองจริง)
static const uint32_t PIR_HOLD_MS         = 30000;  // เห็นการเคลื่อนไหวล่าสุดภายใน 30 s = มีคนอยู่
static const float    PRESENT_CM          = 120.0f; // หรือ ultrasonic เจออะไรใกล้กว่านี้ = มีคนอยู่
static const float    TOO_CLOSE_CM        = 40.0f;  // ใกล้จอเกินนี้ = ไม่ดี
static const float    SLOUCH_PITCH_DEG    = 20.0f;  // ก้ม/เงยเกินนี้ (หลัง calibrate นั่งตรง = 0°) = ไม่ดี
static const uint32_t ALERT_AFTER_MS      = 5000;   // ต้องไม่ดีต่อเนื่องนานเท่านี้ก่อนยกธง (กันธงกระพริบ)
static const int      SERVO_DOWN_DEG      = 10;     // ธงลง (เลี่ยง 0/180 ที่ servo บางตัวครางชนสุด)
static const int      SERVO_UP_DEG        = 100;    // ธงขึ้น

// ---------------- ESP-NOW receive -> queue ----------------
struct RxItem {
  NodePacket pkt;
  uint8_t    mac[6];
  int8_t     rssi;
  uint32_t   rx_ms;
};
static QueueHandle_t     rxQueue;
static volatile uint32_t rxDropped = 0, rxBadLen = 0;
static volatile uint32_t ackedCmdId[MAX_NODES + 1] = {};  // E4: cmd_id ล่าสุดที่ node แต่ละตัวตอบ ACK แล้ว

// ACK ของคำสั่ง (E4): แค่จด cmd_id ไว้ estop::update เป็นคนดูว่าใครตอบแล้ว
static void onAck(const uint8_t *data) {
  CommandAck a;
  memcpy(&a, data, sizeof(a));
  if (a.version == CMD_VERSION && a.magic == ACK_MAGIC && a.node_id >= 1 && a.node_id <= MAX_NODES)
    ackedCmdId[a.node_id] = a.cmd_id;
}

// callback รันใน Wi-Fi task: แค่ copy ลง queue แล้วจบ ห้ามทำงานหนักหรือ print ในนี้
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  const uint8_t *mac = info->src_addr;
  int8_t rssi = info->rx_ctrl ? (int8_t)info->rx_ctrl->rssi : 0;
#else
void onRecv(const uint8_t *mac, const uint8_t *data, int len) {
  int8_t rssi = 0;
#endif
  if (len == (int)sizeof(CommandAck)) {
    onAck(data);
    return;
  }
  if (len != (int)sizeof(NodePacket)) {
    rxBadLen++;
    return;
  }
  RxItem item;
  memcpy(&item.pkt, data, sizeof(NodePacket));
  memcpy(item.mac, mac, 6);
  item.rssi  = rssi;
  item.rx_ms = millis();
  if (xQueueSend(rxQueue, &item, 0) != pdTRUE) rxDropped++;
}

// ---------------- Node state ----------------
struct NodeState {
  bool       seen;
  NodePacket last;
  uint32_t   last_rx_ms;
  uint32_t   received;
  uint32_t   lost;  // นับจากช่องว่างของ seq
  int8_t     rssi;
  uint8_t    mac[6];  // จำไว้ส่งคำสั่งกลับ (calibrate)
  bool       peer;    // เพิ่มเป็น ESP-NOW peer แล้ว
};
static NodeState nodes[MAX_NODES + 1];  // index = node_id (1..MAX_NODES)

static char nodeTag(uint8_t id) { return (char)('a' + id - 1); }

static float nodePdr(const NodeState &n) {
  uint32_t total = n.received + n.lost;
  return total ? 100.0f * n.received / total : 0.0f;
}

static bool addPeer(const uint8_t mac[6]) {
  if (esp_now_is_peer_exist(mac)) return true;
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, mac, 6);
  peer.channel = 0;  // 0 = channel ปัจจุบัน (ของ Wi-Fi ที่ต่ออยู่)
  peer.ifidx   = WIFI_IF_STA;
  peer.encrypt = false;
  return esp_now_add_peer(&peer) == ESP_OK;
}

void handlePacket(const RxItem &it) {
  const NodePacket &p = it.pkt;
  if (p.version != PACKET_VERSION || p.node_id < 1 || p.node_id > MAX_NODES) {
    Serial.printf("[RX] rejected packet (version=%u node=%u)\n", p.version, p.node_id);
    return;
  }
  NodeState &n = nodes[p.node_id];
  if (!n.peer || memcmp(n.mac, it.mac, 6) != 0) {  // node ใหม่ หรือเปลี่ยนบอร์ด -> จำ MAC ไว้ส่งคำสั่งกลับ
    memcpy(n.mac, it.mac, 6);
    n.peer = addPeer(it.mac);
  }
  if (n.seen) {
    if (p.seq == n.last.seq) return;  // ซ้ำ (retry) ไม่นับซ้ำ
    if (p.seq > n.last.seq) {
      n.lost += p.seq - n.last.seq - 1;
    } else {
      Serial.printf("[RX] node %c restarted (seq %lu -> %lu)\n", toupper(nodeTag(p.node_id)),
                    (unsigned long)n.last.seq, (unsigned long)p.seq);
    }
  }
  n.seen       = true;
  n.last       = p;
  n.last_rx_ms = it.rx_ms;
  n.rssi       = it.rssi;
  n.received++;

  if (p.seq % 5 == 0) {  // พิมพ์ ~1 บรรทัด/วินาที/โหนด พอให้เห็นในวิดีโอ
    if (p.node_id == NODE_B) {
      Serial.printf("[RX] node B seq=%lu pitch=%.1f roll=%.1f gyro=%.1f fsr1=%.0f%% fsr2=%.0f%% rssi=%d PDR=%.1f%%\n",
                    (unsigned long)p.seq, p.pitch_deg, p.roll_deg, p.gyro_mag_dps, p.fsr1, p.fsr2, it.rssi, nodePdr(n));
    } else {
      Serial.printf("[RX] node %c seq=%lu pitch=%.1f roll=%.1f gyro=%.1f light=%.0f%% rssi=%d PDR=%.1f%%\n",
                    toupper(nodeTag(p.node_id)), (unsigned long)p.seq, p.pitch_deg, p.roll_deg,
                    p.gyro_mag_dps, p.light_pct, it.rssi, nodePdr(n));
    }
  }
}

// ---------------- PIR (interrupt) ----------------
// ISR (ขอบขาขึ้น) แค่นับครั้ง + จดเวลา งานที่เหลือ (presence, publish) ทำใน loop = deferred processing (E2)
// ระดับสัญญาณปัจจุบันอ่านใน loop ด้วย (pollPir) ไม่พึ่ง ISR อย่างเดียว:
// ถ้าขอบใดหลุดไป (สายแกว่ง/สัญญาณเด้ง) ค่าจะไม่ค้างผิด
static const uint32_t    PIR_DEBOUNCE_MS = 50;
static volatile uint32_t pirLastMs   = 0;   // เวลาล่าสุดที่เห็น OUT = HIGH
static volatile uint32_t pirRiseMs   = 0;
static volatile uint32_t pirRises    = 0;   // นับครั้งที่ตรวจพบการเคลื่อนไหว
static bool              pirLevel    = false;

void IRAM_ATTR onPir() {
  uint32_t now = millis();
  if (pirRises == 0 || now - pirRiseMs >= PIR_DEBOUNCE_MS) {
    pirRises++;
    pirRiseMs = now;
  }
  pirLastMs = now;
}

void pollPir(uint32_t now) {
  pirLevel = digitalRead(PIN_PIR);
  if (pirLevel) pirLastMs = now;  // ค้าง HIGH (คนยังขยับอยู่) = ยังมีคน
}

bool motionRecent(uint32_t now) { return pirLevel || (pirLastMs != 0 && now - pirLastMs < PIR_HOLD_MS); }

// ---------------- Servo ธงเตือน (PWM 50 Hz จาก LEDC ไม่ต้องใช้ library) ----------------
// Arduino-ESP32 3.x เปลี่ยน API ของ LEDC: ใช้ "ขา" แทน "channel" และรวม setup+attach เป็น ledcAttach()
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
#define SERVO_LEDC_V3 1
#else
#define SERVO_LEDC_V3 0
#endif

namespace servo {
const int      CH = 0, FREQ_HZ = 50, RES_BITS = 16;
const uint32_t MIN_US = 500, MAX_US = 2400;  // SG90: 0° ~ 0.5 ms, 180° ~ 2.4 ms
const uint32_t HOLD_MS = 700;                // ส่งพัลส์ช่วงเดียวพอให้หมุนถึง แล้วหยุด = ไม่สั่น ไม่กินไฟ
int      angle = -1;
uint32_t movedMs = 0;
bool     driving = false;

void setDuty(uint32_t duty) {
#if SERVO_LEDC_V3
  ledcWrite(PIN_SERVO, duty);
#else
  ledcWrite(CH, duty);
#endif
}

void write(int deg) {
  if (deg == angle) return;
  angle = deg;
  uint32_t us = MIN_US + (uint32_t)deg * (MAX_US - MIN_US) / 180;
  setDuty(us * ((1u << RES_BITS) - 1) / 20000);
  movedMs = millis();
  driving = true;
}

void begin() {
#if SERVO_LEDC_V3
  ledcAttach(PIN_SERVO, FREQ_HZ, RES_BITS);
#else
  ledcSetup(CH, FREQ_HZ, RES_BITS);
  ledcAttachPin(PIN_SERVO, CH);
#endif
  write(SERVO_DOWN_DEG);
}

void idle() {
  if (driving && millis() - movedMs > HOLD_MS) {
    setDuty(0);
    driving = false;
  }
}
}  // namespace servo

// ---------------- ปุ่มหยุด (manual stop) + calibrate ทุก node ----------------
// โจทย์ข้อ 4.3: ชิ้นส่วนที่ขยับต้องหยุดได้อย่างปลอดภัย -> มีทั้ง manual stop (ปุ่มนี้) และ timeout (servo::HOLD_MS)
//   กดลง ตอนทำงานปกติ   : หยุดทันที ธงลงตำแหน่งปลอดภัยแล้วตัด PWM และไม่ยกธงอีกจนกว่าจะปลด
//   กดสั้น ตอนหยุดอยู่    : กลับมาทำงาน (เริ่มนับเวลา ALERT_AFTER_MS ใหม่)
//   กดค้าง 3 s           : ส่งคำสั่ง calibrate ไป node ทุกตัวทาง ESP-NOW ระหว่างนั้นยังหยุดอยู่
//                          ครบ CAL_PAUSE_MS แล้วกลับมาทำงานเอง (กดอีกครั้งระหว่างนั้น = ยกเลิก ไม่กลับมาเอง)
// ISR จดแค่เวลาขอบกด งานจริงทำใน loop (deferred processing) — servo ถูกสั่งจาก loop เท่านั้น
// ถึง loop จะค้างอยู่ (เช่นรอต่อ MQTT) ธงก็เริ่มขยับใหม่ไม่ได้ก่อนที่ปุ่มจะถูกอ่าน
// ---------------- เลือกข้อมูลที่ใช้ตัดสินท่านั่ง (selector) ----------------
// แต่ละแหล่งเปิด/ปิดได้จาก dashboard บน laptop (UDP {"use":mask}) ค่าเก็บใน NVS ไม่หายตอนรีบูต
// ทุกแหล่งยังคำนวณและส่งขึ้น dashboard/NETPIE เสมอ (gw_why) แค่แหล่งที่ปิดไม่ถูกนับตอนตัดสินยกธง
namespace rules {
enum Src : uint8_t {
  NECK  = 1 << 0,  // Node A: คอก้ม/เงยเกิน SLOUCH_PITCH_DEG
  DIST  = 1 << 1,  // HC-SR04: ใกล้จอเกิน TOO_CLOSE_CM
  AI    = 1 << 2,  // กล้องบน laptop: AI บอกว่าท่าไม่ดี
  SEAT  = 1 << 3,  // Node B FSR: น้ำหนักซ้าย/ขวาต่างจากตอน calibrate เกิน SEAT_LEAN_DELTA
  CHAIR = 1 << 4,  // Node B IMU: เก้าอี้เอน/โยกเกิน CHAIR_TILT_DEG
  DARK  = 1 << 5,  // Node A BH1750: แสงน้อยกว่า DARK_LUX
};
const uint8_t ALL = NECK | DIST | AI | SEAT | CHAIR | DARK;
const uint8_t DEFAULT_USE = NECK | DIST | AI;

const float SEAT_MIN_PCT    = 10.0f;  // FSR สองแผ่นรวมกันเกินนี้ = มีคนนั่ง (FSR อ่านได้ไม่ถึง 100% ก็ใช้ได้)
const float SEAT_LEAN_DELTA = 0.30f;  // สัดส่วนน้ำหนักฝั่ง FSR1 ต่างจากตอน calibrate เกินนี้ = นั่งเอียง
const float CHAIR_TILT_DEG  = 15.0f;
const float DARK_LUX        = 50.0f;

uint8_t use      = DEFAULT_USE;
float   seatBase = 0.5f;  // สัดส่วน FSR1/(FSR1+FSR2) ตอนนั่งตรง (ได้ตอน calibrate) ค่าเริ่มต้น = สมดุล
Preferences prefs;

const char *name(uint8_t bit) {
  switch (bit) {
    case NECK: return "คอก้ม"; case DIST: return "ใกล้จอ"; case AI: return "AI กล้อง";
    case SEAT: return "นั่งเอียง"; case CHAIR: return "เก้าอี้เอน/โยก"; case DARK: return "ที่มืด";
    default: return "?";
  }
}

void begin() {
  prefs.begin("parallax", false);
  use = prefs.getUChar("use", DEFAULT_USE) & ALL;
  Serial.printf("[RULES] posture decided by mask 0x%02X\n", use);
}

// คืน true ถ้าเปลี่ยนจริง
bool setUse(uint8_t m) {
  m &= ALL;
  if (m == use) return false;
  use = m;
  prefs.putUChar("use", use);
  Serial.printf("[RULES] mask -> 0x%02X\n", use);
  return true;
}

bool nodeFresh(const NodeState &n, uint32_t now) { return n.seen && now - n.last_rx_ms < NODE_TIMEOUT_MS; }

// FSR ของ Node B: คืน true ถ้ามีคนนั่ง พร้อมสัดส่วนน้ำหนักฝั่ง FSR1
bool seat(uint32_t now, float &ratio) {
  const NodeState &b = nodes[NODE_B];
  if (!nodeFresh(b, now) || !(b.last.flags & FLAG_FSR_OK)) return false;
  float total = b.last.fsr1 + b.last.fsr2;
  if (total < SEAT_MIN_PCT) return false;
  ratio = b.last.fsr1 / total;
  return true;
}

// ตอน calibrate จบ (นั่งตรงอยู่): จำสัดส่วนน้ำหนักซ้าย/ขวาไว้เป็นท่าอ้างอิง เพราะแผ่น FSR วางไม่สมมาตรเป๊ะ
void captureSeatBaseline(uint32_t now) {
  float r;
  if (seat(now, r)) {
    seatBase = r;
    Serial.printf("[RULES] seat baseline FSR1 share = %.2f\n", r);
  }
}
}  // namespace rules

namespace estop {
const uint32_t DEBOUNCE_MS  = 30;
const uint32_t HOLD_CAL_MS  = 3000;
const uint32_t CAL_PAUSE_MS = 5000;  // node วัดนิ่ง ~2 s (+ส่งข้อมูลกลับมา) ระหว่างนี้ไม่เอาท่ามาตัดสิน
// E4: ส่งคำสั่งแล้วรอ ACK ส่งซ้ำเฉพาะ node ที่ยังไม่ตอบ ทุก CMD_GAP_MS จนครบ CMD_MAX_TRIES (~2 s) แล้วรายงานว่าไม่ตอบ
const int      CMD_MAX_TRIES = 8;
const uint32_t CMD_GAP_MS    = 250;

volatile bool     edge   = false;
volatile uint32_t edgeMs = 0;
bool     stopped = false, calibrating = false;
bool     down = false, holdArmed = false, resumeOnRelease = false;
uint32_t changeMs = 0, pressMs = 0, calStartMs = 0, lastCmdMs = 0, cmdId = 0;
uint8_t  pendingMask = 0;  // bit (1 << node_id) = ยังรอ ACK จาก node นั้น
uint8_t  ackMask     = 0;  // node ที่ตอบ ACK คำสั่งล่าสุดแล้ว
int      cmdTries    = 0;
uint32_t presses = 0, cmdSent = 0, cmdFail = 0, cmdAcked = 0, cmdNoAck = 0;

void IRAM_ATTR onEdge() {
  edgeMs = millis();
  edge   = true;
}

bool readDown() { return digitalRead(PIN_STOP_BTN) == (STOP_BTN_ACTIVE_LOW ? LOW : HIGH); }

void begin() {
  pinMode(PIN_STOP_BTN, STOP_BTN_ACTIVE_LOW ? INPUT_PULLUP : INPUT_PULLDOWN);  // ยังไม่ต่อปุ่ม = ไม่กด
  attachInterrupt(digitalPinToInterrupt(PIN_STOP_BTN), onEdge, STOP_BTN_ACTIVE_LOW ? FALLING : RISING);
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, LOW);
}

void sendCalibrate() {
  GatewayCommand c = {CMD_VERSION, CMD_MAGIC, CMD_CALIBRATE, cmdId};
  for (int id = 1; id <= MAX_NODES; id++) {
    if (!(pendingMask & (1 << id))) continue;
    bool ok = esp_now_send(nodes[id].mac, (const uint8_t *)&c, sizeof(c)) == ESP_OK;
    ok ? cmdSent++ : cmdFail++;
    if (cmdTries == 1)  // พิมพ์รอบแรกรอบเดียว รอบส่งซ้ำดูจากบรรทัด ACK
      Serial.printf("[CAL] calibrate -> node %c %s\n", toupper(nodeTag(id)), ok ? "sent" : "SEND FAILED");
  }
}

void startCalibration(uint32_t now) {
  calibrating = true;
  calStartMs  = now;
  cmdId       = now | 1;  // ไม่ซ้ำกับครั้งก่อน และไม่เป็น 0 (ค่าเริ่มต้นของ node)
  cmdTries    = 0;
  ackMask     = 0;
  pendingMask = 0;
  for (int id = 1; id <= MAX_NODES; id++)
    if (nodes[id].peer) pendingMask |= 1 << id;
  lastCmdMs = now - CMD_GAP_MS;
  Serial.println("[CAL] button held 3 s -> calibrate all nodes (sit straight and keep still)");
  if (!pendingMask) Serial.println("[CAL] no node seen yet -> nothing to send");
}

// เช็ก ACK ที่ onRecv จดไว้ แล้วส่งซ้ำเฉพาะ node ที่ยังไม่ตอบ
void serviceCommand(uint32_t now) {
  for (int id = 1; id <= MAX_NODES; id++) {
    if ((pendingMask & (1 << id)) && ackedCmdId[id] == cmdId) {
      pendingMask &= ~(1 << id);
      ackMask |= 1 << id;
      cmdAcked++;
      Serial.printf("[CAL] node %c ACK (try %d, %lu ms)\n", toupper(nodeTag(id)), cmdTries,
                    (unsigned long)(now - calStartMs));
    }
  }
  if (!pendingMask || now - lastCmdMs < CMD_GAP_MS) return;
  if (cmdTries >= CMD_MAX_TRIES) {
    for (int id = 1; id <= MAX_NODES; id++)
      if (pendingMask & (1 << id)) {
        cmdNoAck++;
        Serial.printf("[CAL] node %c NO ACK after %d tries (offline? press BOOT on that node)\n",
                      toupper(nodeTag(id)), cmdTries);
      }
    pendingMask = 0;
    return;
  }
  lastCmdMs = now;
  cmdTries++;
  sendCalibrate();
}

void onPress(uint32_t now) {
  presses++;
  pressMs   = now;
  holdArmed = true;
  if (!stopped) {
    stopped         = true;
    resumeOnRelease = false;  // กดครั้งนี้ใช้หยุด ปล่อยแล้วยังหยุดอยู่
    servo::write(SERVO_DOWN_DEG);
    Serial.println("[STOP] stopped by button: flag down, servo off (press again to resume)");
  } else if (calibrating) {
    calibrating     = false;  // ยกเลิกการกลับมาทำงานเอง
    resumeOnRelease = false;
    Serial.println("[STOP] auto-resume cancelled, still stopped");
  } else {
    resumeOnRelease = true;
  }
}

void onRelease() {
  holdArmed = false;
  if (resumeOnRelease) {
    resumeOnRelease = false;
    stopped         = false;
    Serial.println("[STOP] resumed by button");
  }
}

// เรียกทุกรอบของ loop ก่อน updateAlert
void update(uint32_t now) {
  bool level = readDown();
  bool e = edge;
  edge = false;
  if (e && (int32_t)(edgeMs - changeMs) < (int32_t)DEBOUNCE_MS) e = false;  // เด้งตอนปล่อยปุ่ม ไม่ใช่การกดใหม่
  if (!down && (level || e) && now - changeMs >= DEBOUNCE_MS) {  // e: กดสั้นมากจน loop อ่านระดับไม่ทัน
    down     = true;
    changeMs = now;
    onPress(now);
  } else if (down && !level && now - changeMs >= DEBOUNCE_MS) {
    down     = false;
    changeMs = now;
    onRelease();
  }
  if (down && holdArmed && now - pressMs >= HOLD_CAL_MS) {
    holdArmed       = false;
    resumeOnRelease = false;
    startCalibration(now);
  }
  serviceCommand(now);
  if (calibrating && now - calStartMs >= CAL_PAUSE_MS) {
    calibrating = false;
    stopped     = false;
    Serial.println("[CAL] done -> resumed");
    rules::captureSeatBaseline(now);
  }
  bool led = calibrating ? (now / 250) % 2 : stopped;
  digitalWrite(PIN_STATUS_LED, led ? HIGH : LOW);
}
}  // namespace estop

// ---------------- Ultrasonic (median ของ 5 ค่าล่าสุด) ----------------
static float distBuf[5];
static int   distCount = 0, distIdx = 0;
static float    lastRawCm   = -1.0f;  // ค่าดิบล่าสุด (debug)
static uint32_t ultraOk     = 0, ultraFail = 0;  // นับต่อรอบ publish
static int      failStreak  = 0;

float readUltrasonicCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long us = pulseIn(PIN_ECHO, HIGH, 25000UL);  // timeout ~4 m
  if (us == 0) return -1.0f;
  return us / 58.0f;
}

void sampleUltrasonic() {
  float d = readUltrasonicCm();
  lastRawCm = d;
  if (d < 2.0f || d > 400.0f) {  // timeout หรือนอกช่วงที่ HC-SR04 วัดได้
    ultraFail++;
    // อ่านพลาดติดกัน ~1 วินาที -> ทิ้งค่าเก่า ไม่ให้ dashboard โชว์ค่าค้าง
    if (++failStreak >= 10) distCount = 0;
    return;
  }
  ultraOk++;
  failStreak = 0;
  distBuf[distIdx] = d;
  distIdx = (distIdx + 1) % 5;
  if (distCount < 5) distCount++;
}

float distanceMedianCm() {
  if (distCount == 0) return -1.0f;
  float t[5];
  memcpy(t, distBuf, sizeof(float) * distCount);
  for (int i = 1; i < distCount; i++) {  // insertion sort (มีแค่ 5 ค่า)
    float v = t[i];
    int j = i - 1;
    while (j >= 0 && t[j] > v) {
      t[j + 1] = t[j];
      j--;
    }
    t[j + 1] = v;
  }
  return t[distCount / 2];
}

// ---------------- ผลจาก AI (MQTT @msg/ai) ----------------
// payload เช่น {"bad":1,"p":0.873,"present":1}  (bad = AI ตัดสินว่าท่าไม่ดี, p = ความน่าจะเป็นที่ท่าไม่ดี)
struct AiState {
  bool     seen, bad, present;
  float    p;
  uint32_t rx_ms, count, badMsgs;
};
static AiState ai = {};

// หาเลขหลัง "key": ใน JSON แบบแบน ๆ (payload เล็ก ไม่ต้องใช้ library)
static bool jsonNum(const char *s, const char *key, double &out) {
  char pat[24];
  snprintf(pat, sizeof(pat), "\"%s\":", key);
  const char *q = strstr(s, pat);
  if (!q) return false;
  q += strlen(pat);
  while (*q == ' ') q++;
  char *end;
  double v = strtod(q, &end);
  if (end == q) return false;
  out = v;
  return true;
}
static bool jsonNum(const char *s, const char *key, float &out) {
  double v;
  if (!jsonNum(s, key, v)) return false;
  out = (float)v;
  return true;
}

bool handleAiMessage(const uint8_t *payload, unsigned int len, uint32_t now) {
  char buf[128];
  float bad, p, present = 1;
  if (len == 0 || len >= sizeof(buf)) return false;
  memcpy(buf, payload, len);
  buf[len] = 0;
  if (!jsonNum(buf, "bad", bad) || !jsonNum(buf, "p", p)) return false;
  jsonNum(buf, "present", present);
  ai.seen    = true;
  ai.bad     = bad >= 0.5f;
  ai.p       = constrain(p, 0.0f, 1.0f);
  ai.present = present >= 0.5f;
  ai.rx_ms   = now;
  ai.count++;
  return true;
}

bool aiFresh(uint32_t now) { return ai.seen && now - ai.rx_ms < AI_TIMEOUT_MS; }

// ---------------- ตัดสินใจยกธง ----------------
// รวมผลจากทุกแหล่ง (rules::Src) แต่นับเฉพาะแหล่งที่เปิดใน rules::use -> ข้อใดข้อหนึ่งนาน 5 s = ยกธง
struct Alert {
  bool     present, seated, tooClose, slouch, aiBad, seatLean, chairTilt, dark, bad, flagUp;
  uint8_t  why;  // แหล่งที่ตอนนี้บอกว่าไม่ดี (ทุกแหล่ง ไม่สนว่าเปิดหรือปิด) -> dashboard
  uint32_t badSinceMs;
};
static Alert alert = {};

void updateAlert(uint32_t now) {
  using namespace rules;
  float dist = distanceMedianCm();
  const NodeState &a = nodes[NODE_A], &b = nodes[NODE_B];
  bool aOnline = nodeFresh(a, now), bOnline = nodeFresh(b, now);
  bool aiOk = aiFresh(now);
  float share = 0.5f;
  alert.seated    = seat(now, share);
  alert.present   = motionRecent(now) || (dist > 0 && dist < PRESENT_CM) || (aiOk && ai.present) || alert.seated;
  alert.tooClose  = dist > 0 && dist < TOO_CLOSE_CM;
  alert.slouch    = aOnline && (a.last.flags & FLAG_IMU_OK) && fabsf(a.last.pitch_deg) > SLOUCH_PITCH_DEG;
  alert.aiBad     = aiOk && ai.present && ai.bad;
  alert.seatLean  = alert.seated && fabsf(share - seatBase) > SEAT_LEAN_DELTA;
  alert.chairTilt = bOnline && (b.last.flags & FLAG_IMU_OK) &&
                    (fabsf(b.last.pitch_deg) > CHAIR_TILT_DEG || fabsf(b.last.roll_deg) > CHAIR_TILT_DEG);
  alert.dark      = aOnline && (a.last.flags & FLAG_LIGHT_OK) && (a.last.flags & FLAG_LIGHT_LUX) &&
                    a.last.light_pct < DARK_LUX;
  alert.why = (alert.slouch ? NECK : 0) | (alert.tooClose ? DIST : 0) | (alert.aiBad ? AI : 0) |
              (alert.seatLean ? SEAT : 0) | (alert.chairTilt ? CHAIR : 0) | (alert.dark ? DARK : 0);
  // หยุดอยู่ = ไม่นับว่าไม่ดี ธงจึงลงค้าง และกลับมาทำงานแล้วต้องไม่ดีครบ ALERT_AFTER_MS ใหม่ก่อนยก
  bool bad = !estop::stopped && alert.present && (alert.why & use);
  if (bad && !alert.bad) alert.badSinceMs = now;
  alert.bad    = bad;
  alert.flagUp = bad && now - alert.badSinceMs >= ALERT_AFTER_MS;
  servo::write(alert.flagUp ? SERVO_UP_DEG : SERVO_DOWN_DEG);
}

// ---------------- แจ้งเตือน Discord (M6) ----------------
// loop แค่ตรวจเหตุการณ์แล้วใส่ข้อความลง queue (ไม่บล็อก) ส่วน task แยกเป็นคนส่ง HTTPS
// เพราะการต่อ TLS ใช้เวลา 1-2 s ถ้าทำใน loop ปุ่มหยุด / servo / ESP-NOW จะสะดุด
// กันข้อความรัว: ธงเตือนส่งไม่เกิน 1 ครั้งต่อนาที, สถานะปุ่มต้องนิ่ง 2 s, node ต้องเงียบ 15 s ก่อนแจ้งว่าหลุด
namespace notify {
const uint32_t FLAG_COOLDOWN_MS = 60000;
const uint32_t STOP_STABLE_MS   = 2000;
const uint32_t NODE_OFFLINE_MS  = 15000;  // node A calibrate แล้วลองซ้ำได้ถึง ~11 s ไม่นับว่าหลุด
const uint32_t NODE_ONLINE_MS   = 2000;
const int      QUEUE_LEN = 8, MAX_TRIES = 3;

struct Msg {
  char text[400];  // ข้อความไทย UTF-8 3 byte/ตัว
};
QueueHandle_t     queue = nullptr;
volatile uint32_t sent = 0, failed = 0, dropped = 0;

bool enabled() { return DISCORD_WEBHOOK_URL[0] != 0; }

bool post(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
bool post(const char *fmt, ...) {
  if (!queue) return false;
  Msg m;
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(m.text, sizeof(m.text), fmt, ap);
  va_end(ap);
  Serial.printf("[NOTIFY] %s\n", m.text);
  if (xQueueSend(queue, &m, 0) != pdTRUE) {  // queue เต็ม (เน็ตหลุดนาน) -> ทิ้ง ไม่รอ
    dropped++;
    return false;
  }
  return true;
}

// ข้อความเป็น JSON string: escape " \ และอักขระควบคุม
size_t jsonEscape(const char *in, char *out, size_t cap) {
  size_t n = 0;
  for (; *in && n + 7 < cap; in++) {
    unsigned char c = (unsigned char)*in;
    if (c == '"' || c == '\\') { out[n++] = '\\'; out[n++] = (char)c; }
    else if (c == '\n') { out[n++] = '\\'; out[n++] = 'n'; }
    else if (c < 0x20) n += snprintf(out + n, cap - n, "\\u%04x", c);
    else out[n++] = (char)c;
  }
  out[n] = 0;
  return n;
}

// สถานะที่ต้องนิ่งก่อนแจ้ง: คืน true ครั้งเดียวเมื่อค่าใหม่คงอยู่ครบ stableMs และต่างจากที่แจ้งไปล่าสุด
struct Watch {
  bool     reported, cur;
  uint32_t sinceMs;
};
bool settle(Watch &w, bool v, uint32_t now, uint32_t stableMs) {
  if (v != w.cur) {
    w.cur     = v;
    w.sinceMs = now;
  }
  if (w.cur != w.reported && now - w.sinceMs >= stableMs) {
    w.reported = w.cur;
    return true;
  }
  return false;
}

Watch    stopW = {}, nodeW[MAX_NODES + 1] = {};
bool     lastFlag = false, lastCal = false, flagMsgSent = false;
uint8_t  lastUse  = 0xFF;  // 0xFF = ยังไม่เคยเห็น (ไม่แจ้งตอนบูต)
uint32_t lastFlagMsgMs = 0;

static const char *nodeName(int id) {
  return id == NODE_A ? "Node A (คอ)" : id == NODE_B ? "Node B (เก้าอี้)" : "Node ?";
}

static void append(char *buf, size_t cap, size_t &n, const char *fmt, ...) __attribute__((format(printf, 4, 5)));
static void append(char *buf, size_t cap, size_t &n, const char *fmt, ...) {
  if (n >= cap) return;
  va_list ap;
  va_start(ap, fmt);
  int w = vsnprintf(buf + n, cap - n, fmt, ap);
  va_end(ap);
  if (w > 0) n = min(n + (size_t)w, cap - 1);
}

// เรียกใน loop หลัง updateAlert
void check(uint32_t now) {
  if (!queue) return;

  if (alert.flagUp && !lastFlag && (!flagMsgSent || now - lastFlagMsgMs >= FLAG_COOLDOWN_MS)) {
    char    why[256] = "";  // ภาษาไทย 3 byte/ตัว: เผื่อพอทุกสาเหตุพร้อมกัน ไม่ตัดกลางตัวอักษร
    size_t  n = 0;
    uint8_t w = alert.why & rules::use;  // บอกเฉพาะสาเหตุที่เปิดใช้อยู่
    const NodeState &b = nodes[NODE_B];
    if (w & rules::NECK)  append(why, sizeof(why), n, " ก้ม/เงย %.0f° (เกิน %.0f°)", nodes[NODE_A].last.pitch_deg, SLOUCH_PITCH_DEG);
    if (w & rules::DIST)  append(why, sizeof(why), n, " ใกล้จอ %.0f cm", distanceMedianCm());
    if (w & rules::AI)    append(why, sizeof(why), n, " AI จากกล้องบอกว่าท่าไม่ดี (p=%.2f)", ai.p);
    if (w & rules::SEAT)  append(why, sizeof(why), n, " นั่งเอียง (เบาะ %.0f%% / %.0f%%)", b.last.fsr1, b.last.fsr2);
    if (w & rules::CHAIR) append(why, sizeof(why), n, " เก้าอี้เอน %.0f°", fabsf(b.last.pitch_deg) > fabsf(b.last.roll_deg) ? b.last.pitch_deg : b.last.roll_deg);
    if (w & rules::DARK)  append(why, sizeof(why), n, " ที่มืด %.0f lx", nodes[NODE_A].last.light_pct);
    post("⚠️ นั่งผิดท่านานเกิน %lu วินาที ธงเตือนขึ้นแล้ว —%s", (unsigned long)(ALERT_AFTER_MS / 1000), why);
    flagMsgSent   = true;
    lastFlagMsgMs = now;
  }
  lastFlag = alert.flagUp;

  if (estop::calibrating && !lastCal) post("🎯 สั่ง calibrate ทุก node จากปุ่มที่ gateway (นั่งตรงนิ่ง ๆ 2 วินาที)");
  lastCal = estop::calibrating;

  if (rules::use != lastUse) {
    if (lastUse != 0xFF) {  // เปลี่ยนจาก dashboard (ไม่แจ้งค่าที่โหลดตอนบูต)
      char   list[200] = "";
      size_t n = 0;
      for (uint8_t bit = 1; bit & rules::ALL; bit <<= 1)
        if (rules::use & bit) append(list, sizeof(list), n, "%s%s", n ? ", " : "", rules::name(bit));
      post("⚙️ เปลี่ยนข้อมูลที่ใช้ตัดสินท่านั่งเป็น: %s", n ? list : "ไม่ใช้อะไรเลย (ธงจะไม่ขึ้น)");
    }
    lastUse = rules::use;
  }

  if (settle(stopW, estop::stopped, now, STOP_STABLE_MS))
    post(estop::stopped ? "⏸️ ระบบหยุดด้วยปุ่มที่ gateway — ธงจะไม่ขึ้นจนกว่าจะกดอีกครั้ง" : "▶️ ระบบกลับมาทำงานแล้ว");

  for (int id = 1; id <= MAX_NODES; id++) {
    const NodeState &n = nodes[id];
    if (!n.seen) continue;
    bool alive = now - n.last_rx_ms < NODE_OFFLINE_MS;
    if (settle(nodeW[id], alive, now, alive ? NODE_ONLINE_MS : 0)) {
      if (alive) post("✅ %s เชื่อมต่อแล้ว", nodeName(id));
      else post("🔌 %s ขาดการเชื่อมต่อ (ไม่ได้รับข้อมูลนาน %lu วินาที)", nodeName(id),
                (unsigned long)(NODE_OFFLINE_MS / 1000));
    }
  }
}

static const char *resetReasonText() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "เสียบไฟ";
    case ESP_RST_SW:       return "สั่งรีสตาร์ต";
    case ESP_RST_PANIC:    return "firmware crash";
    case ESP_RST_BROWNOUT: return "ไฟตก (brownout) — เช็กไฟ USB / servo";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "watchdog";
    default:               return "อื่น ๆ";
  }
}

#ifndef PIO_UNIT_TESTING
// root CA ของ discord.com: ใบ cert ออกโดย Google Trust Services (WE1 -> GTS Root R4) ใช้ได้ถึงปี 2036
// ใส่ R1 ไว้ด้วยเผื่อ Google สลับไปใช้ chain ของ R1 — ตรวจ cert จริง ไม่ใช้ setInsecure()
static const char *DISCORD_ROOT_CA = R"PEM(
-----BEGIN CERTIFICATE-----
MIICCTCCAY6gAwIBAgINAgPlwGjvYxqccpBQUjAKBggqhkjOPQQDAzBHMQswCQYD
VQQGEwJVUzEiMCAGA1UEChMZR29vZ2xlIFRydXN0IFNlcnZpY2VzIExMQzEUMBIG
A1UEAxMLR1RTIFJvb3QgUjQwHhcNMTYwNjIyMDAwMDAwWhcNMzYwNjIyMDAwMDAw
WjBHMQswCQYDVQQGEwJVUzEiMCAGA1UEChMZR29vZ2xlIFRydXN0IFNlcnZpY2Vz
IExMQzEUMBIGA1UEAxMLR1RTIFJvb3QgUjQwdjAQBgcqhkjOPQIBBgUrgQQAIgNi
AATzdHOnaItgrkO4NcWBMHtLSZ37wWHO5t5GvWvVYRg1rkDdc/eJkTBa6zzuhXyi
QHY7qca4R9gq55KRanPpsXI5nymfopjTX15YhmUPoYRlBtHci8nHc8iMai/lxKvR
HYqjQjBAMA4GA1UdDwEB/wQEAwIBhjAPBgNVHRMBAf8EBTADAQH/MB0GA1UdDgQW
BBSATNbrdP9JNqPV2Py1PsVq8JQdjDAKBggqhkjOPQQDAwNpADBmAjEA6ED/g94D
9J+uHXqnLrmvT/aDHQ4thQEd0dlq7A/Cr8deVl5c1RxYIigL9zC2L7F8AjEA8GE8
p/SgguMh1YQdc4acLa/KNJvxn7kjNuK8YAOdgLOaVsjh4rsUecrNIdSUtUlD
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIIFVzCCAz+gAwIBAgINAgPlk28xsBNJiGuiFzANBgkqhkiG9w0BAQwFADBHMQsw
CQYDVQQGEwJVUzEiMCAGA1UEChMZR29vZ2xlIFRydXN0IFNlcnZpY2VzIExMQzEU
MBIGA1UEAxMLR1RTIFJvb3QgUjEwHhcNMTYwNjIyMDAwMDAwWhcNMzYwNjIyMDAw
MDAwWjBHMQswCQYDVQQGEwJVUzEiMCAGA1UEChMZR29vZ2xlIFRydXN0IFNlcnZp
Y2VzIExMQzEUMBIGA1UEAxMLR1RTIFJvb3QgUjEwggIiMA0GCSqGSIb3DQEBAQUA
A4ICDwAwggIKAoICAQC2EQKLHuOhd5s73L+UPreVp0A8of2C+X0yBoJx9vaMf/vo
27xqLpeXo4xL+Sv2sfnOhB2x+cWX3u+58qPpvBKJXqeqUqv4IyfLpLGcY9vXmX7w
Cl7raKb0xlpHDU0QM+NOsROjyBhsS+z8CZDfnWQpJSMHobTSPS5g4M/SCYe7zUjw
TcLCeoiKu7rPWRnWr4+wB7CeMfGCwcDfLqZtbBkOtdh+JhpFAz2weaSUKK0Pfybl
qAj+lug8aJRT7oM6iCsVlgmy4HqMLnXWnOunVmSPlk9orj2XwoSPwLxAwAtcvfaH
szVsrBhQf4TgTM2S0yDpM7xSma8ytSmzJSq0SPly4cpk9+aCEI3oncKKiPo4Zor8
Y/kB+Xj9e1x3+naH+uzfsQ55lVe0vSbv1gHR6xYKu44LtcXFilWr06zqkUspzBmk
MiVOKvFlRNACzqrOSbTqn3yDsEB750Orp2yjj32JgfpMpf/VjsPOS+C12LOORc92
wO1AK/1TD7Cn1TsNsYqiA94xrcx36m97PtbfkSIS5r762DL8EGMUUXLeXdYWk70p
aDPvOmbsB4om3xPXV2V4J95eSRQAogB/mqghtqmxlbCluQ0WEdrHbEg8QOB+DVrN
VjzRlwW5y0vtOUucxD/SVRNuJLDWcfr0wbrM7Rv1/oFB2ACYPTrIrnqYNxgFlQID
AQABo0IwQDAOBgNVHQ8BAf8EBAMCAYYwDwYDVR0TAQH/BAUwAwEB/zAdBgNVHQ4E
FgQU5K8rJnEaK0gnhS9SZizv8IkTcT4wDQYJKoZIhvcNAQEMBQADggIBAJ+qQibb
C5u+/x6Wki4+omVKapi6Ist9wTrYggoGxval3sBOh2Z5ofmmWJyq+bXmYOfg6LEe
QkEzCzc9zolwFcq1JKjPa7XSQCGYzyI0zzvFIoTgxQ6KfF2I5DUkzps+GlQebtuy
h6f88/qBVRRiClmpIgUxPoLW7ttXNLwzldMXG+gnoot7TiYaelpkttGsN/H9oPM4
7HLwEXWdyzRSjeZ2axfG34arJ45JK3VmgRAhpuo+9K4l/3wV3s6MJT/KYnAK9y8J
ZgfIPxz88NtFMN9iiMG1D53Dn0reWVlHxYciNuaCp+0KueIHoI17eko8cdLiA6Ef
MgfdG+RCzgwARWGAtQsgWSl4vflVy2PFPEz0tv/bal8xa5meLMFrUKTX5hgUvYU/
Z6tGn6D/Qqc6f1zLXbBwHSs09dR2CQzreExZBfMzQsNhFRAbd03OIozUhfJFfbdT
6u9AWpQKXCBfTkBdYiJ23//OYb2MI3jSNwLgjt7RETeJ9r/tSQdirpLsQBqvFAnZ
0E6yove+7u7Y/9waLd64NnHi/Hm3lCXRSHNboTXns5lndcEZOitHTtNCjv0xyBZm
2tIMPNuzjsmhDYAPexZ3FL//2wmUspO8IFgV6dtxQ/PeEMMA3KgqlbbC1j+Qa3bb
bP6MvPJwNQzcmRk13NfIRmPVNnGuV/u3gm3c
-----END CERTIFICATE-----
)PEM";

static int httpPost(const char *json) {
  WiFiClientSecure tls;
  tls.setCACert(DISCORD_ROOT_CA);
  HTTPClient http;
  http.setTimeout(8000);
  if (!http.begin(tls, DISCORD_WEBHOOK_URL)) return -1;
  http.addHeader("Content-Type", "application/json");
  int code = http.POST((uint8_t *)json, strlen(json));
  http.end();
  return code;
}

// task ของการแจ้งเตือน: priority ต่ำ อยู่ core 0 (loop อยู่ core 1) รอข้อความจาก queue แล้วส่งทีละอัน
static void task(void *) {
  Msg  m;
  char esc[sizeof(m.text) * 2], json[sizeof(esc) + 24];
  for (;;) {
    if (xQueueReceive(queue, &m, portMAX_DELAY) != pdTRUE) continue;
    jsonEscape(m.text, esc, sizeof(esc));
    snprintf(json, sizeof(json), "{\"content\":\"%s\"}", esc);
    for (int i = 1; i <= MAX_TRIES; i++) {
      while (WiFi.status() != WL_CONNECTED) vTaskDelay(pdMS_TO_TICKS(1000));  // เน็ตหลุด: รอ ไม่ทิ้งข้อความ
      int code = httpPost(json);
      if (code >= 200 && code < 300) {
        sent++;
        Serial.printf("[NOTIFY] Discord OK (HTTP %d, sent=%lu)\n", code, (unsigned long)sent);
        break;
      }
      Serial.printf("[NOTIFY] Discord HTTP %d (try %d/%d)\n", code, i, MAX_TRIES);
      if (i == MAX_TRIES) failed++;
      else vTaskDelay(pdMS_TO_TICKS(code == 429 ? 5000 : 2000));  // 429 = ส่งถี่เกิน รอนานขึ้น
    }
  }
}
#endif

void begin() {
  if (!enabled()) {
    Serial.println("[NOTIFY] DISCORD_WEBHOOK_URL not set in secrets.h -> Discord notifications off");
    return;
  }
  queue = xQueueCreate(QUEUE_LEN, sizeof(Msg));
#ifndef PIO_UNIT_TESTING
  xTaskCreatePinnedToCore(task, "notify", 10240, nullptr, 1, nullptr, 0);
#endif
  post("🟢 ParallaxSense gateway เริ่มทำงาน (สาเหตุที่บูต: %s)", resetReasonText());
}
}  // namespace notify

// ---------------- Wi-Fi + MQTT ----------------
// E5: MQTT over TLS + ตรวจ cert ของ NETPIE ด้วย root CA ที่ฝังไว้ (include/netpie_ca.h) + Client ID/Token/Secret
#ifndef PIO_UNIT_TESTING
WiFiClientSecure net;
#else
WiFiClient net;  // unit test บนคอมไม่มี TLS
#endif
PubSubClient mqtt(net);
static uint32_t publishCount = 0;

namespace backlog {
void onResponse(const uint8_t *payload, unsigned int len);
}

// รันใน mqtt.loop() (context ของ loop ไม่ใช่ ISR) งานเบา ๆ: parse แล้วเก็บค่า
void onMqttMessage(char *topic, uint8_t *payload, unsigned int len) {
  if (strcmp(topic, TOPIC_AI) == 0 && !handleAiMessage(payload, len, millis())) ai.badMsgs++;
  else if (strncmp(topic, TOPIC_BATCH_RESP, strlen(TOPIC_BATCH_RESP)) == 0) backlog::onResponse(payload, len);
}

void printMacForNode() {
  uint8_t m[6];
  WiFi.macAddress(m);
  Serial.printf("[GW] MAC = %s\n", WiFi.macAddress().c_str());
  Serial.printf("[GW] copy to include/secrets.h -> #define GATEWAY_MAC {0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X}\n",
                m[0], m[1], m[2], m[3], m[4], m[5]);
}

void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // ปิด modem sleep ไม่งั้นรับ ESP-NOW ตกหล่น
  WiFi.setAutoReconnect(true);
  printMacForNode();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.printf("[WiFi] connecting to \"%s\"", WIFI_SSID);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) {
    delay(300);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\n[WiFi] OK ip=%s channel=%ld rssi=%ld\n", WiFi.localIP().toString().c_str(),
                  (long)WiFi.channel(), (long)WiFi.RSSI());
  } else {
    Serial.println("\n[WiFi] not connected yet (will keep retrying in background)");
  }
}

void ensureMqtt() {
  static uint32_t lastTry = 0;
  if (WiFi.status() != WL_CONNECTED || mqtt.connected()) return;
  if (lastTry != 0 && millis() - lastTry < MQTT_RETRY_MS) return;
  lastTry = millis();
  Serial.print("[MQTT] connecting to NETPIE ... ");
  if (mqtt.connect(NETPIE_CLIENT_ID, NETPIE_TOKEN, NETPIE_SECRET)) {
    Serial.println("OK");
    bool sub = mqtt.subscribe(TOPIC_AI);  // ต้อง subscribe ใหม่ทุกครั้งที่ต่อใหม่
    Serial.printf("[MQTT] subscribe %s %s\n", TOPIC_AI, sub ? "OK" : "FAILED");
    sub = mqtt.subscribe(TOPIC_PRIVATE);  // ACK ของข้อมูลย้อนหลัง (E4)
    Serial.printf("[MQTT] subscribe %s %s\n", TOPIC_PRIVATE, sub ? "OK" : "FAILED");
  } else {
    // -4 timeout, 4 bad credentials, 5 unauthorized: เช็ก Client ID / Token / Secret
    Serial.printf("FAIL rc=%d\n", mqtt.state());
  }
}

// ต่อท้าย JSON อย่างปลอดภัย ไม่ล้น buffer
struct JsonBuf {
  char   s[768];
  size_t n = 0;
  bool   first = true;
  void raw(const char *t) {
    int w = snprintf(s + n, sizeof(s) - n, "%s", t);
    if (w > 0) n += min((size_t)w, sizeof(s) - n - 1);
  }
  void num(const char *key, float v, int decimals = 1) {
    int w = snprintf(s + n, sizeof(s) - n, "%s\"%s\":%.*f", first ? "" : ",", key, decimals, v);
    if (w > 0) n += min((size_t)w, sizeof(s) - n - 1);
    first = false;
  }
};

// ---------------- ลิงก์ตรงกับ laptop (UDP ใน hotspot เดียวกัน) ----------------
// ส่ง: JSON ชุดเดียวกับ shadow ทุก 1 s แบบ broadcast ไปทั้งวง และแบบ unicast ถึง laptop ที่เคยคุยด้วย
//      (hotspot มือถือหลายรุ่นบล็อก broadcast เช่น Samsung -> laptop ส่ง {"hello":1} ไล่หาทุก IP ในวงแทน)
// รับ: ผล AI จาก laptop รูปแบบเดียวกับ @msg/ai -> handleAiMessage เดิม (closed loop M4 ไม่ต้องผ่าน cloud)
//      ข้อความใดก็ตามจาก laptop = จำ IP ไว้ส่งข้อมูลกลับ
// ข้อจำกัด: ใครอยู่ใน hotspot เดียวกันก็ส่งผล AI เข้ามาได้ (ทำได้แค่ยก/ลดธง) ใช้กับ hotspot ของตัวเอง
namespace local {
const uint32_t PEER_TIMEOUT_MS = 15000;  // laptop เงียบเกินนี้ = เลิกส่ง unicast
WiFiUDP   udp;
bool      started = false;
uint32_t  sent = 0, rxOk = 0, rxBad = 0, hellos = 0, cfgMsgs = 0;
IPAddress peer;
uint32_t  peerMs = 0;
bool      hasPeer = false;

void begin() {
  started = udp.begin(LOCAL_RX_PORT);
  Serial.printf("[LAN] UDP %s: broadcast data -> port %u, AI results <- port %u\n", started ? "ready" : "FAILED",
                LOCAL_TX_PORT, LOCAL_RX_PORT);
}

// json = {"data":{...}} -> ส่ง {"app":"parallaxsense","netpie":0/1,"data":{...}}
void broadcast(const char *json, bool netpieUp) {
  if (!started || WiFi.status() != WL_CONNECTED || json[0] != '{') return;
  char pkt[sizeof(JsonBuf::s) + 48];
  int n = snprintf(pkt, sizeof(pkt), "{\"app\":\"parallaxsense\",\"netpie\":%d,%s", netpieUp ? 1 : 0, json + 1);
  if (n <= 0 || n >= (int)sizeof(pkt)) return;
  if (udp.beginPacket(WiFi.broadcastIP(), LOCAL_TX_PORT) && udp.write((const uint8_t *)pkt, n) == (size_t)n &&
      udp.endPacket())
    sent++;
  if (hasPeer && millis() - peerMs < PEER_TIMEOUT_MS && udp.beginPacket(peer, LOCAL_TX_PORT)) {
    udp.write((const uint8_t *)pkt, n);
    udp.endPacket();
  }
}

void poll(uint32_t now) {
  if (!started) return;
  for (int i = 0; i < 4; i++) {  // อ่านค้างไม่เกิน 4 ข้อความต่อรอบ loop
    int len = udp.parsePacket();
    if (len <= 0) return;
    IPAddress from = udp.remoteIP();
    if (!hasPeer || !(from == peer)) Serial.printf("[LAN] laptop at %s\n", from.toString().c_str());
    peer    = from;
    peerMs  = now;
    hasPeer = true;
    char buf[128];
    int  n = udp.read(buf, sizeof(buf) - 1);
    bool whole = n > 0 && n == len;
    if (whole) buf[n] = 0;
    float use;
    if (whole && strstr(buf, "\"hello\"")) hellos++;  // laptop ไล่หา gateway
    else if (whole && strstr(buf, "\"use\"") && jsonNum(buf, "use", use) && use >= 0 && use <= rules::ALL) {
      rules::setUse((uint8_t)use);  // selector จาก dashboard
      cfgMsgs++;
    }
    else if (whole && handleAiMessage((const uint8_t *)buf, (unsigned int)n, now)) rxOk++;
    else rxBad++;
  }
}
}  // namespace local

// ---------------- Snapshot: สถานะทั้งระบบ ณ เวลาหนึ่ง ----------------
// ใช้ทั้งส่งสด (publishShadow) และเก็บพักไว้ส่งย้อนหลังตอน NETPIE หลุด (backlog) จึงเก็บเป็นตัวเลข ไม่ใช่ข้อความ
struct NodeSnap {
  bool     seen, online;
  uint8_t  flags;
  int8_t   rssi;
  uint32_t seq;
  float    pdr, pitch, roll, gyro, light, fsr1, fsr2;
};
struct Snapshot {
  uint32_t t_ms;
  float    dist;  // <= 0 = ไม่มีค่า
  uint32_t uptime_s;
  bool     motion, present, flag, stop, cal;
  uint8_t  use, why;
  int8_t   ai;  // -1 = ไม่เคยได้ยิน AI, 0 = เงียบเกินกำหนด, 1 = ใช้ได้
  bool     aiBad;
  float    aiP;
  NodeSnap n[MAX_NODES];  // index = node_id - 1
};

void capture(Snapshot &s, uint32_t now) {
  s.t_ms     = now;
  s.dist     = distanceMedianCm();
  s.uptime_s = now / 1000;
  s.motion   = motionRecent(now);
  s.present  = alert.present;
  s.flag     = alert.flagUp;
  s.stop     = estop::stopped;
  s.cal      = estop::calibrating;
  s.use      = rules::use;
  s.why      = alert.why;
  s.ai       = !ai.seen ? -1 : (aiFresh(now) ? 1 : 0);
  s.aiBad    = ai.bad;
  s.aiP      = ai.p;
  for (int id = 1; id <= MAX_NODES; id++) {
    const NodeState &n = nodes[id];
    NodeSnap        &o = s.n[id - 1];
    o.seen   = n.seen;
    o.online = n.seen && now - n.last_rx_ms < NODE_TIMEOUT_MS;
    o.flags  = n.last.flags;
    o.rssi   = n.rssi;
    o.seq    = n.last.seq;
    o.pdr    = nodePdr(n);
    o.pitch  = n.last.pitch_deg;
    o.roll   = n.last.roll_deg;
    o.gyro   = n.last.gyro_mag_dps;
    o.light  = n.last.light_pct;
    o.fsr1   = n.last.fsr1;
    o.fsr2   = n.last.fsr2;
  }
}

// เขียนเฉพาะ {...} ของ data (ไม่มีคำว่า "data" ครอบ)
void writeData(JsonBuf &j, const Snapshot &s) {
  j.raw("{");
  if (s.dist > 0) j.num("gw_dist_cm", s.dist);
  j.num("gw_uptime_s", s.uptime_s, 0);
  j.num("gw_motion", s.motion, 0);
  j.num("gw_present", s.present, 0);
  j.num("gw_flag", s.flag, 0);
  j.num("gw_stop", s.stop, 0);
  j.num("gw_cal", s.cal, 0);
  j.num("gw_use", s.use, 0);  // bitmask แหล่งที่ใช้ตัดสิน (rules::Src)
  j.num("gw_why", s.why, 0);  // bitmask แหล่งที่ตอนนี้บอกว่าไม่ดี
  if (s.ai >= 0) {
    j.num("ai_online", s.ai, 0);
    if (s.ai) j.num("ai_bad", s.aiBad, 0);
    if (s.ai) j.num("ai_p", s.aiP, 2);
  }
  for (int id = 1; id <= MAX_NODES; id++) {
    const NodeSnap &n = s.n[id - 1];
    if (!n.seen) continue;
    char key[24];
    char t = nodeTag(id);
    snprintf(key, sizeof(key), "%c_online", t); j.num(key, n.online, 0);
    snprintf(key, sizeof(key), "%c_seq", t);    j.num(key, (float)n.seq, 0);
    snprintf(key, sizeof(key), "%c_pdr", t);    j.num(key, n.pdr);
    snprintf(key, sizeof(key), "%c_rssi", t);   j.num(key, n.rssi, 0);
    if (!n.online) continue;  // offline แล้วไม่ส่งค่าเก่าซ้ำ ให้ dashboard เห็นว่าหลุด
    if (n.flags & FLAG_IMU_OK) {
      snprintf(key, sizeof(key), "%c_pitch", t); j.num(key, n.pitch);
      snprintf(key, sizeof(key), "%c_roll", t);  j.num(key, n.roll);
      snprintf(key, sizeof(key), "%c_gyro", t);  j.num(key, n.gyro);
    }
    if (n.flags & FLAG_LIGHT_OK) {
      snprintf(key, sizeof(key), (n.flags & FLAG_LIGHT_LUX) ? "%c_lux" : "%c_light", t);
      j.num(key, n.light, 0);
    }
    if (n.flags & FLAG_FSR_OK) {
      snprintf(key, sizeof(key), "%c_fsr1", t);  j.num(key, n.fsr1);
      snprintf(key, sizeof(key), "%c_fsr2", t);  j.num(key, n.fsr2);
    }
  }
}

// ---------------- Store-and-forward ขึ้น NETPIE (E4) ----------------
// MQTT หลุด / publish ไม่ผ่าน -> จด Snapshot ลง ring buffer ทุก SAMPLE_MS (RAM, 120 ช่อง = ย้อนหลัง 10 นาที)
// ต่อกลับได้ -> ส่งทีละชุดผ่าน @shadow/batch/update พร้อม "ts" = เวลาที่เกิดจริง (ms ย้อนจากตอนนี้ ค่าติดลบ)
//   NETPIE เก็บลง feed ตามเวลาจริง (กราฟย้อนหลังไม่มีช่องโหว่) และค่าเก่าไม่ทับค่าปัจจุบันใน shadow
// ACK: ลบออกจาก buffer ก็ต่อเมื่อ NETPIE ตอบที่ @private/shadow/batch/update/response แล้วเท่านั้น
//   ไม่ตอบใน ACK_TIMEOUT_MS -> ส่งชุดเดิมซ้ำ | หลุดอีกระหว่างส่ง -> ข้อมูลยังอยู่ ส่งใหม่ตอนต่อได้
// buffer เต็ม -> ทับตัวเก่าสุด (เก็บช่วงล่าสุดไว้) | ไฟดับ/รีบูต = ข้อมูลใน RAM หาย (ข้อจำกัด)
namespace backlog {
const int      SLOTS          = 120;
const uint32_t SAMPLE_MS      = 5000;
const int      BATCH_MAX      = 8;
const uint32_t ACK_TIMEOUT_MS = 5000;
const uint32_t SEND_GAP_MS    = 300;  // เว้นระหว่างชุด ไม่ให้ loop สะดุดและไม่ยิง NETPIE รัว

Snapshot ring[SLOTS];
int      head = 0, count = 0;  // head = ตัวเก่าสุด
int      inflight = 0;         // จำนวนตัวแรกของ ring ที่ส่งไปแล้วรอ ACK
bool     waiting = false, recordedAny = false;
uint32_t sentMs = 0, lastSendMs = 0, lastRecordMs = 0;
uint32_t recorded = 0, overwritten = 0, flushed = 0, timeouts = 0, batches = 0;
char     batchBuf[4096];

void record(const Snapshot &s) {
  if (recordedAny && s.t_ms - lastRecordMs < SAMPLE_MS) return;
  recordedAny  = true;
  lastRecordMs = s.t_ms;
  recorded++;
  if (count == SLOTS) {  // เต็ม: ทิ้งตัวเก่าสุด
    head = (head + 1) % SLOTS;
    count--;
    overwritten++;
    if (inflight > 0) inflight--;  // ตัวที่ทิ้งเป็นตัวที่ส่งไปแล้ว
  }
  ring[(head + count) % SLOTS] = s;
  count++;
  if (count == 1 || count % 12 == 0)
    Serial.printf("[SAF] NETPIE offline -> stored %d record(s) for later (max %d)\n", count, SLOTS);
}

// คำตอบจาก NETPIE ของ batch ล่าสุด = ACK  เช่น {"deviceid":"...","total":4,"mints":...,"maxts":...}
// total = จำนวนที่ NETPIE บันทึกจริง | ไม่พิมพ์ payload ทั้งก้อนเพราะมี deviceid (= Client ID)
void onResponse(const uint8_t *payload, unsigned int len) {
  if (!waiting) return;
  char  buf[256];
  unsigned int n = min(len, (unsigned int)sizeof(buf) - 1);
  memcpy(buf, payload, n);
  buf[n] = 0;
  double total = -1, mints = 0, maxts = 0;  // mints/maxts เป็น ms ยาว 13 หลัก float เก็บไม่พอ
  jsonNum(buf, "total", total);
  if (total >= 0 && (int)total != inflight) {  // NETPIE รับไม่ครบ -> ส่งชุดเดิมใหม่
    waiting = false;
    Serial.printf("[SAF] NETPIE stored %d of %d -> resend\n", (int)total, inflight);
    return;
  }
  waiting = false;
  head    = (head + inflight) % SLOTS;
  count  -= inflight;
  flushed += inflight;
  bool span = jsonNum(buf, "mints", mints) && jsonNum(buf, "maxts", maxts);
  Serial.printf("[SAF] NETPIE ACK: %d record(s) stored (span %.0f s), %d left\n", inflight,
                span ? (maxts - mints) / 1000.0 : 0.0, count);
  inflight = 0;
}

void service(uint32_t now, bool connected) {
  if (!connected) {
    waiting  = false;  // ACK ไม่มาแล้ว ข้อมูลยังอยู่ครบ ส่งใหม่ตอนต่อได้
    inflight = 0;
    return;
  }
  if (waiting) {
    if (now - sentMs < ACK_TIMEOUT_MS) return;
    waiting = false;
    timeouts++;
    Serial.printf("[SAF] no ACK in %lu ms -> resend\n", (unsigned long)ACK_TIMEOUT_MS);
  }
  if (!count || now - lastSendMs < SEND_GAP_MS) return;
  lastSendMs = now;

  size_t n = snprintf(batchBuf, sizeof(batchBuf), "{\"batch\":[");
  int    k = 0;
  for (; k < count && k < BATCH_MAX; k++) {
    const Snapshot &s = ring[(head + k) % SLOTS];
    JsonBuf j;
    writeData(j, s);
    j.raw("}");
    int32_t ago = (int32_t)(now - s.t_ms);
    char    tail[32];
    int     tl = snprintf(tail, sizeof(tail), ",\"ts\":%ld}", (long)-ago);
    if (n + 9 + j.n + tl + 20 >= sizeof(batchBuf)) break;  // ชุดนี้เต็มแล้ว
    n += snprintf(batchBuf + n, sizeof(batchBuf) - n, "%s{\"data\":%s%s", k ? "," : "", j.s, tail);
  }
  if (!k) return;
  n += snprintf(batchBuf + n, sizeof(batchBuf) - n, "],\"merged\":true}");
  if (!mqtt.publish(TOPIC_BATCH, batchBuf)) {
    Serial.println("[SAF] batch publish FAILED -> retry");
    return;
  }
  batches++;
  waiting  = true;
  inflight = k;
  sentMs   = now;
  Serial.printf("[SAF] sent %d stored record(s) (oldest %lu s ago, %d waiting) -> wait ACK\n", k,
                (unsigned long)((now - ring[head].t_ms) / 1000), count);
}
}  // namespace backlog

void publishShadow() {
  uint32_t now = millis();
  Snapshot snap;
  capture(snap, now);
  JsonBuf j;
  j.raw("{\"data\":");
  writeData(j, snap);
  // จำนวนข้อมูลค้างรอส่งย้อนหลัง: ส่งเฉพาะตอนมี + ส่ง 0 อีกครั้งเดียวหลังส่งหมด
  // (shadow ของ NETPIE เก็บ field ล่าสุดไว้ตลอด ถ้าเลิกส่งเฉย ๆ dashboard จะค้างที่ตัวเลขเก่า)
  static bool backlogShown = false;
  if (backlog::count || backlogShown) j.num("gw_backlog", backlog::count, 0);
  backlogShown = backlog::count > 0;
  j.raw("}}");
  float dist = snap.dist;

  Serial.printf("[US] raw=%.1fcm median=%.1fcm ok=%lu fail=%lu | PIR=%d motions=%lu | present=%d close=%d slouch=%d ai=%s flag=%s%s\n",
                lastRawCm, dist, (unsigned long)ultraOk, (unsigned long)ultraFail, (int)pirLevel,
                (unsigned long)pirRises, alert.present, alert.tooClose, alert.slouch,
                !aiFresh(millis()) ? "off" : (ai.bad ? "BAD" : "ok"), alert.flagUp ? "UP" : "down",
                estop::calibrating ? " [CALIBRATING]" : (estop::stopped ? " [STOPPED]" : ""));
  ultraOk = ultraFail = 0;

  local::broadcast(j.s, mqtt.connected());  // dashboard บน laptop ได้ข้อมูลแม้ NETPIE หลุด
  if (!mqtt.connected()) {
    Serial.printf("[GW] dist=%.1fcm | MQTT offline (stored for later: %d)\n", dist, backlog::count);
    backlog::record(snap);
    return;
  }
  bool ok = mqtt.publish(TOPIC_SHADOW, j.s);
  if (ok) publishCount++;
  else backlog::record(snap);
  Serial.printf("[MQTT] %s #%lu %s\n", ok ? "published" : "PUBLISH FAILED", (unsigned long)publishCount, j.s);
}

// ---------------- OTA: อัปเดต firmware ผ่าน Wi-Fi (E6) ----------------
// pio run -e gateway_ota -t upload  (รหัสอ่านจาก OTA_PASSWORD ใน secrets.h ผ่าน tools/ota_auth.py)
// เริ่มเมื่อ Wi-Fi ต่อได้ครั้งแรก (ไม่ต้องรอใน setup) | ระหว่างอัปเดต loop หยุด -> เอาธงลงและตัด servo ก่อน
namespace ota {
bool started = false;

void handle() {
#ifndef PIO_UNIT_TESTING
  if (!OTA_PASSWORD[0]) return;
  if (!started) {
    if (WiFi.status() != WL_CONNECTED) return;
    ArduinoOTA.setHostname("parallaxsense-gw");  // -> parallaxsense-gw.local
    ArduinoOTA.setPassword(OTA_PASSWORD);
    ArduinoOTA.onStart([]() {
      Serial.println("[OTA] update start: flag down, servo off");
      servo::write(SERVO_DOWN_DEG);
      delay(servo::HOLD_MS);
      servo::setDuty(0);
    });
    ArduinoOTA.onProgress([](unsigned int done, unsigned int total) {
      static unsigned int lastPct = 101;
      unsigned int pct = total ? done * 100 / total : 0;
      if (pct / 10 != lastPct / 10) Serial.printf("[OTA] %u%%\n", pct);
      lastPct = pct;
    });
    ArduinoOTA.onEnd([]() { Serial.println("[OTA] done -> reboot"); });
    ArduinoOTA.onError([](ota_error_t e) { Serial.printf("[OTA] error %u (1=auth 2=begin 3=connect 4=receive 5=end)\n", (unsigned)e); });
    ArduinoOTA.begin();
    started = true;
    Serial.printf("[OTA] ready: parallaxsense-gw.local / %s (password protected)\n", WiFi.localIP().toString().c_str());
  }
  ArduinoOTA.handle();
#endif
}
}  // namespace ota

// ---------------- Main ----------------
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== ParallaxSense Gateway ===");

  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_PIR, INPUT_PULLDOWN);  // ยังไม่ต่อ PIR -> อ่านได้ LOW ไม่ลอย
  attachInterrupt(digitalPinToInterrupt(PIN_PIR), onPir, RISING);
  servo::begin();
  estop::begin();
  rules::begin();
  Serial.printf("[STOP] button on GPIO%d: press = stop, press again = resume, hold 3 s = calibrate nodes\n",
                PIN_STOP_BTN);

  rxQueue = xQueueCreate(32, sizeof(RxItem));
  notify::begin();  // ข้อความบูตเข้าคิวไว้ก่อน task จะส่งเมื่อ Wi-Fi ต่อได้
  connectWiFi();
  local::begin();

  if (esp_now_init() != ESP_OK) {
    Serial.println("[NOW] init failed -> restart");
    delay(1000);
    ESP.restart();
  }
  esp_now_register_recv_cb(onRecv);
  Serial.println("[NOW] ready, waiting for nodes ...");

#ifndef PIO_UNIT_TESTING
  net.setCACert(NETPIE_ROOT_CA);
#endif
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMqttMessage);
  mqtt.setBufferSize(sizeof(backlog::batchBuf) + 256);  // batch ข้อมูลย้อนหลัง (E4) + header/topic
  mqtt.setSocketTimeout(5);
}

void loop() {
  static uint32_t lastUltraMs = 0, lastPublishMs = 0;

  RxItem it;
  while (xQueueReceive(rxQueue, &it, 0) == pdTRUE) handlePacket(it);

  uint32_t now = millis();
  estop::update(now);  // ก่อน updateAlert: กดหยุดแล้วรอบนี้ต้องไม่ยกธง
  local::poll(now);    // ผล AI จาก laptop (UDP) เข้ามาก่อนตัดสินธงรอบนี้
  if (now - lastUltraMs >= ULTRA_PERIOD_MS) {
    lastUltraMs = now;
    sampleUltrasonic();
    pollPir(now);
    updateAlert(now);
  }
  notify::check(now);
  servo::idle();

  ensureMqtt();
  mqtt.loop();
  backlog::service(now, mqtt.connected());
  ota::handle();

  if (now - lastPublishMs >= PUBLISH_INTERVAL_MS) {
    lastPublishMs = now;
    publishShadow();
    if (rxDropped || rxBadLen) {
      Serial.printf("[GW] warn: queue dropped=%lu bad_len=%lu\n", (unsigned long)rxDropped,
                    (unsigned long)rxBadLen);
    }
  }
}
