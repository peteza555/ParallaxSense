// Unit test ของ logic gateway: PDR จาก seq, online/offline, JSON ที่ส่งขึ้น NETPIE
// รันบนคอม ไม่ต้องมีบอร์ด:  pio test -e native
// Arduino/ESP-IDF ถูกแทนด้วย header ปลอมใน test/stubs/
#include <unity.h>

#include "../../src/gateway/main.cpp"

#include <deque>
#include <string>
#include <vector>

// ---------------- fakes ----------------
static uint32_t fake_ms = 0;
uint32_t millis() { return fake_ms; }
uint32_t micros() { return fake_ms * 1000; }
void delay(uint32_t) {}
void delayMicroseconds(uint32_t) {}
void pinMode(int, int) {}
void digitalWrite(int, int) {}
static int fake_pir = 0;
static int fake_btn = HIGH;  // ปุ่มหยุดแบบ active-low: ปล่อย = HIGH
int digitalRead(uint8_t pin) { return pin == PIN_STOP_BTN ? fake_btn : fake_pir; }
uint32_t analogReadMilliVolts(uint8_t) { return 0; }
static unsigned long fake_echo_us = 2900;  // 2900 us / 58 = 50 cm
unsigned long pulseIn(int, int, unsigned long) { return fake_echo_us; }
void attachInterrupt(uint8_t, void (*)(void), int) {}
static uint32_t servo_duty = 0;
uint32_t ledcSetup(uint8_t, uint32_t, uint8_t) { return 50; }
void ledcAttachPin(uint8_t, uint8_t) {}
void ledcWrite(uint8_t, uint32_t d) { servo_duty = d; }
HwSerial Serial;
void HwSerial::begin(int) {}
int HwSerial::printf(const char *, ...) { return 0; }
void HwSerial::print(const char *) {}
void HwSerial::println(const char *) {}
EspClass ESP;
void EspClass::restart() {}

// queue ปลอม: แยกตาม handle (rxQueue ของ ESP-NOW กับ queue ของการแจ้งเตือน) เก็บเป็น byte ตามขนาด item
struct FakeQueue {
  int size;
  std::deque<std::vector<uint8_t>> items;
};
static std::vector<FakeQueue> queues;
static FakeQueue &fq(QueueHandle_t h) { return queues[(intptr_t)h - 1]; }
QueueHandle_t xQueueCreate(int, int size) {
  queues.push_back({size, {}});
  return (QueueHandle_t)(intptr_t)queues.size();
}
BaseType_t xQueueSend(QueueHandle_t h, const void *p, int) {
  FakeQueue &q = fq(h);
  q.items.emplace_back((const uint8_t *)p, (const uint8_t *)p + q.size);
  return 1;
}
BaseType_t xQueueReceive(QueueHandle_t h, void *p, int) {
  FakeQueue &q = fq(h);
  if (q.items.empty()) return 0;
  memcpy(p, q.items.front().data(), q.size);
  q.items.pop_front();
  return 1;
}
esp_reset_reason_t esp_reset_reason() { return ESP_RST_POWERON; }

#include <map>
static std::map<std::string, uint8_t> fake_nvs;  // NVS ปลอม (selector จำค่าข้ามการรีบูต)
bool Preferences::begin(const char *, bool) { return true; }
uint8_t Preferences::getUChar(const char *k, uint8_t d) { return fake_nvs.count(k) ? fake_nvs[k] : d; }
size_t Preferences::putUChar(const char *k, uint8_t v) { fake_nvs[k] = v; return 1; }

WiFiClass WiFi;
void WiFiClass::mode(int) {}
String WiFiClass::macAddress() { return "AB:AB:AB:AB:AB:AB"; }
uint8_t *WiFiClass::macAddress(uint8_t *m) {
  memset(m, 0xAB, 6);
  return m;
}
void WiFiClass::setSleep(bool) {}
void WiFiClass::setAutoReconnect(bool) {}
void WiFiClass::begin(const char *, const char *) {}
int WiFiClass::status() { return WL_CONNECTED; }
IP WiFiClass::localIP() { return IP(); }
String IP::toString() const { return "10.0.0.2"; }
int32_t WiFiClass::channel() { return 6; }
int8_t WiFiClass::RSSI() { return -50; }
esp_err_t esp_now_init() { return 0; }
esp_err_t esp_now_register_recv_cb(esp_now_recv_cb_t) { return 0; }
static std::vector<std::string> peers;  // MAC ที่ add_peer แล้ว (เก็บเป็น 6 byte)
bool esp_now_is_peer_exist(const uint8_t *m) {
  for (const auto &p : peers)
    if (memcmp(p.data(), m, 6) == 0) return true;
  return false;
}
esp_err_t esp_now_add_peer(const esp_now_peer_info_t *p) {
  peers.emplace_back((const char *)p->peer_addr, 6);
  return 0;
}
struct SentCmd {
  uint8_t        mac[6];
  GatewayCommand c;
};
static std::vector<SentCmd> sentCmds;
esp_err_t esp_now_send(const uint8_t *mac, const uint8_t *data, size_t len) {
  SentCmd s = {};
  memcpy(s.mac, mac, 6);
  if (len == sizeof(GatewayCommand)) memcpy(&s.c, data, len);
  sentCmds.push_back(s);
  return 0;
}

static std::vector<std::string> published;  // @shadow/data/update (ส่งสด)
static std::vector<std::string> batches;    // @shadow/batch/update (ข้อมูลย้อนหลัง E4)
PubSubClient::PubSubClient(WiFiClient &) {}
void PubSubClient::setServer(const char *, uint16_t) {}
bool PubSubClient::setBufferSize(uint16_t) { return true; }
void PubSubClient::setSocketTimeout(uint16_t) {}
static bool mqtt_up = false, mqtt_refuse = false;  // mqtt_refuse = จำลอง NETPIE ล่ม ต่อไม่ติด
bool PubSubClient::connect(const char *, const char *, const char *) { return mqtt_up = !mqtt_refuse; }
bool PubSubClient::connected() { return mqtt_up; }
int PubSubClient::state() { return 0; }
bool PubSubClient::loop() { return true; }
bool PubSubClient::publish(const char *t, const char *p) {
  (strcmp(t, TOPIC_BATCH) == 0 ? batches : published).push_back(p);
  return true;
}

// UDP ปลอม: เก็บ broadcast ที่ส่งออก และให้ test ใส่ข้อความขาเข้า (ผล AI จาก laptop)
IPAddress WiFiClass::broadcastIP() { return IPAddress(); }
static std::vector<std::string> udpSent;
static std::vector<uint32_t> udpSentTo;  // ปลายทางของแต่ละ packet (0 = broadcast)
static std::deque<std::string>  udpIn;
static uint16_t udpTxPort = 0;
static std::string udpPkt;
uint8_t WiFiUDP::begin(uint16_t) { return 1; }
int WiFiUDP::beginPacket(IPAddress ip, uint16_t port) {
  udpTxPort = port;
  udpPkt.clear();
  udpSentTo.push_back(ip.v);
  return 1;
}
size_t WiFiUDP::write(const uint8_t *b, size_t n) { udpPkt.append((const char *)b, n); return n; }
int WiFiUDP::endPacket() { udpSent.push_back(udpPkt); return 1; }
int WiFiUDP::parsePacket() { return udpIn.empty() ? 0 : (int)udpIn.front().size(); }
static IPAddress udpFrom;  // ผู้ส่งข้อความขาเข้า (laptop)
IPAddress WiFiUDP::remoteIP() { return udpFrom; }
int WiFiUDP::read(char *b, size_t cap) {
  std::string m = udpIn.front();
  udpIn.pop_front();
  size_t n = std::min(cap, m.size());
  memcpy(b, m.data(), n);
  return (int)n;
}
static MqttCallback mqtt_cb = nullptr;
static std::vector<std::string> subscribed;
PubSubClient &PubSubClient::setCallback(MqttCallback cb) {
  mqtt_cb = cb;
  return *this;
}
bool PubSubClient::subscribe(const char *t) {
  subscribed.push_back(t);
  return true;
}
// จำลอง NETPIE ส่งข้อความเข้ามา (เหมือนตอน mqtt.loop() เรียก callback)
static void mqttIn(const char *topic, const char *payload) {
  std::string t = topic;
  mqtt_cb(&t[0], (uint8_t *)payload, (unsigned int)strlen(payload));
}

// ---------------- helpers ----------------
static bool has(const std::string &s, const char *needle) { return s.find(needle) != std::string::npos; }

// ดึงข้อความแจ้งเตือนที่รอส่ง Discord ออกมาทั้งหมด
static std::vector<std::string> drainNotify() {
  std::vector<std::string> out;
  notify::Msg m;
  while (xQueueReceive(notify::queue, &m, 0) == pdTRUE) out.push_back(m.text);
  return out;
}
static int countHas(const std::vector<std::string> &v, const char *needle) {
  int n = 0;
  for (const auto &s : v) n += has(s, needle);
  return n;
}

static void sendPkt(uint32_t seq, uint8_t flags, uint8_t version = PACKET_VERSION, float pitch = -23.45f) {
  NodePacket p = {};
  p.version      = version;
  p.node_id      = NODE_A;
  p.flags        = flags;
  p.seq          = seq;
  p.pitch_deg    = pitch;
  p.roll_deg     = 4.2f;
  p.gyro_mag_dps = 1.5f;
  p.light_pct    = 100.0f;
  uint8_t mac[6] = {1, 2, 3, 4, 5, 6};
  wifi_pkt_rx_ctrl_t rc = {};
  rc.rssi = -47;
  esp_now_recv_info_t info = {mac, nullptr, &rc};
  onRecv(&info, (const uint8_t *)&p, sizeof(p));
}

static std::string publishAt(uint32_t ms) {
  fake_ms = ms;
  loop();
  return published.empty() ? std::string() : published.back();
}

// ---------------- tests (รันตามลำดับ ใช้ state ของ gateway ต่อกัน) ----------------
void setUp() {}
void tearDown() {}

void test_boot_publishes_gateway_fields_only() {
  setup();
  for (int i = 1; i <= 9; i++) {  // เก็บค่า ultrasonic ให้ median มีข้อมูล
    fake_ms = i * 100;
    loop();
  }
  TEST_ASSERT_EQUAL_STRING(
      "{\"data\":{\"gw_dist_cm\":50.0,\"gw_uptime_s\":1,\"gw_motion\":0,\"gw_present\":1,\"gw_flag\":0,\"gw_stop\":0,\"gw_cal\":0,\"gw_use\":7,\"gw_why\":0}}",
      publishAt(1000).c_str());
}

void test_boot_queues_discord_message() {
  auto msgs = drainNotify();
  TEST_ASSERT_EQUAL_INT(1, (int)msgs.size());
  TEST_ASSERT_TRUE_MESSAGE(has(msgs[0], "gateway เริ่มทำงาน (สาเหตุที่บูต: เสียบไฟ)"), msgs[0].c_str());
}

void test_pdr_counts_gaps_and_ignores_duplicates() {
  // seq 4,5 หาย และ 7 ซ้ำ -> received 8, lost 2 -> PDR 80%
  for (uint32_t s : {1u, 2u, 3u, 6u, 7u, 7u, 8u, 9u, 10u}) sendPkt(s, FLAG_IMU_OK | FLAG_LIGHT_OK);
  std::string p = publishAt(2000);
  TEST_ASSERT_TRUE_MESSAGE(has(p, "\"a_online\":1"), p.c_str());
  TEST_ASSERT_TRUE_MESSAGE(has(p, "\"a_seq\":10"), p.c_str());
  TEST_ASSERT_TRUE_MESSAGE(has(p, "\"a_pdr\":80.0"), p.c_str());
  TEST_ASSERT_TRUE_MESSAGE(has(p, "\"a_pitch\":-23.5"), p.c_str());
  TEST_ASSERT_TRUE_MESSAGE(has(p, "\"a_light\":100"), p.c_str());
}

void test_node_goes_offline_after_timeout() {
  std::string p = publishAt(6000);  // เงียบไป 4 s > NODE_TIMEOUT_MS
  TEST_ASSERT_TRUE_MESSAGE(has(p, "\"a_online\":0"), p.c_str());
  TEST_ASSERT_FALSE_MESSAGE(has(p, "a_pitch"), p.c_str());  // ไม่ส่งค่าเก่าซ้ำ
}

void test_rejects_wrong_packet_version() {
  sendPkt(11, FLAG_IMU_OK, 99);
  std::string p = publishAt(7000);
  TEST_ASSERT_TRUE_MESSAGE(has(p, "\"a_seq\":10"), p.c_str());
}

void test_node_restart_and_missing_imu() {
  sendPkt(1, FLAG_LIGHT_OK);  // seq เริ่มใหม่ + IMU อ่านไม่ได้
  std::string p = publishAt(8000);
  TEST_ASSERT_TRUE_MESSAGE(has(p, "\"a_seq\":1,"), p.c_str());
  TEST_ASSERT_TRUE_MESSAGE(has(p, "\"a_online\":1"), p.c_str());
  TEST_ASSERT_FALSE_MESSAGE(has(p, "a_pitch"), p.c_str());
  TEST_ASSERT_TRUE_MESSAGE(has(p, "\"a_light\":100"), p.c_str());
}

void test_publishes_once_per_second_with_valid_json() {
  TEST_ASSERT_EQUAL_UINT32(5, published.size());  // 1000, 2000, 6000, 7000, 8000 ms
  // dashboard บน laptop ได้ข้อมูลชุดเดียวกันทาง UDP broadcast ทุกครั้งที่ publish
  TEST_ASSERT_EQUAL_UINT32(published.size(), udpSent.size());
  TEST_ASSERT_EQUAL_UINT16(LOCAL_TX_PORT, udpTxPort);
  for (size_t i = 0; i < published.size(); i++)
    TEST_ASSERT_EQUAL_STRING(("{\"app\":\"parallaxsense\",\"netpie\":1," + published[i].substr(1)).c_str(), udpSent[i].c_str());
  for (const auto &s : published) {
    int depth = 0;
    for (char c : s) depth += (c == '{') - (c == '}');
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, depth, s.c_str());
    TEST_ASSERT_EQUAL_CHAR('{', s.front());
    TEST_ASSERT_EQUAL_CHAR('}', s.back());
  }
}

// ---------------- ธงเตือน (servo) / PIR / lux ----------------
static uint32_t servoDutyFor(int deg) {
  uint32_t us = servo::MIN_US + (uint32_t)deg * (servo::MAX_US - servo::MIN_US) / 180;
  return us * 65535 / 20000;
}

// เดินเวลาไปทีละ 100 ms ตั้งแต่ from ถึง to; ส่ง packet จาก node A ทุก 200 ms ด้วย pitch ที่กำหนด
static uint32_t nextSeq = 100;
static void runFor(uint32_t from, uint32_t to, float pitch, bool sendNode = true) {
  for (uint32_t t = from; t <= to; t += 100) {
    fake_ms = t;
    if (sendNode && t % 200 == 0) sendPkt(nextSeq++, FLAG_IMU_OK, PACKET_VERSION, pitch);
    loop();
  }
}

void test_flag_rises_only_after_slouching_5s() {
  runFor(10000, 14000, -23.45f);  // ก้ม 23° มา 4 วินาที -> ยังไม่ยก
  TEST_ASSERT_FALSE(alert.flagUp);
  TEST_ASSERT_TRUE(alert.slouch);
  runFor(14100, 15500, -23.45f);  // เกิน 5 วินาที -> ยกธง
  TEST_ASSERT_TRUE(alert.flagUp);
  TEST_ASSERT_TRUE_MESSAGE(has(published.back(), "\"gw_flag\":1"), published.back().c_str());
  runFor(15600, 16500, -23.45f);  // ส่งพัลส์ครบแล้วหยุด PWM (servo ไม่สั่น)
  TEST_ASSERT_EQUAL_UINT32(0, servo_duty);
  TEST_ASSERT_EQUAL_INT(SERVO_UP_DEG, servo::angle);
}

void test_flag_drops_immediately_when_posture_ok() {
  runFor(16600, 16800, 3.0f);
  TEST_ASSERT_FALSE(alert.flagUp);
  TEST_ASSERT_EQUAL_UINT32(servoDutyFor(SERVO_DOWN_DEG), servo_duty);
}

void test_too_close_raises_flag_without_node() {
  fake_echo_us = 30 * 58;  // 30 cm < TOO_CLOSE_CM
  runFor(20000, 26000, 0, false);
  TEST_ASSERT_TRUE(alert.tooClose);
  TEST_ASSERT_FALSE(alert.slouch);  // node A เงียบไปแล้ว ไม่เอามาคิด
  TEST_ASSERT_TRUE(alert.flagUp);
  fake_echo_us = 2900;
  runFor(26100, 27000, 0, false);
  TEST_ASSERT_FALSE(alert.flagUp);
}

void test_pir_interrupt_marks_motion_for_hold_time() {
  fake_echo_us = 0;  // ultrasonic ไม่เจออะไร -> presence มาจาก PIR อย่างเดียว
  runFor(28000, 29000, 0, false);
  TEST_ASSERT_FALSE(alert.present);
  fake_ms = 29050;
  fake_pir = 1; onPir();
  onPir();  // สายเด้ง: ขอบขึ้นซ้ำภายใน 50 ms ไม่นับซ้ำ
  fake_pir = 0;  // PIR ปล่อยแล้ว
  std::string p = publishAt(30000);
  TEST_ASSERT_TRUE_MESSAGE(has(p, "\"gw_motion\":1"), p.c_str());
  TEST_ASSERT_TRUE(alert.present);
  TEST_ASSERT_FALSE(pirLevel);  // ระดับปัจจุบันอ่านจาก loop ไม่ค้างที่ 1
  TEST_ASSERT_EQUAL_UINT32(1, pirRises);
  runFor(30100, 29050 + PIR_HOLD_MS + 100, 0, false);  // เลย 30 s -> ไม่นับว่ามีคน
  TEST_ASSERT_FALSE(alert.present);
}

void test_pir_level_polled_even_if_interrupt_missed() {
  uint32_t t0 = fake_ms + 100;
  fake_pir = 1;  // OUT ค้าง HIGH แต่ไม่มี ISR (ขอบหลุด)
  runFor(t0, t0 + 200, 0, false);
  TEST_ASSERT_TRUE(pirLevel);
  TEST_ASSERT_TRUE(alert.present);
  fake_pir = 0;
  runFor(t0 + 300, t0 + 300, 0, false);
  TEST_ASSERT_FALSE(pirLevel);   // ลงทันที
  TEST_ASSERT_TRUE(alert.present);  // แต่ยังนับว่ามีคนภายใน PIR_HOLD_MS
  fake_echo_us = 2900;
}

void test_bh1750_lux_published_as_a_lux() {
  sendPkt(nextSeq++, FLAG_IMU_OK | FLAG_LIGHT_OK | FLAG_LIGHT_LUX);  // light_pct = 100 -> 100 lx
  std::string p = publishAt(fake_ms + 1000);
  TEST_ASSERT_TRUE_MESSAGE(has(p, "\"a_lux\":100"), p.c_str());
  TEST_ASSERT_FALSE_MESSAGE(has(p, "a_light"), p.c_str());
}

// ---------------- AI จาก laptop (@msg/ai) ----------------
void test_subscribes_to_ai_topic_on_connect() {
  TEST_ASSERT_EQUAL_UINT32(2, subscribed.size());
  TEST_ASSERT_EQUAL_STRING("@msg/ai", subscribed[0].c_str());
  TEST_ASSERT_EQUAL_STRING("@private/#", subscribed[1].c_str());  // ACK ของ batch (E4)
}

void test_ai_bad_raises_flag_then_ignored_when_stale() {
  uint32_t t0 = fake_ms + 4000;  // node A เงียบไปแล้ว (offline) -> ไม่มี slouch จาก IMU
  runFor(t0, t0 + 1000, 0, false);
  TEST_ASSERT_FALSE(alert.slouch);
  TEST_ASSERT_FALSE(alert.flagUp);
  for (uint32_t t = t0 + 1100; t <= t0 + 7100; t += 100) {  // AI ส่งทุก 1 s ว่าท่าไม่ดี
    fake_ms = t;
    if (t % 1000 == 100) mqttIn("@msg/ai", "{\"bad\":1,\"p\":0.91,\"present\":1}");
    loop();
  }
  TEST_ASSERT_TRUE(alert.aiBad);
  TEST_ASSERT_TRUE(alert.flagUp);
  TEST_ASSERT_TRUE_MESSAGE(has(published.back(), "\"ai_online\":1,\"ai_bad\":1"), published.back().c_str());
  runFor(t0 + 7200, t0 + 13000, 0, false);  // laptop หยุดส่งเกิน 5 s -> ไม่เอาผล AI มาคิด
  TEST_ASSERT_FALSE(alert.aiBad);
  TEST_ASSERT_FALSE(alert.flagUp);
  TEST_ASSERT_TRUE_MESSAGE(has(published.back(), "\"ai_online\":0"), published.back().c_str());
  TEST_ASSERT_FALSE_MESSAGE(has(published.back(), "ai_bad"), published.back().c_str());
}

void test_ai_ignores_malformed_and_other_topics() {
  uint32_t n = ai.count, badN = ai.badMsgs;
  mqttIn("@msg/ai", "hello");
  mqttIn("@msg/ai", "{\"p\":0.5}");                   // ไม่มี bad
  mqttIn("@msg/other", "{\"bad\":1,\"p\":1}");     // topic อื่นไม่สน
  TEST_ASSERT_EQUAL_UINT32(n, ai.count);
  TEST_ASSERT_EQUAL_UINT32(badN + 2, ai.badMsgs);
}

// ---------------- ปุ่มหยุด (manual stop) + calibrate จาก gateway ----------------
static void tick(uint32_t t, float pitch) { runFor(t, t, pitch); }

void test_stop_button_lowers_flag_and_blocks_alert() {
  uint32_t t0 = fake_ms + 100;
  runFor(t0, t0 + 6000, -23.45f);  // ก้มนานเกิน 5 s -> ธงขึ้น
  TEST_ASSERT_TRUE(alert.flagUp);
  fake_btn = LOW;  // กด
  tick(t0 + 6100, -23.45f);
  TEST_ASSERT_TRUE(estop::stopped);
  TEST_ASSERT_FALSE(alert.flagUp);
  TEST_ASSERT_EQUAL_INT(SERVO_DOWN_DEG, servo::angle);
  fake_btn = HIGH;  // ปล่อย -> ยังหยุดอยู่ ถึงจะยังก้มต่อ
  runFor(t0 + 6200, t0 + 13000, -23.45f);
  TEST_ASSERT_TRUE(estop::stopped);
  TEST_ASSERT_FALSE(alert.flagUp);
  TEST_ASSERT_EQUAL_UINT32(0, servo_duty);  // ลงแล้วตัด PWM
  TEST_ASSERT_TRUE_MESSAGE(has(published.back(), "\"gw_flag\":0,\"gw_stop\":1,\"gw_cal\":0"), published.back().c_str());
}

void test_short_press_resumes_and_needs_5s_again() {
  uint32_t t0 = fake_ms + 100;
  fake_btn = LOW;
  tick(t0, -23.45f);
  fake_btn = HIGH;
  tick(t0 + 100, -23.45f);
  TEST_ASSERT_FALSE(estop::stopped);
  runFor(t0 + 200, t0 + 4000, -23.45f);  // เริ่มนับใหม่ ยังไม่ครบ 5 s
  TEST_ASSERT_FALSE(alert.flagUp);
  runFor(t0 + 4100, t0 + 5500, -23.45f);
  TEST_ASSERT_TRUE(alert.flagUp);
}

// node ตอบ ACK ของคำสั่ง (E4) ทาง ESP-NOW เหมือนของจริง
static void sendAck(uint8_t node, uint32_t cmdId, uint8_t magic = ACK_MAGIC) {
  CommandAck a = {CMD_VERSION, magic, node, CMD_CALIBRATE, cmdId};
  uint8_t mac[6] = {1, 2, 3, 4, 5, (uint8_t)(5 + node)};
  wifi_pkt_rx_ctrl_t rc = {};
  esp_now_recv_info_t info = {mac, nullptr, &rc};
  onRecv(&info, (const uint8_t *)&a, sizeof(a));
}

void test_hold_3s_calibrates_all_nodes_then_resumes() {
  sentCmds.clear();
  uint32_t t0 = fake_ms + 100;
  fake_btn = LOW;
  runFor(t0, t0 + 2900, -23.45f);
  TEST_ASSERT_TRUE(estop::stopped);  // หยุดตั้งแต่กดลง
  TEST_ASSERT_FALSE(estop::calibrating);
  TEST_ASSERT_EQUAL_UINT32(0, sentCmds.size());
  runFor(t0 + 3000, t0 + 3500, -23.45f);  // ครบ 3 s: ส่งทันที แล้วส่งซ้ำทุก 250 ms เพราะยังไม่ได้ ACK
  TEST_ASSERT_TRUE(estop::calibrating);
  TEST_ASSERT_EQUAL_UINT32(2, sentCmds.size());  // node A คือ peer ตัวเดียว: t+3000, t+3300
  const uint8_t macA[6] = {1, 2, 3, 4, 5, 6};
  for (const auto &s : sentCmds) {
    TEST_ASSERT_EQUAL_MEMORY(macA, s.mac, 6);
    TEST_ASSERT_EQUAL_UINT8(CMD_VERSION, s.c.version);
    TEST_ASSERT_EQUAL_UINT8(CMD_MAGIC, s.c.magic);
    TEST_ASSERT_EQUAL_UINT8(CMD_CALIBRATE, s.c.cmd);
    TEST_ASSERT_EQUAL_UINT32(sentCmds[0].c.cmd_id, s.c.cmd_id);  // ส่งซ้ำด้วย id เดิม
  }
  TEST_ASSERT_NOT_EQUAL(0, sentCmds[0].c.cmd_id);
  sendAck(NODE_A, sentCmds[0].c.cmd_id - 2);       // ACK ของคำสั่งเก่า -> ไม่นับ
  sendAck(NODE_A, sentCmds[0].c.cmd_id, 0x00);     // magic ผิด -> ไม่นับ
  runFor(t0 + 3600, t0 + 3600, -23.45f);
  TEST_ASSERT_EQUAL_UINT32(3, sentCmds.size());
  sendAck(NODE_A, sentCmds[0].c.cmd_id);           // node A ตอบแล้ว -> หยุดส่งซ้ำ
  fake_btn = HIGH;  // ปล่อยระหว่าง calibrate: ยังหยุด รอจนครบเวลา
  runFor(t0 + 3700, t0 + 7900, 0);
  TEST_ASSERT_EQUAL_UINT32(3, sentCmds.size());
  TEST_ASSERT_EQUAL_UINT8(1 << NODE_A, estop::ackMask);
  TEST_ASSERT_EQUAL_UINT8(0, estop::pendingMask);
  TEST_ASSERT_TRUE(estop::stopped);
  TEST_ASSERT_TRUE_MESSAGE(has(published.back(), "\"gw_stop\":1,\"gw_cal\":1"), published.back().c_str());
  runFor(t0 + 8000, t0 + 8100, 0);  // ครบ CAL_PAUSE_MS -> กลับมาทำงานเอง
  TEST_ASSERT_FALSE(estop::stopped);
  TEST_ASSERT_FALSE(estop::calibrating);
  TEST_ASSERT_EQUAL_UINT32(3, sentCmds.size());
}

void test_calibrate_gives_up_after_max_tries_without_ack() {
  sentCmds.clear();
  uint32_t noAck0 = estop::cmdNoAck;
  uint32_t t0 = fake_ms + 100;
  fake_btn = LOW;
  runFor(t0, t0 + 3100, 0);
  fake_btn = HIGH;
  runFor(t0 + 3200, t0 + 9000, 0);  // node ไม่ตอบเลย (เช่นแบตหมดแต่ gateway ยังจำ MAC ไว้)
  TEST_ASSERT_EQUAL_UINT32(estop::CMD_MAX_TRIES, sentCmds.size());  // ส่งซ้ำครบแล้วเลิก ไม่ส่งไม่รู้จบ
  TEST_ASSERT_EQUAL_UINT32(noAck0 + 1, estop::cmdNoAck);
  TEST_ASSERT_EQUAL_UINT8(0, estop::ackMask);
  TEST_ASSERT_FALSE(estop::stopped);  // ระบบยังกลับมาทำงานต่อตามปกติ
}

void test_isr_catches_quick_tap_and_ignores_release_bounce() {
  uint32_t t = fake_ms + 100;
  fake_btn = HIGH;  // แตะเร็วมาก: loop อ่านระดับตอนปล่อยแล้ว เหลือแค่ขอบจาก ISR
  fake_ms = t;      estop::onEdge(); loop();
  TEST_ASSERT_TRUE(estop::stopped);
  fake_ms = t + 50; loop();            // ปล่อย
  fake_ms = t + 55; estop::onEdge();   // หน้าสัมผัสเด้งตอนปล่อย ไม่ใช่การกดใหม่
  fake_ms = t + 100; loop();
  fake_ms = t + 200; loop();
  TEST_ASSERT_TRUE(estop::stopped);
  fake_ms = t + 300; estop::onEdge(); loop();  // แตะจริงอีกครั้ง -> กลับมาทำงาน
  fake_ms = t + 400; loop();
  TEST_ASSERT_FALSE(estop::stopped);
}

// ---------------- แจ้งเตือน Discord ----------------
void test_notify_json_escape() {
  char out[64];
  notify::jsonEscape("a\"b\\c\nd\x01", out, sizeof(out));
  TEST_ASSERT_EQUAL_STRING("a\\\"b\\\\c\\nd\\u0001", out);
  notify::jsonEscape("ก้ม 26°", out, sizeof(out));  // UTF-8 ผ่านตรง ๆ
  TEST_ASSERT_EQUAL_STRING("ก้ม 26°", out);
}

void test_notify_flag_with_reason_once_per_minute() {
  drainNotify();
  notify::flagMsgSent = false;  // ไม่สนธงจาก test ก่อน ๆ
  uint32_t t0 = fake_ms + 100;
  runFor(t0, t0 + 6000, -23.45f);
  TEST_ASSERT_TRUE(alert.flagUp);
  auto msgs = drainNotify();
  TEST_ASSERT_EQUAL_INT(1, countHas(msgs, "ธงเตือนขึ้นแล้ว"));
  TEST_ASSERT_EQUAL_INT(1, countHas(msgs, "ก้ม/เงย -23° (เกิน 20°)"));
  runFor(t0 + 6100, t0 + 7000, 2.0f);  // นั่งตรง ธงลง
  runFor(t0 + 7100, t0 + 13000, -23.45f);  // ก้มอีกภายใน 1 นาที -> ธงขึ้นแต่ไม่แจ้งซ้ำ
  TEST_ASSERT_TRUE(alert.flagUp);
  TEST_ASSERT_EQUAL_INT(0, countHas(drainNotify(), "ธงเตือนขึ้นแล้ว"));
  runFor(t0 + 13100, t0 + 14000, 2.0f);
  runFor(t0 + 60000, t0 + 66000, -23.45f);  // เกิน 1 นาทีแล้ว -> แจ้งได้อีก
  TEST_ASSERT_EQUAL_INT(1, countHas(drainNotify(), "ธงเตือนขึ้นแล้ว"));
  runFor(t0 + 66100, t0 + 67000, 2.0f);
}

void test_notify_node_offline_after_15s_then_back() {
  drainNotify();
  uint32_t t0 = fake_ms + 100;
  runFor(t0, t0 + 14000, 0, false);  // เงียบ 14 s: dashboard เห็น offline แล้ว แต่ยังไม่แจ้ง (เผื่อ calibrate)
  TEST_ASSERT_EQUAL_INT(0, countHas(drainNotify(), "ขาดการเชื่อมต่อ"));
  runFor(t0 + 14100, t0 + 16000, 0, false);
  auto msgs = drainNotify();
  TEST_ASSERT_EQUAL_INT(1, countHas(msgs, "Node A (คอ) ขาดการเชื่อมต่อ"));
  runFor(t0 + 16100, t0 + 19000, 0);  // ส่งข้อมูลกลับมา นิ่ง 2 s -> แจ้งว่ากลับมาแล้ว
  msgs = drainNotify();
  TEST_ASSERT_EQUAL_INT(1, countHas(msgs, "Node A (คอ) เชื่อมต่อแล้ว"));
  TEST_ASSERT_EQUAL_INT(0, countHas(msgs, "ขาดการเชื่อมต่อ"));
}

void test_notify_stop_only_after_state_settles() {
  drainNotify();
  uint32_t t0 = fake_ms + 100;
  fake_btn = LOW;  tick(t0, 0);         // กดหยุด
  fake_btn = HIGH; tick(t0 + 100, 0);
  fake_btn = LOW;  tick(t0 + 500, 0);   // กดทำงานต่อภายใน 1 s
  fake_btn = HIGH; tick(t0 + 600, 0);
  TEST_ASSERT_FALSE(estop::stopped);
  runFor(t0 + 700, t0 + 4000, 0);
  TEST_ASSERT_EQUAL_INT(0, (int)drainNotify().size());  // กดเล่นไปมาไม่ส่งรัว
  fake_btn = LOW;  tick(t0 + 4100, 0);
  fake_btn = HIGH; tick(t0 + 4200, 0);
  runFor(t0 + 4300, t0 + 6000, 0);
  TEST_ASSERT_EQUAL_INT(0, countHas(drainNotify(), "ระบบหยุด"));  // ยังไม่ครบ 2 s
  runFor(t0 + 6100, t0 + 6500, 0);
  TEST_ASSERT_EQUAL_INT(1, countHas(drainNotify(), "ระบบหยุดด้วยปุ่ม"));
  fake_btn = LOW;  tick(t0 + 7000, 0);
  fake_btn = HIGH; tick(t0 + 7100, 0);
  runFor(t0 + 7200, t0 + 9500, 0);
  TEST_ASSERT_EQUAL_INT(1, countHas(drainNotify(), "กลับมาทำงานแล้ว"));
}

void test_notify_calibrate_message() {
  drainNotify();
  uint32_t t0 = fake_ms + 100;
  fake_btn = LOW;
  runFor(t0, t0 + 3100, 0);
  fake_btn = HIGH;
  runFor(t0 + 3200, t0 + 11000, 0);
  auto msgs = drainNotify();
  TEST_ASSERT_EQUAL_INT(1, countHas(msgs, "สั่ง calibrate ทุก node"));
  TEST_ASSERT_EQUAL_INT(1, countHas(msgs, "ระบบหยุดด้วยปุ่ม"));
  TEST_ASSERT_EQUAL_INT(1, countHas(msgs, "กลับมาทำงานแล้ว"));
  TEST_ASSERT_FALSE(estop::stopped);
}

// ---------------- ผล AI ทาง UDP จาก laptop (ไม่ผ่าน NETPIE) ----------------
void test_ai_over_udp_raises_flag_without_netpie() {
  uint32_t ok0 = local::rxOk, bad0 = local::rxBad;
  drainNotify();
  notify::flagMsgSent = false;
  uint32_t t0 = fake_ms + 100;
  for (int i = 0; i <= 60; i++) {  // laptop ส่งทุก 1 s ว่าท่าไม่ดี
    fake_ms = t0 + i * 100;
    if (i % 10 == 0) udpIn.push_back("{\"bad\":1,\"p\":0.88,\"present\":1}");
    loop();
  }
  TEST_ASSERT_TRUE(alert.aiBad);
  TEST_ASSERT_TRUE(alert.flagUp);
  TEST_ASSERT_EQUAL_UINT32(ok0 + 7, local::rxOk);
  auto msgs = drainNotify();
  TEST_ASSERT_EQUAL_INT(1, countHas(msgs, "ธงเตือนขึ้นแล้ว — AI จากกล้องบอกว่าท่าไม่ดี (p=0.88)"));
  TEST_ASSERT_TRUE_MESSAGE(has(published.back(), "\"ai_bad\":1,\"ai_p\":0.88"), published.back().c_str());
  udpIn.push_back("hello");  // ข้อความแปลก ๆ ในวง Wi-Fi ไม่ทำให้พัง
  fake_ms += 100; loop();
  TEST_ASSERT_EQUAL_UINT32(bad0 + 1, local::rxBad);
  udpIn.push_back("{\"bad\":0,\"p\":0.1,\"present\":1}");  // นั่งดีแล้ว -> ธงลงทันที
  fake_ms += 100; loop();
  TEST_ASSERT_FALSE(alert.aiBad);
  TEST_ASSERT_FALSE(alert.flagUp);
}

void test_laptop_hello_gets_unicast_when_broadcast_blocked() {
  udpFrom.v = 0x0A39620F;  // laptop 10.57.98.15 ส่ง hello ไล่หา gateway
  uint32_t h0 = local::hellos;
  udpIn.push_back("{\"hello\":1}");
  fake_ms += 100; loop();
  TEST_ASSERT_EQUAL_UINT32(h0 + 1, local::hellos);
  udpSentTo.clear();
  publishAt(fake_ms + 1000);
  TEST_ASSERT_EQUAL_UINT32(2, udpSentTo.size());  // broadcast + unicast ถึง laptop
  TEST_ASSERT_EQUAL_UINT32(0x0A39620F, udpSentTo[1]);
  for (int i = 0; i < 16; i++) publishAt(fake_ms + 1000);  // laptop เงียบเกิน 15 s -> เลิก unicast
  udpSentTo.clear();
  publishAt(fake_ms + 1000);
  TEST_ASSERT_EQUAL_UINT32(1, udpSentTo.size());  // เหลือแค่ broadcast
}

// ---------------- selector: เลือกข้อมูลที่ใช้ตัดสินท่านั่ง ----------------
static uint32_t seqB = 500, seqA2 = 5000;
// เดินเวลาทีละ 100 ms ส่งทั้ง Node A (คอตรง + ค่าแสง lux) และ Node B (เก้าอี้ + FSR) ทุก 200 ms
static void runAB(uint32_t from, uint32_t to, float chairDeg, float f1, float f2, float lux) {
  for (uint32_t t = from; t <= to; t += 100) {
    fake_ms = t;
    if (t % 200 == 0) {
      NodePacket a = {};
      a.version = PACKET_VERSION; a.node_id = NODE_A; a.seq = seqA2++;
      a.flags = FLAG_IMU_OK | FLAG_LIGHT_OK | FLAG_LIGHT_LUX; a.pitch_deg = 2.0f; a.light_pct = lux;
      NodePacket b = {};
      b.version = PACKET_VERSION; b.node_id = NODE_B; b.seq = seqB++;
      b.flags = FLAG_IMU_OK | FLAG_FSR_OK; b.pitch_deg = chairDeg; b.fsr1 = f1; b.fsr2 = f2;
      uint8_t macA[6] = {1, 2, 3, 4, 5, 6}, macB[6] = {1, 2, 3, 4, 5, 7};
      wifi_pkt_rx_ctrl_t rc = {};
      esp_now_recv_info_t ia = {macA, nullptr, &rc}, ib = {macB, nullptr, &rc};
      onRecv(&ia, (const uint8_t *)&a, sizeof(a));
      onRecv(&ib, (const uint8_t *)&b, sizeof(b));
    }
    loop();
  }
}

void test_selector_default_ignores_seat_chair_dark() {
  TEST_ASSERT_EQUAL_UINT8(rules::NECK | rules::DIST | rules::AI, rules::use);
  uint32_t t0 = fake_ms + 100;
  runAB(t0, t0 + 6000, 30.0f, 40.0f, 5.0f, 10.0f);  // เก้าอี้เอน 30°, นั่งเอียง, มืด 10 lx
  TEST_ASSERT_TRUE(alert.seated);
  TEST_ASSERT_EQUAL_UINT8(rules::SEAT | rules::CHAIR | rules::DARK, alert.why);
  TEST_ASSERT_FALSE(alert.flagUp);  // ไม่ได้เลือกใช้ -> ไม่ยกธง แต่ dashboard ยังเห็น
  TEST_ASSERT_TRUE_MESSAGE(has(published.back(), "\"gw_use\":7,\"gw_why\":56"), published.back().c_str());
  TEST_ASSERT_TRUE_MESSAGE(has(published.back(), "\"b_fsr1\":40.0"), published.back().c_str());
}

void test_selector_over_udp_enables_chair_and_persists() {
  drainNotify();
  notify::flagMsgSent = false;
  udpIn.push_back("{\"use\":200}");  // เกินช่วง -> ไม่รับ
  udpIn.push_back("{\"use\":16}");   // เลือกเฉพาะเก้าอี้เอน/โยก
  uint32_t t0 = fake_ms + 100;
  runAB(t0, t0 + 6000, 30.0f, 20.0f, 20.0f, 300.0f);
  TEST_ASSERT_EQUAL_UINT8(rules::CHAIR, rules::use);
  TEST_ASSERT_EQUAL_UINT8(rules::CHAIR, fake_nvs["use"]);
  TEST_ASSERT_TRUE(alert.flagUp);
  auto msgs = drainNotify();
  TEST_ASSERT_EQUAL_INT(1, countHas(msgs, "เปลี่ยนข้อมูลที่ใช้ตัดสินท่านั่งเป็น: เก้าอี้เอน/โยก"));
  TEST_ASSERT_EQUAL_INT(1, countHas(msgs, "ธงเตือนขึ้นแล้ว — เก้าอี้เอน 30°"));
  runAB(t0 + 6100, t0 + 6500, 2.0f, 20.0f, 20.0f, 300.0f);  // เก้าอี้ตรงแล้ว -> ธงลง
  TEST_ASSERT_FALSE(alert.flagUp);
  rules::use = 0;
  rules::begin();  // จำลองรีบูต: โหลดจาก NVS
  TEST_ASSERT_EQUAL_UINT8(rules::CHAIR, rules::use);
}

void test_seat_lean_uses_calibrated_baseline() {
  rules::setUse(rules::SEAT);
  rules::seatBase = 0.5f;
  uint32_t t0 = fake_ms + 100;
  runAB(t0, t0 + 6000, 0.0f, 45.0f, 5.0f, 300.0f);  // ฝั่ง FSR1 รับน้ำหนัก 90% -> เอียงเทียบค่าสมดุล
  TEST_ASSERT_TRUE(alert.seatLean);
  TEST_ASSERT_TRUE(alert.flagUp);
  fake_btn = LOW;  // กดค้าง calibrate ตอนนั่งท่านี้ (แผ่น FSR วางไม่สมมาตร) -> ท่านี้คือท่าตรง
  runAB(t0 + 6100, t0 + 9200, 0.0f, 45.0f, 5.0f, 300.0f);
  fake_btn = HIGH;
  runAB(t0 + 9300, t0 + 14500, 0.0f, 45.0f, 5.0f, 300.0f);
  TEST_ASSERT_FALSE(estop::stopped);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.9f, rules::seatBase);
  TEST_ASSERT_FALSE(alert.seatLean);
  TEST_ASSERT_FALSE(alert.flagUp);
  runAB(t0 + 14600, t0 + 20000, 0.0f, 5.0f, 45.0f, 300.0f);  // เอียงไปอีกฝั่ง -> ไม่ดี
  TEST_ASSERT_TRUE(alert.seatLean);
  TEST_ASSERT_TRUE(alert.flagUp);
  rules::setUse(rules::DEFAULT_USE);
}

// ---------------- Store-and-forward ขึ้น NETPIE (E4) ----------------
void test_store_and_forward_backfills_after_netpie_outage() {
  batches.clear();
  size_t pub0 = published.size(), udp0 = udpSent.size();
  mqtt_refuse = true;  // NETPIE ล่ม: หลุดแล้วต่อไม่ติด
  mqtt_up     = false;
  uint32_t t0 = fake_ms + 100;
  runFor(t0, t0 + 30000, -5.0f);  // 30 s
  TEST_ASSERT_EQUAL_UINT32(pub0, published.size());  // ขึ้น cloud ไม่ได้
  TEST_ASSERT_TRUE(udpSent.size() > udp0 + 25);      // dashboard บน laptop ยังได้ข้อมูลทุกวินาที
  TEST_ASSERT_TRUE_MESSAGE(backlog::count >= 6 && backlog::count <= 7, std::to_string(backlog::count).c_str());  // ทุก 5 s
  TEST_ASSERT_TRUE_MESSAGE(has(udpSent.back(), "\"gw_backlog\":"), udpSent.back().c_str());
  TEST_ASSERT_EQUAL_UINT32(0, batches.size());
  uint32_t flushed0 = backlog::flushed;

  mqtt_refuse = false;  // NETPIE กลับมา -> ต่อใหม่ได้ในรอบลองถัดไป (t0+35 s) แล้วส่งย้อนหลังชุดเดียว (ไม่เกิน 8 ตัว)
  runFor(t0 + 30100, t0 + 36000, -5.0f);
  TEST_ASSERT_TRUE(mqtt_up);
  TEST_ASSERT_EQUAL_UINT32(1, batches.size());
  int stored = backlog::count;  // ยังไม่ลบ รอ ACK
  const std::string &b = batches[0];
  TEST_ASSERT_TRUE_MESSAGE(b.rfind("{\"batch\":[{\"data\":{", 0) == 0, b.c_str());
  TEST_ASSERT_TRUE_MESSAGE(has(b, "],\"merged\":true}"), b.c_str());
  size_t nData = 0;
  for (size_t p = b.find("{\"data\":"); p != std::string::npos; p = b.find("{\"data\":", p + 1)) nData++;
  TEST_ASSERT_EQUAL_UINT32(stored, nData);
  TEST_ASSERT_TRUE_MESSAGE(has(b, "\"a_pitch\":-5.0"), b.c_str());  // ค่าตอนที่หลุดจริง
  long ts0 = atol(b.c_str() + b.find("\"ts\":") + 5);              // ตัวแรก = เก่าสุด ย้อนไป ~30 s
  TEST_ASSERT_TRUE_MESSAGE(ts0 < -25000 && ts0 > -40000, b.c_str());
  TEST_ASSERT_TRUE(backlog::waiting);
  TEST_ASSERT_EQUAL_INT(stored, backlog::count);  // ยังไม่ลบจนกว่าจะได้ ACK

  runFor(t0 + 36100, t0 + 42000, 0);  // NETPIE ไม่ตอบใน 5 s -> ส่งชุดเดิมซ้ำ
  TEST_ASSERT_EQUAL_UINT32(2, batches.size());
  TEST_ASSERT_EQUAL_UINT32(1, backlog::timeouts);

  // รูปแบบคำตอบจริงจาก NETPIE (จับได้จากบอร์ดจริง)
  auto resp = [](int total) {
    return "{\"deviceid\":\"dev\",\"total\":" + std::to_string(total) +
           ",\"mints\":1795960946297,\"maxts\":1795960964174,\"cid\":null}";
  };
  mqttIn("@private/shadow/batch/update/response", resp(stored - 1).c_str());  // NETPIE รับไม่ครบ -> ไม่ลบ
  TEST_ASSERT_FALSE(backlog::waiting);
  TEST_ASSERT_EQUAL_INT(stored, backlog::count);
  runFor(t0 + 42100, t0 + 42100, 0);  // ส่งชุดเดิมใหม่ทันที
  TEST_ASSERT_EQUAL_UINT32(3, batches.size());
  TEST_ASSERT_TRUE(backlog::waiting);

  mqttIn("@private/shadow/batch/update/response", resp(stored).c_str());  // ACK ครบ
  TEST_ASSERT_FALSE(backlog::waiting);
  TEST_ASSERT_EQUAL_INT(0, backlog::count);
  TEST_ASSERT_EQUAL_UINT32(flushed0 + stored, backlog::flushed);
  size_t pubAck = published.size();
  runFor(t0 + 42200, t0 + 44000, 0);
  TEST_ASSERT_EQUAL_UINT32(3, batches.size());  // หมดแล้ว ไม่ส่งอีก
  TEST_ASSERT_TRUE(published.size() > pubAck);
  TEST_ASSERT_TRUE_MESSAGE(has(published[pubAck], "\"gw_backlog\":0"), published[pubAck].c_str());  // ส่ง 0 ครั้งเดียว shadow ไม่ค้างค่าเก่า
  TEST_ASSERT_FALSE_MESSAGE(has(published.back(), "gw_backlog"), published.back().c_str());
  mqttIn("@private/shadow/batch/update/response", "{}");  // ACK ซ้ำ/หลงมา ไม่ทำให้ตัวนับเพี้ยน
  TEST_ASSERT_EQUAL_INT(0, backlog::count);
}

void test_store_and_forward_ring_keeps_newest_when_full() {
  Snapshot s = {};
  uint32_t ow0 = backlog::overwritten;
  for (int i = 0; i < backlog::SLOTS + 5; i++) {
    s.t_ms = 1000000 + i * backlog::SAMPLE_MS;
    s.uptime_s = i;
    backlog::record(s);
  }
  TEST_ASSERT_EQUAL_INT(backlog::SLOTS, backlog::count);
  TEST_ASSERT_EQUAL_UINT32(ow0 + 5, backlog::overwritten);
  TEST_ASSERT_EQUAL_UINT32(5, backlog::ring[backlog::head].uptime_s);  // 5 ตัวแรกถูกทับ เหลือช่วงล่าสุด
  s.t_ms += 100;  // ถี่กว่า SAMPLE_MS -> ไม่เก็บ
  backlog::record(s);
  TEST_ASSERT_EQUAL_INT(backlog::SLOTS, backlog::count);
  backlog::head = backlog::count = 0;  // ล้างไว้ ไม่ให้กระทบ test อื่น
}

int main(int, char **) {
  UNITY_BEGIN();
  RUN_TEST(test_boot_publishes_gateway_fields_only);
  RUN_TEST(test_boot_queues_discord_message);
  RUN_TEST(test_pdr_counts_gaps_and_ignores_duplicates);
  RUN_TEST(test_node_goes_offline_after_timeout);
  RUN_TEST(test_rejects_wrong_packet_version);
  RUN_TEST(test_node_restart_and_missing_imu);
  RUN_TEST(test_publishes_once_per_second_with_valid_json);
  RUN_TEST(test_flag_rises_only_after_slouching_5s);
  RUN_TEST(test_flag_drops_immediately_when_posture_ok);
  RUN_TEST(test_too_close_raises_flag_without_node);
  RUN_TEST(test_pir_interrupt_marks_motion_for_hold_time);
  RUN_TEST(test_pir_level_polled_even_if_interrupt_missed);
  RUN_TEST(test_bh1750_lux_published_as_a_lux);
  RUN_TEST(test_subscribes_to_ai_topic_on_connect);
  RUN_TEST(test_ai_bad_raises_flag_then_ignored_when_stale);
  RUN_TEST(test_ai_ignores_malformed_and_other_topics);
  RUN_TEST(test_ai_over_udp_raises_flag_without_netpie);
  RUN_TEST(test_laptop_hello_gets_unicast_when_broadcast_blocked);
  RUN_TEST(test_stop_button_lowers_flag_and_blocks_alert);
  RUN_TEST(test_short_press_resumes_and_needs_5s_again);
  RUN_TEST(test_hold_3s_calibrates_all_nodes_then_resumes);
  RUN_TEST(test_calibrate_gives_up_after_max_tries_without_ack);
  RUN_TEST(test_isr_catches_quick_tap_and_ignores_release_bounce);
  RUN_TEST(test_notify_json_escape);
  RUN_TEST(test_notify_flag_with_reason_once_per_minute);
  RUN_TEST(test_notify_node_offline_after_15s_then_back);
  RUN_TEST(test_notify_stop_only_after_state_settles);
  RUN_TEST(test_notify_calibrate_message);
  RUN_TEST(test_selector_default_ignores_seat_chair_dark);
  RUN_TEST(test_selector_over_udp_enables_chair_and_persists);
  RUN_TEST(test_seat_lean_uses_calibrated_baseline);
  RUN_TEST(test_store_and_forward_backfills_after_netpie_outage);
  RUN_TEST(test_store_and_forward_ring_keeps_newest_when_full);
  return UNITY_END();
}
