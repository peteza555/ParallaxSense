#pragma once
// ข้อความจาก sensor node -> gateway ผ่าน ESP-NOW
// ใช้ร่วมกันทั้ง src/node_a และ src/gateway (อยู่ที่ include/ ไฟล์เดียว)
// ถ้าแก้ struct ให้เพิ่ม PACKET_VERSION แล้ว upload ใหม่ทุกบอร์ด
#include <stdint.h>

#define PACKET_VERSION 2

enum NodeId : uint8_t {
  NODE_A = 1,  // คอ/ศีรษะ: MPU6050 + BH1750 (หรือโมดูล LDR)
  NODE_B = 2,  // เก้าอี้: FSR x2 + MPU6050
};

enum PacketFlags : uint8_t {
  FLAG_IMU_OK = 1 << 0,
  FLAG_LIGHT_OK = 1 << 1,
  FLAG_FSR_OK = 1 << 2,
  FLAG_LIGHT_LUX = 1 << 3,  // light_pct เป็นหน่วย lux (BH1750) ไม่ใช่ % — gateway ส่งเป็น a_lux
};

typedef struct __attribute__((packed)) {
  uint8_t  version;       // = PACKET_VERSION
  uint8_t  node_id;       // NodeId: ใช้แยก node ที่ gateway และ dashboard (Scalability)
  uint8_t  flags;         // PacketFlags: sensor ตัวไหนอ่านได้จริงในรอบนี้
  uint32_t seq;           // เลขลำดับ ใช้คำนวณ packet loss / PDR และทำ ACK ใน E4
  uint32_t uptime_ms;     // millis() ของ node
  float    pitch_deg;     // มุมก้ม/เงย จาก complementary filter
  float    roll_deg;      // มุมเอียงซ้าย/ขวา
  float    gyro_mag_dps;  // ความเร็วเชิงมุมรวม ใช้ดูว่าขยับตัวอยู่หรือไม่
  float    light_pct;     // ความสว่าง: 0-100% จากโมดูล LDR หรือ lux จาก BH1750 (ดู FLAG_LIGHT_LUX)
  float    fsr1;          // FSR 1 normalized ADC percentage (Node A sends 0)
  float    fsr2;          // FSR 2 normalized ADC percentage (Node A sends 0)
} NodePacket;

static_assert(sizeof(NodePacket) <= 250, "ESP-NOW payload must be <= 250 bytes");

// ---------------- คำสั่งจาก gateway -> sensor node (ESP-NOW ทิศกลับ) ----------------
// gateway จำ MAC ของ node จาก packet ที่ได้รับ แล้วส่งคำสั่งกลับ (เช่นกดปุ่มค้างที่ gateway = calibrate ทุก node)
// ขนาดไม่เท่ากับ NodePacket จึงแยกชนิดข้อความได้จากความยาว + magic
#define CMD_VERSION 1
#define CMD_MAGIC   0xC5

enum CommandId : uint8_t {
  CMD_CALIBRATE = 1,  // ตั้งท่านั่งตรงปัจจุบันเป็น 0° (เหมือนกดปุ่ม BOOT ที่ node)
};

typedef struct __attribute__((packed)) {
  uint8_t  version;  // = CMD_VERSION
  uint8_t  magic;    // = CMD_MAGIC
  uint8_t  cmd;      // CommandId
  uint32_t cmd_id;   // ต่างกันทุกครั้งที่สั่ง; gateway ส่งซ้ำหลายรอบกันหล่น node ทำครั้งเดียวต่อ cmd_id
} GatewayCommand;

static_assert(sizeof(GatewayCommand) != sizeof(NodePacket), "message types are told apart by length");

// ---------------- ACK ของคำสั่ง: node -> gateway (E4) ----------------
// node ตอบทุกครั้งที่ได้คำสั่ง (ซ้ำก็ตอบ เผื่อ ACK รอบก่อนหล่น) แต่ทำงานแค่ครั้งเดียวต่อ cmd_id
// gateway ส่งคำสั่งซ้ำเฉพาะ node ที่ยังไม่ตอบ จนกว่าจะได้ ACK หรือครบจำนวนครั้ง
// ต่างจาก ACK ของ ESP-NOW เอง (onSent) ที่บอกแค่ว่าวิทยุอีกฝั่งรับ frame ได้ ไม่ได้บอกว่าโปรแกรมรับคำสั่งแล้ว
#define ACK_MAGIC 0xA5

typedef struct __attribute__((packed)) {
  uint8_t  version;  // = CMD_VERSION
  uint8_t  magic;    // = ACK_MAGIC
  uint8_t  node_id;  // NodeId ของผู้ตอบ
  uint8_t  cmd;      // CommandId ที่รับ
  uint32_t cmd_id;   // cmd_id ที่รับ
} CommandAck;

static_assert(sizeof(CommandAck) != sizeof(NodePacket) && sizeof(CommandAck) != sizeof(GatewayCommand),
              "message types are told apart by length");
