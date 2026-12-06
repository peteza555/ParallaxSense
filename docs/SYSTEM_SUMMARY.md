# ParallaxSense — สรุประบบ (สถานะ 29 พ.ย. 2026)

ระบบเตือนท่านั่งหน้าคอมพิวเตอร์: เซนเซอร์ที่คอ เก้าอี้ หน้าจอ และกล้อง ช่วยกันตัดสินว่านั่งผิดท่าหรือไม่
ถ้าไม่ดีต่อเนื่อง 5 วินาที gateway ยกธงด้วย servo แจ้ง Discord และแสดงบน dashboard

> วิธีเริ่มระบบ / ต่อสาย / upload ดู [README.md](../README.md) · test case ทั้งหมดดู [TEST_PLAN.md](TEST_PLAN.md)

---

## 1. ภาพรวม

```
 Node A (คอ, ESP32)            Node B (เก้าอี้, ESP32)
 MPU6050 + BH1750              MPU6050 + FSR406 x2
        │  ESP-NOW 5 Hz               │  ESP-NOW 5 Hz
        └──────────────┬──────────────┘
                       ▼        ▲ คำสั่ง calibrate (ESP-NOW)
              Gateway (ESP32)
              HC-SR04 + PIR + servo ธง + ปุ่มหยุด + LED
               │            │                 │
     MQTT 1 s  │   UDP 1 s  │  HTTPS (TLS)    │
               ▼            ▼                 ▼
          NETPIE2020   Laptop (Wi-Fi เดียวกัน)   Discord webhook
          + Freeboard  posture_ai.py: webcam → MediaPipe → RandomForest
                       dashboard http://127.0.0.1:8000
                       ผล AI ส่งกลับ gateway ทาง UDP (closed loop)
```

| ส่วน | หน้าที่หลัก | ไฟล์ |
|---|---|---|
| Node A | มุมคอ (pitch/roll) + ความสว่าง (lux) | `src/node_a/main.cpp` |
| Node B | มุมเก้าอี้ + แรงกดเบาะซ้าย/ขวา | `src/node_b/main.cpp` |
| Gateway | รวมข้อมูล, อ่าน ultrasonic/PIR, ตัดสินท่านั่ง, คุม servo, ส่ง cloud/laptop/Discord | `src/gateway/main.cpp` |
| Message format | `NodePacket` (node→gateway), `GatewayCommand` (gateway→node) | `include/packet.h` |
| AI + dashboard | วิเคราะห์ท่าจากกล้อง, หน้าเว็บ, ลิงก์ UDP | `ai/posture_ai.py`, `ai/dashboard.py`, `ai/dashboard/index.html` |
| Cloud schema | ฟิลด์ที่ NETPIE เก็บ 30 วัน | `netpie/device_schema.json` |
| Unit test | 33 test ของ logic gateway (รันบนคอม) | `test/test_gateway/test_main.cpp` |

---

## 2. Hardware และการต่อสาย

ทุกบอร์ดเป็น ESP32 DevKit (`esp32dev`)

**Gateway**
| อุปกรณ์ | ขา | หมายเหตุ |
|---|---|---|
| HC-SR04 | TRIG D14, ECHO D13 | ECHO ผ่าน R 1kΩ → D13 → R 2kΩ → GND (แบ่ง 5V เหลือ ~3.3V), VCC = VIN |
| PIR HC-SR501 | OUT D27 | VCC = VIN, OUT เป็น 3.3V ต่อตรง |
| Servo SG90 (ธง) | สัญญาณ D26 | VCC = VIN; ถ้าบอร์ดรีเซ็ตตอน servo ขยับ ใส่ C 470–1000 µF |
| ปุ่มหยุด (โมดูล 3 ขา) | OUT D25 | VCC = 3V3, โมดูลนี้กดแล้ว HIGH → `STOP_BTN_ACTIVE_LOW=0` |
| LED สถานะ | D2 (บนบอร์ด) | ติด = หยุดอยู่, กระพริบ = กำลัง calibrate |

**Node A (คอ)** — I2C 100 kHz: SDA D21, SCL D22, VCC 3V3
| อุปกรณ์ | Address | หมายเหตุ |
|---|---|---|
| MPU6050 | 0x68 (AD0 = GND) | driver ระดับ register |
| BH1750 (GY-302) | 0x23 หรือ 0x5C | ลองทั้งสอง address; ลำดับขาโมดูลคือ VCC, GND, **SCL, SDA**, ADDR |

**Node B (เก้าอี้)**
| อุปกรณ์ | ขา | หมายเหตุ |
|---|---|---|
| MPU6050 | SDA D21, SCL D22 | หา 0x68/0x69 ให้เอง |
| FSR406 #1 | D32 | 3V3 → FSR → D32, และ D32 → R 10kΩ → GND |
| FSR406 #2 | D33 | เหมือน #1 (ADC1 เท่านั้น เพราะ ADC2 ใช้ไม่ได้ตอนเปิด Wi-Fi/ESP-NOW) |

แผ่น FSR วาง**ซ้าย/ขวาใต้เบาะ** (แบบกล่อง `hardware/enclosure/node_box.scad`)

---

## 3. การทำงาน

### 3.1 Sensor node
- อ่าน MPU6050 ทุก 10 ms → complementary filter (α = 0.96) ได้ pitch/roll
- **Calibrate**: วัดนิ่ง 2 วินาที → gyro bias + ทิศแรงโน้มถ่วง → หมุนให้ท่านั้นเป็น 0° (Node A ลองใหม่ได้ 5 ครั้งถ้ายังขยับ)
  ทำตอนบูต, กดปุ่ม BOOT ที่ node, หรือ**กดปุ่มที่ gateway ค้าง 3 วินาที**
- ส่ง `NodePacket` ทุก 200 ms (มี `node_id`, `seq`, `flags` บอกว่า sensor ไหนอ่านได้จริง)
- Node B: FSR หัก offset ADC (~160 mV) + EMA (k = 0.4) → 0–100%
- หา channel ของ hotspot เอง และสแกนใหม่เมื่อส่งไม่ถึง gateway 15 ครั้งติด

### 3.2 Gateway: ตัดสินท่านั่ง
ทุก 100 ms คำนวณทุกแหล่ง แล้วนับเฉพาะแหล่งที่ **selector** เลือกไว้

| แหล่ง (bit) | ไม่ดีเมื่อ | ค่าเริ่มต้น |
|---|---|---|
| คอก้ม (1) | Node A ก้ม/เงยเกิน 25° | ✓ |
| ใกล้จอ (2) | HC-SR04 ใกล้กว่า 40 cm (median 5 ค่า) | ✓ |
| AI กล้อง (4) | AI บอกว่าไม่ดี (ผลเก่ากว่า 5 s ไม่นับ) | ✓ |
| นั่งเอียง (8) | สัดส่วน FSR1/(FSR1+FSR2) ต่างจากตอน calibrate > 0.30 | |
| เก้าอี้เอน/โยก (16) | Node B pitch หรือ roll เกิน 15° | |
| ที่มืด (32) | BH1750 < 50 lx | |

- **มีคนอยู่** = PIR ภายใน 30 s หรือ ultrasonic < 120 cm หรือ AI เห็นคน หรือ FSR รวม ≥ 10%
- **ยกธง** = มีคน และมีแหล่งที่เลือกบอกว่าไม่ดี **ต่อเนื่อง 5 วินาที** → ธงลงทันทีเมื่อกลับมาดี
- selector ตั้งจาก dashboard, เก็บใน NVS ของ gateway (รีบูตไม่หาย)
- node เงียบเกิน 3 s = offline (ไม่ส่งค่าเก่า, ไม่เอามาตัดสิน)

### 3.3 ความปลอดภัยของชิ้นส่วนที่ขยับ (ข้อ 4.3 / M7)
- **Manual stop**: กดปุ่ม → หยุดทันที ธงลงตำแหน่งปลอดภัย (10°) ไม่ยกอีกจนกว่าจะกดอีกครั้ง
- **Timeout**: servo ได้ PWM แค่ 700 ms ต่อการขยับ แล้วตัดสัญญาณ
- ISR ของปุ่มจดแค่เวลา งานทำใน loop (deferred) และกันหน้าสัมผัสเด้ง

| การกดปุ่ม | ผล |
|---|---|
| กดลง (ทำงานอยู่) | หยุดทันที, LED ติด, `gw_stop=1` |
| กดสั้น (หยุดอยู่) | ทำงานต่อ (นับ 5 s ใหม่) |
| กดค้าง 3 s | ส่ง `CMD_CALIBRATE` ไปทุก node (node ตอบ ACK, ส่งซ้ำเฉพาะตัวที่ยังไม่ตอบ สูงสุด 8 ครั้ง, node ทำครั้งเดียวต่อ `cmd_id`), ทำงานต่อเองหลัง 5 s และจำสัดส่วน FSR เป็นท่าอ้างอิง |

### 3.4 การสื่อสาร
| ลิงก์ | โปรโตคอล | รายละเอียด |
|---|---|---|
| Node → Gateway | ESP-NOW unicast 5 Hz | `NodePacket` 35 byte, version check, PDR จากช่องว่างของ `seq` |
| Gateway → Node | ESP-NOW unicast | `GatewayCommand` 7 byte; node รับเฉพาะจาก `GATEWAY_MAC` |
| Gateway → NETPIE | MQTT over TLS 8883 ทุก 1 s | `@shadow/data/update` (`{"data":{...}}`) → เก็บ Feed 30 วัน; ตรวจ cert ด้วย root CA ใน `include/netpie_ca.h` |
| Gateway → Laptop | UDP 4210 ทุก 1 s | JSON เดียวกับ shadow + `app`, `netpie`; broadcast และ unicast ถึง laptop ที่ส่ง hello มา |
| Laptop → Gateway | UDP 4211 | ผล AI `{"bad","p","present"}` ทุก 1 s, `{"hello":1}` หา gateway, `{"use":mask}` selector |
| Gateway → Discord | HTTPS webhook | FreeRTOS task แยก, ตรวจ cert ด้วย GTS Root R1/R4, ลองซ้ำ 3 ครั้ง |

hotspot Samsung บล็อก broadcast → laptop ส่ง hello แบบ unicast ไล่ทุก IP ใน /24 จนเจอ gateway (หรือใช้ `--gateway <IP>`)

**ฟิลด์ที่ gateway ส่ง** (ย่อ): `gw_dist_cm, gw_uptime_s, gw_motion, gw_present, gw_flag, gw_stop, gw_cal, gw_use, gw_why, ai_online, ai_bad, ai_p` และต่อ node (`a_`, `b_`): `online, seq, pdr, rssi, pitch, roll, gyro, lux/light, fsr1, fsr2`

### 3.5 แจ้งเตือน Discord (M6)
| เหตุการณ์ | กันข้อความรัว |
|---|---|
| 🟢 gateway เริ่มทำงาน + สาเหตุที่บูต (ไฟตก/crash/watchdog) | ครั้งเดียว |
| ⚠️ ธงขึ้น + สาเหตุที่เลือกใช้ (เช่น "ก้ม/เงย 26°") | ไม่เกิน 1 ครั้ง/นาที |
| ⏸️ หยุด / ▶️ ทำงานต่อ | สถานะต้องนิ่ง 2 s |
| 🎯 calibrate · ⚙️ เปลี่ยน selector | ทุกครั้ง |
| 🔌 node หลุด / ✅ กลับมา | หลุดต้องเงียบ 15 s, กลับมาต้องนิ่ง 2 s |

### 3.6 AI ท่านั่ง (M4)
- MediaPipe Pose Landmarker (pre-trained) → 20 feature ที่ไม่ขึ้นกับขนาดภาพ (ตำแหน่งหน้า/หูเทียบไหล่, มุมเอียง, ระยะ, ความลึก)
- RandomForest (150 ต้น) เทรนจากข้อมูลของกลุ่ม → เฉลี่ยความน่าจะเป็น 15 เฟรม, hysteresis 0.60 / 0.40
- **ภาพไม่ออกจากเครื่อง** ส่งแค่ตัวเลข; dashboard เปิดได้เฉพาะเครื่องนี้ (`--lan` = มือถือใน hotspot)
- ข้อมูลเทรน: 5 คน, good 7,342 / bad 6,947 แถว (นับแถวข้อมูลจาก CSV, เก็บเป็นพิกัด ไม่มีภาพ)

### 3.7 Dashboard
- **บน laptop** (`posture_ai.py run` → http://127.0.0.1:8000): ภาพกล้อง live + โครงร่าง, สถานะ 4 ช่อง, ค่าทุกเซนเซอร์,
  selector, กราฟย้อนหลัง 1/5/10 นาทีพร้อมแรเงาโซนเกินเกณฑ์ + ตาราง, สุขภาพระบบ (online/PDR/RSSI)
- **บน cloud**: Freeboard ของ NETPIE (ข้อ M5)

---

## 4. เทียบกับเกณฑ์ของโจทย์

| ข้อ | สถานะ | หลักฐาน |
|---|---|---|
| M1 เซนเซอร์ ≥ 5 ชนิด (node ≥ 2, gateway ≥ 2) | ✅ MPU6050, BH1750, FSR406 (node) · HC-SR04, PIR (gateway) | `src/node_a`, `src/node_b`, `src/gateway` |
| M2 actuator | ✅ servo SG90 ยกธง | `servo::` ใน gateway |
| M3 node → gateway | ✅ ESP-NOW | `include/packet.h` |
| M4 AI closed loop | ✅ AI → UDP → gateway ยกธง | `ai/posture_ai.py`, `local::` ใน gateway |
| M5 raw data บน cloud + dashboard | ✅ NETPIE Feed 30 วัน + Freeboard (+ dashboard บน laptop) | `netpie/device_schema.json` |
| M6 แจ้งเตือน | ✅ Discord | `notify::` ใน gateway |
| M7 safety | ✅ manual stop + servo timeout | `estop::`, `servo::HOLD_MS` |
| M8 Git ทุกคนมี commit | ⚠️ เช็กว่าทุกคนในกลุ่มมี commit ของตัวเอง | `git shortlog -sn` |
| Scalability | ✅ 2 physical node พร้อมกัน, node_id ในทุกข้อความ | 3 คะแนน |
| E2 Interrupt + deferred | ✅ PIR และปุ่มหยุด (ISR จดเวลา, ทำงานใน loop) | `onPir`, `estop::onEdge` |
| E8 driver ระดับ register | ✅ MPU6050, BH1750 ผ่าน I2C register โดยตรง | `mpu::`, `light::` ใน Node A |
| E1 FreeRTOS | ✅ Node A: 3 task (imu prio 3 / comms prio 2 / light prio 1) + queue mailbox + I2C mutex + event group | `namespace rtos` ใน Node A |
| E5 Security | ✅ MQTT over TLS 8883 + ตรวจ cert + credentials, ไม่มี secret ใน repo (CI สแกน) | `include/netpie_ca.h` |
| E6 OTA | ✅ gateway อัปโหลดผ่าน Wi-Fi มีรหัสผ่าน (ทดสอบแล้ว 29 พ.ย.) | `namespace ota`, `[env:gateway_ota]` |
| E4 Reliable comm | ✅ ACK ของคำสั่ง calibrate (ส่งซ้ำเฉพาะ node ที่ยังไม่ตอบ) + store-and-forward ขึ้น NETPIE ด้วย `@shadow/batch/update` ลบเมื่อได้ ACK | `CommandAck`, `estop::serviceCommand`, `backlog::` |
| E3, E7 | ❌ ยังไม่ได้ทำ | low power, AI บน MCU |

---

## 5. ค่าที่วัดได้จริง (รอบทดสอบสั้น 29 พ.ย.)

> ตัวเลขจากการทดสอบไม่กี่นาที ใช้เป็นจุดเริ่ม — ข้อ Quantitative Metrics ต้องวัดซ้ำหลายรอบและรายงาน mean / min / max

| Metric | ค่า | วิธีวัด |
|---|---|---|
| PDR Node A → gateway | 100% (240/240, 284/284 packet) | ตัวนับ `sent ok/fail` ที่ node + `a_pdr` จากช่องว่าง seq |
| PDR Node B → gateway | 100% (300/300 packet) | เหมือนข้างบน |
| AI latency ต่อเฟรม | mean 41 ms (24–136 ms, p95 53 ms, n = 682) | `Latency` ใน `posture_ai.py` (pose + model) |
| AI fps | ~21–31 fps (เปิด dashboard ไม่ทำให้ช้าลง: 25 vs 21 fps) | ค่า fps ใน log |
| AI accuracy | 91.2% (held-out 20% ท้ายของทุก session) · คนที่ไม่เคยเห็น เฉลี่ย 73.1% (52.4–83.4%) | `posture_ai.py train` → `ai/model/metrics.json` |
| AI → ธงขึ้น | 5.0 s ตามที่ออกแบบ (AI BAD 12.4 s → ธง 17.4 s) | Serial ของ gateway |
| คำสั่ง calibrate gateway → node | ACK กลับมาใน 22 ms (ครั้งแรก ไม่ต้องส่งซ้ำ), calibrate เสร็จ +2.1–2.4 s | Serial 3 บอร์ดพร้อมกัน |
| Discord | HTTP 204 ทุกข้อความ, ~3.5 s/ข้อความ | log `[NOTIFY] Discord OK` |
| IMU ของ Node A (E1) | รอบห่างสูงสุด 10.0 ms (ตั้งไว้ 10 ms); ระหว่างสแกน channel 6.6 s ยัง ≤ 10.7 ms | `imu max gap` ใน Serial ของ Node A |
| ต่อ NETPIE แบบ TLS (E5) | ~1.3 s ตอนบูต | Serial ของ gateway |
| Store-and-forward (E4) | NETPIE หลุด 45 s (เชื่อมต่อขาด ๆ ติด ๆ): พักไว้ 6 ชุด ไม่หายเลยแม้ส่งค้างกลางทาง 8 ครั้ง, NETPIE ตอบ `total` 6 ช่วงเวลา 30 s ตรงกับที่เกิดจริง | `[SAF]` ใน Serial ของ gateway |

---

## 6. ข้อจำกัดที่รู้อยู่

- **สาย breadboard หลวม** (Node A I2C หลุดสลับกันระหว่างทดสอบ) → ต้องบัดกรี/ยึดก่อน demo
- **AI ใช้กับคน/ตำแหน่งกล้องใหม่ได้ไม่ดี** → ต้อง `collect` จากตำแหน่งกล้องจริงของคนที่ demo แล้ว `train`
- **FSR + R 10kΩ ขึ้น 100% ง่าย** ถ้านั่งแล้วเต็มทั้งสองแผ่น การตรวจ "นั่งเอียง" จะใช้ไม่ได้ → เปลี่ยน R เป็น 1–3.3 kΩ
- **ลิงก์ UDP ไม่มีการยืนยันตัวตน** ใครใน hotspot เดียวกันส่งผล AI / selector ปลอมได้ (แค่ยก/ลดธง) → ใช้ hotspot ของตัวเอง
- **ลิงก์ ESP-NOW และ UDP ไม่เข้ารหัส** (โจทย์ไม่บังคับสำหรับ node–gateway) ส่วน cloud เข้ารหัสแล้ว (E5)
- **ช่วง ~20 s แรกหลังบูต gateway** ปุ่มหยุดยังไม่ทำงาน (รอต่อ Wi-Fi ใน setup) — servo อยู่ตำแหน่งธงลง
- **ข้อมูลที่พักไว้ตอน NETPIE หลุดอยู่ใน RAM** (E4) เก็บได้ 10 นาที (ทุก 5 s) เกินนั้นทับตัวเก่าสุด, gateway รีบูตระหว่างหลุด = ข้อมูลที่พักไว้หาย
- เกณฑ์ "ที่มืด" 50 lx อาจต่ำ/สูงไปสำหรับห้องที่ demo → ปรับ `DARK_LUX` ใน `rules::`
