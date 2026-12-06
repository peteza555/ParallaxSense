# ParallaxSense — Checkpoint (PlatformIO)

```
Node A (ESP32: MPU6050 + BH1750) --ESP-NOW--> Gateway (ESP32: HC-SR04 + PIR + servo ธง) --MQTT--> NETPIE2020 --> Freeboard dashboard
```

> สรุประบบทั้งหมด + เทียบเกณฑ์: [docs/SYSTEM_SUMMARY.md](docs/SYSTEM_SUMMARY.md) · test case และผลทดสอบ: [docs/TEST_PLAN.md](docs/TEST_PLAN.md) · โจทย์และเกณฑ์ให้คะแนนจากอาจารย์: [docs/FINAL_PROJECT_SPEC_2026.pdf](docs/FINAL_PROJECT_SPEC_2026.pdf) · ไลบรารีที่ใช้: [Credits](#credits--ซอฟต์แวร์และข้อมูลอ้างอิงจากภายนอก)

สำหรับ workflow การส่ง contribution ดู [CONTRIBUTING.md](CONTRIBUTING.md)
วิธีเก็บข้อมูล AI ดู [ai/data/README.md](ai/data/README.md)

## โครงสร้าง

| Path | ทำอะไร |
|---|---|
| `platformio.ini` | env `gateway`, `node_a`, `node_b` (ESP32) และ `native` (unit test บนคอม) |
| `src/node_a/main.cpp` | Node A: driver MPU6050 / BH1750 ระดับ register, calibrate ท่านั่ง (ปุ่ม BOOT), pitch/roll, ส่ง ESP-NOW 5 Hz |
| `src/node_b/main.cpp` | Node B: MPU6050 gyro/accelerometer calibrate ท่านั่งเก้าอี้ / analog FSR 2 ตัว, pitch/roll, ส่ง ESP-NOW 5 Hz |
| `src/gateway/main.cpp` | Gateway: รับ ESP-NOW, อ่าน ultrasonic + PIR (interrupt), ยกธง servo, คำนวณ PDR, publish ขึ้น NETPIE ทุก 1 วินาที |
| `include/packet.h` | Message format node → gateway (ใช้ร่วมกันทั้งสองบอร์ด) |
| `include/secrets.h.example` | แม่แบบรหัส Wi-Fi / NETPIE / MAC ของ gateway |
| `netpie/device_schema.json` | Device Schema ของ NETPIE ให้เก็บค่าลง Feed (raw data สำหรับ M5) |
| `test/test_gateway/` | Unit test (Unity) ของ logic gateway |
| `.github/workflows/ci.yml` | CI: unit test + build firmware + สแกน secret |

## ติดตั้ง

1. VS Code → Extensions → ติดตั้ง **PlatformIO IDE**
2. **File → Open Folder** เลือกโฟลเดอร์นี้ (ครั้งแรกจะดาวน์โหลด ESP32 platform ใช้เวลาหลายนาที ต้องต่อเน็ต)
3. คัดลอก `include/secrets.h.example` เป็น `include/secrets.h` แล้วใส่ค่า Wi-Fi และ NETPIE
   ถ้าลืมขั้นนี้ build จะขึ้น `Missing include/secrets.h`

## ต่อสาย

**Node A**

| ขา | ESP32 |
|---|---|
| MPU6050 VCC / GND | 3V3 / GND |
| MPU6050 SDA / SCL | D21 / D22 |
| MPU6050 AD0 | GND (address 0x68) |
| BH1750 VCC / GND | 3V3 / GND |
| BH1750 SDA / SCL | D21 / D22 (ต่อขนานกับ MPU6050 ได้เลย) |
| BH1750 ADDR | ไม่ต่อ หรือ GND (address 0x23) |

BH1750 ส่งค่าเป็น lux ขึ้น dashboard ชื่อ `a_lux` — ถ้ายังไม่ได้ต่อ firmware จะลองหาใหม่ทุก 5 วินาที (เสียบทีหลังได้)

ใช้โมดูล LDR 3 ขาแทน BH1750: ตั้ง `LIGHT_BH1750=0`, `LIGHT_ENABLED=1` ใน `platformio.ini` แล้วต่อขาสัญญาณที่ D34
(VCC 3V3 ห้าม 5V; เอามือบังแล้วค่ากลับด้าน → `LIGHT_INVERT=1`) ค่าจะขึ้นเป็น `a_light` 0-100%

**Node B**

| ขา | ESP32 |
|---|---|
| MPU6050 VCC / GND | 3V3 / GND |
| MPU6050 SDA / SCL | D21 / D22 |
| MPU6050 AD0 | GND (address 0x68) |
| FSR 1 terminal | 3V3 |
| FSR 1 other terminal | D32 (ADC1), with 10 kΩ resistor from D32 to GND |
| FSR 2 terminal | 3V3 |
| FSR 2 other terminal | D33 (ADC1), with 10 kΩ resistor from D33 to GND |

FSR เป็นตัวต้านทานจึงไม่มีขั้ว; วงจรแบ่งแรงดันด้านบนทำให้แรงดัน ADC เพิ่มเมื่อกด FSR และจำกัดให้ไม่เกิน 3.3 V.
ส่งค่าแรงดันที่ normalize เป็น 0-100% ไปที่ dashboard `b_fsr1` และ `b_fsr2` (ไม่ใช่หน่วยแรง/น้ำหนักที่ calibrate แล้ว).
ตั้ง `FSR1_PIN`, `FSR2_PIN`, `FSR_FULL_SCALE_MV`, และ `FSR_INVERT` ใน `[env:node_b]` ของ `platformio.ini`.
MPU6050 ให้ทั้ง accelerometer และ gyroscope สำหรับคำนวณ pitch/roll กับ gyro magnitude.

**Gateway** (ทุกขาอยู่ฝั่งเดียวกับ VIN; VIN/GND ใช้ร่วมกันผ่านราง breadboard)

| อุปกรณ์ | ขาอุปกรณ์ | ESP32 |
|---|---|---|
| HC-SR04 | VCC / GND | VIN (5V, ต้องเสียบ USB) / GND |
| HC-SR04 | TRIG | D14 |
| HC-SR04 | ECHO | ผ่าน R 1kΩ ไป D13 และจาก D13 ผ่าน R 2kΩ ลง GND (ECHO ออก 5V ต้องแบ่งแรงดัน) |
| PIR HC-SR501 | VCC / GND | VIN / GND |
| PIR HC-SR501 | OUT | D27 (OUT เป็น 3.3V ต่อตรงได้) — jumper ที่ H, หมุน Time ไปน้อยสุด |
| Servo SG90 | แดง / น้ำตาล | VIN / GND |
| Servo SG90 | ส้ม (สัญญาณ) | D26 |
| ปุ่มหยุด (โมดูลปุ่ม 3 ขา) | VCC / GND | 3V3 (ห้าม VIN) / GND |
| ปุ่มหยุด (โมดูลปุ่ม 3 ขา) | OUT | D25 — ไม่ต้องใส่ R (โมดูลมี pull-up อยู่แล้ว) |

ถ้า ESP32 รีเซ็ตตอน servo หมุน (ไฟ USB ตก) ให้ใส่ตัวเก็บประจุ 470-1000 µF คร่อม VIN-GND ใกล้ servo

ธงจะยกขึ้นเมื่อ **มีคนอยู่** (PIR เห็นการเคลื่อนไหวภายใน 30 s, ultrasonic < 120 cm หรือ AI เห็นคน) และ
**ก้ม/เงยเกิน 25°**, **ใกล้จอ < 40 cm** หรือ **AI จากกล้องบอกว่าท่าไม่ดี** ต่อเนื่อง 5 วินาที — ปรับค่าได้ที่ต้น `src/gateway/main.cpp`

**เลือกข้อมูลที่ใช้ตัดสินท่านั่ง (selector)** — ติ๊กเลือกในหน้า dashboard บน laptop, gateway จำไว้ใน NVS (รีบูตไม่หาย)

| ตัวเลือก | ไม่ดีเมื่อ | ค่าเริ่มต้น |
|---|---|---|
| คอก้ม (Node A IMU) | ก้ม/เงยเกิน 25° | ✓ |
| ใกล้จอ (HC-SR04) | ใกล้กว่า 40 cm | ✓ |
| AI กล้อง | AI บอกว่าท่าไม่ดี | ✓ |
| นั่งเอียง (Node B FSR) | สัดส่วนน้ำหนัก FSR1/(FSR1+FSR2) ต่างจากตอน calibrate เกิน 0.30 | |
| เก้าอี้เอน/โยก (Node B IMU) | pitch หรือ roll เกิน 15° | |
| ที่มืด (Node A BH1750) | แสงน้อยกว่า 50 lx | |

- ทุกแหล่งคำนวณและส่งเสมอ: `gw_why` = แหล่งที่ตอนนี้บอกว่าไม่ดี, `gw_use` = แหล่งที่เลือกใช้ (bitmask 1/2/4/8/16/32 ตามลำดับตาราง)
- FSR รวมกันเกิน 10% = มีคนนั่ง (นับเป็น "มีคน" ด้วย) — ใช้สัดส่วนจึงไม่ต้องกดถึง 100%
- กดค้าง 3 วินาทีที่ gateway (calibrate) จะจำสัดส่วนน้ำหนักซ้าย/ขวาตอนนั่งตรงไว้เป็นท่าอ้างอิงของ "นั่งเอียง"
- เปลี่ยน selector แล้ว Discord แจ้ง ⚙️ ว่าตอนนี้ใช้อะไรตัดสิน และข้อความธงขึ้นบอกเฉพาะสาเหตุที่เลือกใช้

**ปุ่มหยุดที่ gateway** (ทำตามข้อ 4.3 ของโจทย์: ชิ้นส่วนที่ขยับต้องหยุดได้ — มีทั้ง manual stop และ timeout ตัด PWM servo หลัง 0.7 s)

| การกด | ผล |
|---|---|
| กดลง ตอนทำงานปกติ | หยุดทันที: ธงลง ตัด PWM servo ไม่ยกธงอีก, LED บนบอร์ด (D2) ติดค้าง, `gw_stop=1` |
| กดสั้น ตอนหยุดอยู่ | ทำงานต่อ (เริ่มนับ 5 วินาทีใหม่) |
| กดค้าง 3 วินาที | ส่งคำสั่ง calibrate ไป Node A/B ทาง ESP-NOW (นั่งตัวตรงนิ่ง ๆ) LED กระพริบ `gw_cal=1` แล้วทำงานต่อเองหลัง 5 วินาที |

gateway จำ MAC ของแต่ละ node จาก packet ที่รับ แล้วส่ง `GatewayCommand` (ใน `include/packet.h`) กลับไป
node รับเฉพาะจาก `GATEWAY_MAC` และทำครั้งเดียวต่อ `cmd_id` (node ตอบ ACK กลับ gateway ส่งซ้ำเฉพาะตัวที่ยังไม่ตอบ สูงสุด 8 ครั้ง — E4) — ปุ่ม BOOT ที่ node ยังใช้ calibrate ได้เหมือนเดิม

## ตั้งค่า NETPIE2020

1. https://portal.netpie.io → สร้าง Project → Device Group → Device ชื่อ `parallaxsense-gw`
2. copy **Client ID / Token / Secret** ไปใส่ `include/secrets.h`
3. แท็บ **Schema** → วางเนื้อหา `netpie/device_schema.json` แล้ว Save
4. **Dashboard (Freeboard)** — import ไฟล์สำเร็จรูป `netpie/dashboard.json` (28 widget: สถานะระบบ, Node A/B, AI, กราฟย้อนหลังจาก Feed)
   1. Console → **Dashboard** → **Create** → ตั้งชื่อ → SAVE → กดเข้า dashboard
   2. **Setting** → **Add device** → Device = `parallaxsense-gw`, **Alias = `parallaxsense-gw`** (ค่าตั้งต้น ไม่ต้องแก้),
      Privileges = **Read Shadow** + **Read Feed** → SAVE
   3. เมนู **⋮** → **Import** → เลือก `netpie/dashboard.json` → กด **Save** (ไม่มี autosave)
   4. กราฟตั้งไว้ย้อนหลัง 1 วัน ปรับช่วงได้ที่ปุ่มตั้งค่าของแต่ละกราฟ
   แก้ดีไซน์ที่ `tools/netpie_dashboard.py` แล้วรัน `ai/.venv/Scripts/python tools/netpie_dashboard.py` สร้างไฟล์ใหม่

## แจ้งเตือน Discord (M6)

1. Discord → ห้องที่จะให้แจ้ง → **Edit Channel → Integrations → Webhooks → New Webhook → Copy Webhook URL**
2. ใส่ใน `include/secrets.h` → `#define DISCORD_WEBHOOK_URL "https://discord.com/api/webhooks/..."` (ห้าม commit; ปล่อย `""` = ปิด)

gateway ส่งเองผ่าน HTTPS (ตรวจ cert ด้วย root CA ของ Google Trust Services ที่ฝังใน firmware) ใน FreeRTOS task แยก
loop แค่ใส่ข้อความลง queue จึงไม่สะดุดตอนต่อ TLS (~3 วินาทีต่อข้อความ) ถ้าเน็ตหลุดจะรอแล้วส่งต่อ ลองซ้ำ 3 ครั้งถ้า Discord ตอบ error

| เหตุการณ์ | เงื่อนไขกันข้อความรัว |
|---|---|
| 🟢 gateway เริ่มทำงาน + สาเหตุที่บูต (เสียบไฟ / ไฟตก brownout / crash / watchdog) | ครั้งเดียวตอนบูต |
| ⚠️ ธงเตือนขึ้น พร้อมสาเหตุ (ก้มกี่องศา / ใกล้จอกี่ cm / AI) | ไม่เกิน 1 ครั้งต่อนาที |
| ⏸️ หยุดด้วยปุ่ม / ▶️ กลับมาทำงาน | สถานะต้องนิ่ง 2 วินาที (กดเล่นไปมาไม่ส่ง) |
| 🎯 สั่ง calibrate ทุก node | ทุกครั้งที่กดค้าง 3 วินาที |
| 🔌 node ขาดการเชื่อมต่อ / ✅ เชื่อมต่อแล้ว | หลุดต้องเงียบ 15 วินาที, กลับมาต้องนิ่ง 2 วินาที |

Serial จะขึ้น `[NOTIFY] Discord OK (HTTP 204 ...)` เมื่อส่งสำเร็จ

## Upload

เสียบบอร์ดทีละตัว (หรือใส่ `upload_port` ของแต่ละ env ใน `platformio.ini` ถ้าเสียบพร้อมกัน)

1. **Gateway ก่อน**: แถบล่างของ VS Code เลือก `env:gateway` → Upload → Serial Monitor
   จะเห็นบรรทัด `#define GATEWAY_MAC {0x..., ...}` ให้ copy ไปแทนบรรทัด `GATEWAY_MAC` ใน `include/secrets.h`
2. **Node A**: เลือก `env:node_a` → Upload → Serial Monitor
3. **Node B**: เลือก `env:node_b` → Upload → Serial Monitor

หรือใช้คำสั่ง:
```bash
pio run -e gateway -t upload && pio device monitor -e gateway
pio run -e node_a  -t upload && pio device monitor -e node_a
pio run -e node_b  -t upload && pio device monitor -e node_b
```

Serial ของ gateway ควรเห็นประมาณนี้:
```
[WiFi] OK ip=172.20.10.3 channel=6 rssi=-41
[NOW] ready, waiting for nodes ...
[RX] node A seq=35 pitch=-21.4 roll=2.0 gyro=1.3 light=100% rssi=-38 PDR=100.0%
[MQTT] published #12 {"data":{"gw_dist_cm":48.6,"gw_uptime_s":14,"a_online":1,...}}
```

## AI ท่านั่ง (USB webcam บน laptop)

USB webcam หนีบกลางขอบบนจอ ให้เห็นหัว + ไหล่ทั้งสองข้าง, แสงมาจากด้านหน้า
MediaPipe Pose (pre-trained) หาจุดบนร่างกาย → RandomForest ที่เทรนจากข้อมูลของผู้ใช้เองตัดสิน good/bad
ส่งแค่ผลลัพธ์ขึ้น NETPIE (`@msg/ai` และ shadow `ai_bad`, `ai_conf`) ไม่ส่งภาพ

```bash
python -m venv ai/.venv
ai/.venv/Scripts/python -m pip install -r ai/requirements.txt     # macOS/Linux: ai/.venv/bin/python

ai/.venv/Scripts/python ai/posture_ai.py cams            # หา index กล้อง (ใช้กับ --cam N)
ai/.venv/Scripts/python ai/posture_ai.py check           # กล้อง + MediaPipe ใช้ได้ไหม
ai/.venv/Scripts/python ai/posture_ai.py collect good    # นั่งตรง 60 วินาที
ai/.venv/Scripts/python ai/posture_ai.py collect bad     # ก้ม / ห่อไหล่ / เอียง / ชิดจอ 60 วินาที
ai/.venv/Scripts/python ai/posture_ai.py train           # accuracy + confusion matrix -> ai/model/metrics.json
ai/.venv/Scripts/python ai/posture_ai.py run             # ใช้งานจริง (q / ESC ออก)
```

- 1 รอบที่อัด = 1 ไฟล์ `ai/data/<ชื่อ git>/<เวลา>-good|bad.csv` (ข้อมูลเป็นพิกัดจุดบนร่างกาย ไม่มีภาพ)
- `train` ใช้ข้อมูลทุกคนใน `ai/data/` และถ้ามี 2 คนขึ้นไปจะบอก accuracy กับ "คนที่โมเดลไม่เคยเห็น" ด้วย

**ช่วยกันเก็บข้อมูล** (ทุกคนในกลุ่ม แต่ละคนอยู่ในโฟลเดอร์ของตัวเอง push พร้อมกันไม่ conflict):
```bash
git pull
ai/.venv/Scripts/python ai/posture_ai.py collect good      # 60 วินาที x 2 รอบ
ai/.venv/Scripts/python ai/posture_ai.py collect bad       # ก้ม / ห่อไหล่ / เอียง / ชิดจอ อย่างละ ~15 วินาที
git add ai/data/<ชื่อตัวเอง>/ && git commit -m "AI data: <ชื่อ>" && git push
```
ใครจะใช้งาน `run` ก็ `git pull` แล้ว `train` บนเครื่องตัวเอง (ไฟล์โมเดล `.joblib` และ `metrics.json` ไม่ขึ้น git)
- accuracy วัดจาก 20% ท้ายของแต่ละ session (ไม่สุ่มแบ่ง เพราะเฟรมติดกันเหมือนกันมาก จะได้ค่าสูงเกินจริง)
- ย้ายกล้อง/เปลี่ยนคน → collect + train ใหม่
- ส่งขึ้น NETPIE: สร้าง device `parallaxsense-ai` ใน Group เดียวกับ gateway, วาง `netpie/ai_device_schema.json`
  ในแท็บ Schema, คัดลอก `ai/.env.example` เป็น `ai/.env` แล้วใส่ key (ไฟล์นี้ไม่ขึ้น git)
- Gateway รับผล AI ทาง Wi-Fi (UDP) หรือ `@msg/ai`: AI บอกว่าท่าไม่ดีต่อเนื่อง 5 วินาที → ยกธง (closed loop, M4)
  ถ้าไม่ได้ยิน AI เกิน 5 วินาที (ปิด laptop) gateway ตัดผล AI ออกแล้วใช้ IMU + ultrasonic ต่อตามปกติ
  shadow ของ gateway มี `ai_online` / `ai_bad` ให้ dashboard ใช้ datasource เดียว

### Dashboard บน laptop (ภาพกล้อง + ข้อมูลทุก node)

`posture_ai.py run` เปิด dashboard ให้เองที่ **http://127.0.0.1:8000** (ไม่ต้องติดตั้งอะไรเพิ่ม)

- ภาพกล้อง live พร้อมโครงร่าง + ผล AI, สถานะ (ท่านั่ง / ธง / ระบบหยุด-calibrate / มีคน), มุมคอ, ระยะจากจอ,
  แรงกดเบาะ FSR, ความสว่าง, กราฟย้อนหลัง 1/5/10 นาทีพร้อมพื้นที่ "เกินเกณฑ์", ตารางสุขภาพ node (online, PDR, RSSI)
- **laptop กับ gateway คุยกันตรงทาง Wi-Fi (UDP) ใน hotspot เดียวกัน ไม่ต้องมี device NETPIE ของ laptop / `ai/.env`**
  - gateway ส่ง JSON ชุดเดียวกับ shadow ทุก 1 วินาที (UDP 4210) แบบ broadcast และ unicast ถึง laptop ที่เคยคุยด้วย
  - laptop ส่งผล AI ไปที่ gateway (UDP 4211) -> ยกธง (closed loop M4) และ gateway ใส่ `ai_bad` / `ai_p` ขึ้น NETPIE ให้ (M5)
  - หากันเอง: hotspot มือถือหลายรุ่น (เช่น Samsung) บล็อก broadcast laptop จึงส่ง `{"hello":1}` ไล่ทุก IP ในวง /24 จนเจอ
    ถ้ายังไม่เจอ ใช้ `run --gateway <IP>` (IP ขึ้นใน Serial ของ gateway ตอนบูต)
  - Windows Firewall ถาม Python ครั้งแรก -> กด Allow (hotspot มักเป็นเครือข่าย Public)
  - ใครอยู่ใน hotspot เดียวกันก็ส่งผล AI ปลอมเข้า gateway ได้ (แค่ยก/ลดธง) ใช้กับ hotspot ของตัวเอง
  - มี `ai/.env` ก็ยังส่งขึ้น NETPIE `@msg/ai` ได้ตามเดิม (ไม่บังคับ)
- **ภาพไม่ออกจากเครื่อง**: ค่าเริ่มต้นเปิดได้เฉพาะเครื่องนี้ ถ้าจะเปิดจากมือถือใน hotspot เดียวกันใช้ `run --lan`
  (ทุกคนในวง Wi-Fi นั้นจะเปิดดูภาพกล้องได้ ใช้กับ hotspot ของตัวเองเท่านั้น)
- ตัวเลือก: `--port 8080`, `--no-dash`; ธีมสว่าง/มืดตามเครื่อง หรือกดปุ่ม "สลับธีม"
- Freeboard ของ NETPIE ยังใช้ได้ตามเดิม (dashboard บน cloud ตามข้อ M5)

## แก้ปัญหาที่เจอบ่อย

| อาการ | สาเหตุที่น่าจะเป็น |
|---|---|
| Upload ขึ้น `Failed to connect to ESP32` | กดปุ่ม BOOT ค้างไว้ตอนขึ้น `Connecting...`; หรือยังไม่ได้ลง driver CP210x / CH340 |
| หาพอร์ตไม่เจอ | สาย USB เป็นแบบชาร์จอย่างเดียว ลองเปลี่ยนสาย |
| Node ขึ้น `SSID not found` | Hotspot ปิด หรือเป็น 5 GHz (iPhone เปิด *Maximize Compatibility*) |
| Node `sent fail` ตลอด | `GATEWAY_MAC` ผิด หรือ gateway ยังต่อ Wi-Fi ไม่ได้ |
| `[MQTT] FAIL rc=4` หรือ `rc=5` | Client ID / Token / Secret ผิด |
| `[I2C] MPU6050 FAIL` | SDA/SCL สลับ, ไม่ได้ต่อ 3V3, ขา header ไม่ได้บัดกรี |
| ไม่มี `gw_dist_cm` ใน payload | TRIG/ECHO สลับ, ไม่ได้จ่าย 5V, วัตถุใกล้กว่า 2 cm |
| `BH1750 not found` / `light=n/a` | SDA/SCL ไม่ได้ต่อร่วมกับ MPU6050 ที่ D21/D22 หรือไม่ได้จ่าย 3V3 |
| `PIR=0` ตลอด | OUT ไม่ได้อยู่ D27, หรือ PIR ยังอุ่นเครื่องไม่เสร็จ (รอ ~1 นาทีหลังจ่ายไฟ) |
| ESP32 รีเซ็ตตอนธงขยับ | ไฟ USB ไม่พอ ใส่ C 470-1000 µF คร่อม VIN-GND หรือแยกไฟ 5V ให้ servo (GND ต่อร่วมกัน) |

## Tests และ CI

```bash
pio test -e native     # unit test logic ของ gateway: PDR, online/offline, JSON ที่ส่งขึ้น NETPIE
```

ทุกครั้งที่ push, GitHub Actions จะรัน unit test, build firmware ทั้งสองบอร์ด และสแกนหา secret ที่หลุดเข้า git

## Embedded Engineering Depth (E1–E8)

| ข้อ | ทำอะไร | ดูที่ |
|---|---|---|
| **E1** FreeRTOS | Node A แยกเป็น 3 task: `imu` prio 3 (10 ms), `comms` prio 2 (200 ms), `light` prio 1 (200 ms) สื่อสารด้วย queue แบบ mailbox, mutex ของสาย I2C, event group สั่ง calibrate | `namespace rtos` ใน `src/node_a/main.cpp` |
| **E2** Interrupt | PIR และปุ่มหยุด: ISR จดแค่เวลา งานทำใน loop | `onPir`, `estop::onEdge` ใน gateway |
| **E4** Reliable comm | (1) คำสั่ง calibrate: node ตอบ `CommandAck` gateway ส่งซ้ำเฉพาะตัวที่ยังไม่ตอบทุก 250 ms สูงสุด 8 ครั้ง (2) store-and-forward: NETPIE หลุด → เก็บ snapshot ทุก 5 s ใน RAM (120 ช่อง = 10 นาที) ต่อได้ → ส่งย้อนหลังผ่าน `@shadow/batch/update` พร้อมเวลาจริง ลบเมื่อ NETPIE ตอบ ACK ครบเท่านั้น | `CommandAck` ใน `packet.h`, `estop::serviceCommand`, `namespace backlog` |
| **E5** Security | MQTT over TLS พอร์ต **8883** ตรวจ cert ด้วย root CA ที่ฝังไว้ + Client ID/Token/Secret, secret อยู่ใน `secrets.h` (.gitignore) + CI สแกน secret | `include/netpie_ca.h`, `MQTT_PORT` |
| **E6** OTA | gateway อัปเดต firmware ผ่าน Wi-Fi มีรหัสผ่าน | `namespace ota`, `[env:gateway_ota]`, `tools/ota_auth.py` |
| **E8** Driver | MPU6050 และ BH1750 เขียนเองระดับ register ผ่าน I2C | `namespace mpu`, `namespace light` ใน Node A |

**OTA (E6) ใช้ยังไง**
1. ตั้ง `OTA_PASSWORD` ใน `include/secrets.h` แล้ว upload gateway ผ่าน USB ครั้งแรก (Serial ขึ้น `[OTA] ready`)
2. ครั้งแรกถ้า Windows Firewall เด้งถาม Python ให้กด **Allow** (บอร์ดต้องเชื่อมกลับมาดึงไฟล์จาก laptop)
   ถ้าไม่เด้งแล้วขึ้น `No response from device` ให้เปิดเฉพาะพอร์ตนี้ด้วย PowerShell แบบ **Run as administrator**:
   ```powershell
   New-NetFirewallRule -DisplayName "PlatformIO OTA 45678" -Direction Inbound -Protocol TCP -LocalPort 45678 -Action Allow
   ```
3. `pio run -e gateway_ota -t upload` (หา `parallaxsense-gw.local` ไม่เจอ → `--upload-port <IP จาก Serial>`)
   รหัสอ่านจาก `secrets.h` เอง ระหว่างอัปเดตธงลงและ servo ถูกตัด

**E4 ดูผลยังไง**
- กดปุ่ม gateway ค้าง 3 s → Serial ของ gateway ขึ้น `[CAL] node A ACK (try 1, ... ms)` ทุก node ที่ตอบ
  ถอดไฟ node ตัวหนึ่งก่อนกด → ขึ้น `[CAL] node B NO ACK after 8 tries` แทน (ไม่ส่งไม่รู้จบ)
- ปิดเน็ตมือถือ (hotspot ยังเปิด) ~30 s → `[SAF] NETPIE offline -> stored ...` และ dashboard บน laptop ขึ้นจำนวนที่พักไว้
  เปิดเน็ตกลับ → `[SAF] sent N stored record(s) ...` แล้ว `[SAF] NETPIE ACK: N record(s) stored (span 30 s), 0 left`
  กราฟ feed บน NETPIE มีข้อมูลช่วงที่หลุดครบ ตามเวลาที่เกิดจริง
- ข้อมูลจาก node → gateway ไม่ส่งซ้ำ: ค่าท่านั่งส่งใหม่ทุก 200 ms ค่าเก่าที่หล่นไม่มีประโยชน์แล้ว (ใช้ ACK ของ ESP-NOW + seq วัด PDR พอ)
- ข้อจำกัด: buffer อยู่ใน RAM ไฟดับ/รีบูตระหว่างหลุด = ข้อมูลที่พักไว้หาย, ส่งแบบ at-least-once (ถ้า ACK หล่น อาจได้ข้อมูลซ้ำที่เวลาเดียวกัน)

ยังไม่ได้ทำ: E3 (low power), E7 (AI บน MCU)

## Credits / ซอฟต์แวร์และข้อมูลอ้างอิงจากภายนอก

โค้ดใน `src/`, `include/`, `ai/`, `tools/`, `test/` และแบบกล่องใน `hardware/` กลุ่มเขียนเอง ส่วนที่ใช้ของคนอื่นมีดังนี้

**Firmware (ESP32)**

| ใช้อะไร | ใช้ทำอะไร | License |
|---|---|---|
| [Arduino-ESP32 core](https://github.com/espressif/arduino-esp32) (Espressif) | `WiFi`, `WiFiClientSecure`, `HTTPClient`, `Wire`, `Preferences`, `ArduinoOTA`, ESP-NOW / `esp_wifi` จาก ESP-IDF | LGPL-2.1 / Apache-2.0 |
| [PubSubClient](https://github.com/knolleary/pubsubclient) (Nick O'Leary) | MQTT client ต่อ NETPIE | MIT |
| [PlatformIO](https://platformio.org) + [Unity](https://github.com/ThrowTheSwitch/Unity) | build, upload, OTA (`espota`) และ unit test (`pio test -e native`) | Apache-2.0 / MIT |
| Root CA สาธารณะสำหรับตรวจ cert ของ TLS | NETPIE (`include/netpie_ca.h`: USERTrust RSA, Sectigo R46) จาก [Mozilla CA bundle (certifi)](https://github.com/certifi/python-certifi) · Discord (`DISCORD_ROOT_CA` ใน gateway: GTS Root R1/R4) จาก [Google Trust Services](https://pki.goog/repository/) | cert สาธารณะ |

ไดรเวอร์ MPU6050 และ BH1750 (E8) เขียนเองจาก datasheet / register map ของผู้ผลิต: *MPU-6000/MPU-6050 Register Map and Descriptions* (InvenSense) และ *BH1750FVI datasheet* (ROHM)

**AI และ dashboard บน laptop** (`ai/requirements.txt`)

| ใช้อะไร | ใช้ทำอะไร | License |
|---|---|---|
| [MediaPipe](https://github.com/google-ai-edge/mediapipe) + โมเดล Pose Landmarker (lite) ของ Google | หาจุดโครงร่างร่างกายจากภาพกล้อง (โมเดลดาวน์โหลดตอนรัน ไม่ได้อยู่ใน repo) | Apache-2.0 |
| [scikit-learn](https://scikit-learn.org) | RandomForest จำแนกท่านั่ง (เทรนเองจากข้อมูลใน `ai/data/`) | BSD-3-Clause |
| [OpenCV](https://opencv.org), [NumPy](https://numpy.org), [joblib](https://joblib.readthedocs.io) | อ่านกล้อง / วาดภาพ, คำนวณ, บันทึกโมเดล | Apache-2.0 / BSD-3-Clause |
| [Eclipse Paho MQTT](https://github.com/eclipse/paho.mqtt.python) | ส่งผล AI ขึ้น NETPIE | EPL-2.0 / EDL-1.0 |

หน้า dashboard (`ai/dashboard/index.html`) เขียนเองทั้งหมด ไม่ใช้ไลบรารีภายนอก (กราฟเป็น SVG เขียนเอง)

**Cloud / แจ้งเตือน / ฮาร์ดแวร์**

- [NETPIE2020](https://netpie.io) (NECTEC): MQTT broker, Feed เก็บ raw data และ Freeboard dashboard
- [Discord Webhooks](https://discord.com/developers/docs/resources/webhook): แจ้งเตือน
- [OpenSCAD](https://openscad.org): ใช้ออกแบบกล่อง `.scad` → `.stl`

**เครื่องมือ AI ที่ใช้ช่วยพัฒนา:** Claude Code (Anthropic) ช่วยเขียน / รีวิวโค้ดและเอกสาร (รายละเอียดว่าใช้กับส่วนไหนอยู่ในรายงาน ตามข้อ 4.6 ของโจทย์)
