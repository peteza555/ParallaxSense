# ParallaxSense — Test Plan และผลทดสอบ

ครอบคลุม 3 แบบตามเกณฑ์ Test Plan ของโจทย์: **ใช้งานปกติ**, **กรณีขอบ (edge case)** และ **ความล้มเหลว (failure)**
ระบบดูได้ที่ [SYSTEM_SUMMARY.md](SYSTEM_SUMMARY.md)

**สถานะผล**: ✅ ผ่าน (ระบุวันที่ทดสอบบนบอร์ดจริง) · 🧪 ผ่านเฉพาะ unit test ยังไม่ได้ลองบนบอร์ด · ⏳ ยังไม่ได้ทดสอบ · ❌ ไม่ผ่าน

**เครื่องมือที่ใช้**: Serial ของแต่ละบอร์ด (`pio device monitor -e <env>`), หน้า dashboard, ห้อง Discord, Freeboard ของ NETPIE

---

## 1. Unit test อัตโนมัติ (33 test)

```bash
pio test -e native      # รันบนคอม ไม่ต้องมีบอร์ด (Arduino/ESP-IDF ถูกแทนด้วย stub ใน test/stubs/)
```
CI (`.github/workflows/ci.yml`) รันทุกครั้งที่ push พร้อม build firmware ทั้ง 3 บอร์ดและสแกน secret
ผลล่าสุด: **33/33 ผ่าน** (29 พ.ย. 2026)

| กลุ่ม | Test (`test/test_gateway/test_main.cpp`) | ตรวจอะไร |
|---|---|---|
| ข้อมูล / cloud | `test_boot_publishes_gateway_fields_only` | JSON ตอนบูตตรงรูปแบบ |
| | `test_publishes_once_per_second_with_valid_json` | publish ทุก 1 s, JSON วงเล็บครบ, UDP ได้ข้อมูลชุดเดียวกัน |
| | `test_bh1750_lux_published_as_a_lux` | ค่า lux ส่งเป็น `a_lux` ไม่ใช่ `a_light` |
| PDR / node | `test_pdr_counts_gaps_and_ignores_duplicates` | seq หาย 2 ตัว + ซ้ำ 1 ตัว → PDR 80% |
| | `test_node_goes_offline_after_timeout` | เงียบเกิน 3 s → offline และไม่ส่งค่าเก่า |
| | `test_rejects_wrong_packet_version` | packet version ผิดไม่ถูกนับ |
| | `test_node_restart_and_missing_imu` | node รีสตาร์ต (seq เริ่มใหม่) + IMU อ่านไม่ได้ |
| ธง | `test_flag_rises_only_after_slouching_5s` | ก้ม 4 s ไม่ยก, เกิน 5 s ยก, ตัด PWM หลังขยับ |
| | `test_flag_drops_immediately_when_posture_ok` | นั่งดีแล้วธงลงทันที |
| | `test_too_close_raises_flag_without_node` | ใกล้จอยกธงได้แม้ไม่มี node |
| PIR (E2) | `test_pir_interrupt_marks_motion_for_hold_time` | ISR นับครั้งเดียวเมื่อสัญญาณเด้ง, ถือว่ามีคน 30 s |
| | `test_pir_level_polled_even_if_interrupt_missed` | ขอบ ISR หลุดยังอ่านระดับจาก loop ได้ |
| AI | `test_subscribes_to_ai_topic_on_connect` | subscribe `@msg/ai` และ `@private/#` (ACK ของ batch) |
| | `test_ai_bad_raises_flag_then_ignored_when_stale` | AI ไม่ดี 5 s → ธงขึ้น, AI เงียบ 5 s → ไม่เอามาคิด |
| | `test_ai_ignores_malformed_and_other_topics` | ข้อความเสีย / topic อื่นไม่ทำให้พัง |
| | `test_ai_over_udp_raises_flag_without_netpie` | ผล AI ทาง UDP ยกธงได้, ข้อความแปลกไม่พัง |
| | `test_laptop_hello_gets_unicast_when_broadcast_blocked` | hello → gateway ส่ง unicast, laptop เงียบ 15 s → เลิก |
| ปุ่มหยุด (M7) | `test_stop_button_lowers_flag_and_blocks_alert` | ธงขึ้นอยู่ กดแล้วลง, ไม่ยกอีกขณะหยุด |
| | `test_short_press_resumes_and_needs_5s_again` | กดอีกครั้งทำงานต่อ ต้องครบ 5 s ใหม่ |
| | `test_hold_3s_calibrates_all_nodes_then_resumes` | กดค้าง 3 s ส่ง CMD_CALIBRATE id เดียวซ้ำทุก 250 ms จนได้ ACK (ACK id เก่า / magic ผิดไม่นับ), ทำงานต่อหลัง 5 s |
| ACK (E4) | `test_calibrate_gives_up_after_max_tries_without_ack` | node ไม่ตอบ → ส่งครบ 8 ครั้งแล้วเลิก นับ `cmdNoAck`, ระบบทำงานต่อ |
| | `test_isr_catches_quick_tap_and_ignores_release_bounce` | แตะเร็วจับได้, เด้งตอนปล่อยไม่นับ |
| Discord (M6) | `test_boot_queues_discord_message` | ข้อความบูต + สาเหตุที่บูต |
| | `test_notify_json_escape` | escape `"` `\` และอักขระควบคุม, ภาษาไทยผ่าน |
| | `test_notify_flag_with_reason_once_per_minute` | บอกสาเหตุ, ไม่แจ้งซ้ำภายใน 1 นาที |
| | `test_notify_node_offline_after_15s_then_back` | หลุด 14 s ยังไม่แจ้ง, 15 s แจ้ง, กลับมาแจ้ง |
| | `test_notify_stop_only_after_state_settles` | กดเล่นไปมาไม่ส่งรัว |
| | `test_notify_calibrate_message` | แจ้ง calibrate / หยุด / ทำงานต่อ อย่างละครั้ง |
| Selector | `test_selector_default_ignores_seat_chair_dark` | แหล่งที่ไม่เลือกไม่ยกธง แต่ยังส่ง `gw_why` |
| | `test_selector_over_udp_enables_chair_and_persists` | ตั้งผ่าน UDP, ค่าเกินช่วงถูกปฏิเสธ, จำใน NVS ข้ามรีบูต |
| | `test_seat_lean_uses_calibrated_baseline` | นั่งเอียงเทียบท่าตอน calibrate |
| Store-and-forward (E4) | `test_store_and_forward_backfills_after_netpie_outage` | NETPIE ล่ม 30 s: พักทุก 5 s, UDP ยังส่ง, ต่อได้ส่ง batch พร้อม `ts` ย้อนหลังจริง, ไม่มี ACK 5 s ส่งซ้ำ, `total` ไม่ครบไม่ลบ, ACK ครบแล้วลบหมด |
| | `test_store_and_forward_ring_keeps_newest_when_full` | buffer เต็มทับตัวเก่าสุด, ถี่กว่า 5 s ไม่เก็บ |

---

## 2. ทดสอบบนบอร์ดจริง: ใช้งานปกติ

| ID | กรณี | ขั้นตอน | คาดหวัง | ผล |
|---|---|---|---|---|
| N-01 | บูตทั้งระบบ | เปิด hotspot, เสียบไฟ 3 บอร์ด (นั่งตรงนิ่ง ๆ) | Discord: 🟢 gateway เริ่มทำงาน, ✅ Node A, ✅ Node B ภายใน ~20 s | ✅ 29 พ.ย. |
| N-02 | Node ส่งข้อมูลถึง gateway | ดู Serial ของ node ~1 นาที | `sent ok` เพิ่ม 5/s, fail = 0 | ✅ 29 พ.ย. PDR 100% (A 284/284, B 300/300) |
| N-03 | คอก้ม → ธงขึ้น | ก้มคอเกิน 25° ค้าง > 5 s | ธงขึ้นที่ ~5 s, `slouch=1 flag=UP` | ✅ 29 พ.ย. |
| N-04 | ใกล้จอ → ธงขึ้น | เอามือ/หน้าเข้าใกล้ HC-SR04 < 40 cm ค้าง > 5 s | `close=1`, ธงขึ้นที่ ~5 s | 🧪 |
| N-05 | AI ไม่ดี → ธงขึ้น (closed loop) | รัน `posture_ai.py run`, นั่งท่าไม่ดีหน้ากล้อง | gateway `ai=BAD`, ธงขึ้นหลัง 5 s | ✅ 29 พ.ย. (AI BAD 12.4 s → ธง 17.4 s) |
| N-06 | กลับมานั่งดี → ธงลง | หลัง N-03/N-05 นั่งตรง | ธงลงทันที | ✅ 29 พ.ย. |
| N-07 | มีคน (PIR) | ขยับหน้า PIR | `motions` เพิ่ม, `present=1` | ✅ 29 พ.ย. |
| N-08 | Dashboard แสดงข้อมูลจริง | เปิด http://127.0.0.1:8000 | ภาพกล้อง, ค่าทุก node, จุด Gateway/NETPIE เขียว | ✅ 29 พ.ย. |
| N-09 | Cloud (M5) | เปิด Freeboard / Feed ของ NETPIE | ค่าอัปเดตทุก 1 s, ย้อนหลังได้ | ⏳ (log บอก `published` ทุก 1 s แต่ยังไม่ได้เปิด Feed ดู) |
| N-10 | Discord ธงขึ้น | ทำ N-03 | ⚠️ ข้อความพร้อมสาเหตุ อ่านได้ปกติ | ✅ HTTP 204 · ⏳ ตรวจข้อความในห้อง |
| N-11 | ปุ่มหยุด / ทำงานต่อ | กด 1 ครั้ง แล้วกดอีกครั้ง | `[STOP] stopped`, LED ติด → `resumed` | ✅ 29 พ.ย. |
| N-12 | กดค้าง calibrate | นั่งตรง กดปุ่มค้าง 3 s | Node A และ B `requested by gateway button`, ทำงานต่อเองหลัง 5 s | ✅ 29 พ.ย. (ได้รับภายใน 0.1 s) |
| N-13 | Selector | ติ๊กเพิ่มใน dashboard | `gw_use` เปลี่ยนภายใน ~1 s, Discord ⚙️ | ✅ 29 พ.ย. (7 → 31) |
| N-14 | FSR | ปล่อยว่าง, กดแผ่น 1, กดแผ่น 2 | ว่าง 0%, กดขึ้นเฉพาะแผ่นที่กด | ✅ 29 พ.ย. (0% / 100%, ไม่ข้ามกัน) |
| N-15 | ความสว่าง | บังแสง / ส่องไฟที่ BH1750 | lux เปลี่ยนตาม | ✅ 29 พ.ย. (6–957 lx) |
| N-16 | เก้าอี้เอน | เลือก "เก้าอี้เอน/โยก", เอนเก้าอี้ > 15° ค้าง 5 s | ธงขึ้น, สาเหตุ "เก้าอี้เอน" | 🧪 |
| N-17 | นั่งเอียง | นั่งตรง → calibrate → เลือก "นั่งเอียง" → เอียงตัว 5 s | ธงขึ้น, สาเหตุ "นั่งเอียง" | 🧪 |

## 3. กรณีขอบ (edge case)

| ID | กรณี | ขั้นตอน | คาดหวัง | ผล |
|---|---|---|---|---|
| E-01 | กดหยุดตอนธงขึ้นอยู่ | ทำให้ธงขึ้น แล้วกดปุ่ม | ธงลงทันที ไม่ขึ้นอีกจนกว่าจะกดปลด | 🧪 |
| E-02 | Calibrate ขณะขยับ | เสียบไฟ Node A ขณะถือบอร์ดขยับ | `moving -> try again` สูงสุด 5 รอบ แล้ว `WARN (was moving)` | ✅ 29 พ.ย. |
| E-03 | ไม่มีคน แต่เซนเซอร์บอกไม่ดี | ลุกจากเก้าอี้ ให้บอร์ดเอียงค้าง | ไม่ยกธง (`present=0`) | 🧪 |
| E-04 | ท่าไม่ดีสลับกับดี < 5 s | ก้ม 3 s / ตรง 1 s วนไปเรื่อย ๆ | ธงไม่ขึ้น (นับใหม่ทุกครั้ง) | ✅ 29 พ.ย. (AI สลับ BAD/ok ธงไม่ขึ้น) |
| E-05 | แตะปุ่มเร็วมาก / ปุ่มเด้ง | แตะปุ่มสั้นที่สุด | นับเป็น 1 ครั้งเสมอ | 🧪 |
| E-06 | ไม่ได้เลือกแหล่งไหนเลย | เอาติ๊กออกทั้งหมด | ธงไม่ขึ้น, Discord "ไม่ใช้อะไรเลย" | 🧪 |
| E-07 | ค่า selector ผิด | ส่ง `{"use":99}` หรือ POST ไม่ใช่ JSON | gateway ไม่รับ (ค่าเกินช่วง), dashboard ตอบ 400 / 404 | ✅ 29 พ.ย. (API) · 🧪 (gateway) |
| E-08 | hotspot บล็อก broadcast | ใช้ hotspot Samsung | laptop หา gateway ด้วย hello จนเจอ | ✅ 29 พ.ย. (เจอภายในไม่กี่วินาที) |
| E-09 | FSR ขึ้นเต็มเมื่อนั่ง | นั่งทับเต็มน้ำหนัก | ค่าไม่ควรเต็ม 100% ทั้งสองแผ่น | ⏳ (กดนิ้วก็ถึง 100% → อาจต้องลด R) |
| E-10 | ห้องมืดกว่าเกณฑ์ | ปิดไฟ | `gw_why` มีบิต 32; ธงขึ้นเฉพาะเมื่อเลือก "ที่มืด" | 🧪 |

## 4. ความล้มเหลว (failure)

| ID | กรณี | ขั้นตอน | คาดหวัง | ผล |
|---|---|---|---|---|
| F-01 | MPU6050 หลุด | ถอดสาย SDA ของ MPU บน Node A | `MPU6050 FAIL` / `read failing -> re-init`, gateway ไม่เอา pitch มาตัดสิน | ✅ 29 พ.ย. (เจอตอนสายหลวม) |
| F-02 | BH1750 หลุดแล้วเสียบกลับ | ถอดแล้วเสียบ BH1750 ตอนเครื่องเปิด | `light=n/a` → ลองใหม่ทุก 5 s → `BH1750 found` | ✅ 29 พ.ย. |
| F-03 | สาย I2C ถูกดึงลง (ต่อโมดูลผิด) | ต่อ BH1750 โดยไม่มี VCC | สแกนไม่เจออะไร, MPU FAIL (ช่วยไล่สาย) | ✅ 29 พ.ย. (สังเกตได้) |
| F-04 | R ของ FSR หลุด | ถอด R 10kΩ ลง GND | ค่าลอยแกว่งทั้งที่ไม่กด → ใช้เป็นอาการวินิจฉัย | ✅ 29 พ.ย. (สังเกตได้) |
| F-05 | Gateway รีบูต | กด EN ที่ gateway | laptop ต่อใหม่เอง, selector ไม่หาย, node กลับมา online | ✅ 29 พ.ย. (selector 31 → 31) |
| F-06 | Node ดับ / รีสตาร์ต | ถอดไฟ Node B 20 s แล้วเสียบ | offline ใน 3 s, Discord 🔌 ที่ 15 s, กลับมา ✅, seq เริ่มใหม่ไม่ทำให้ PDR พัง | 🧪 |
| F-07 | Hotspot ดับ | ปิด hotspot 30 s แล้วเปิด | gateway ต่อ Wi-Fi/NETPIE ใหม่เอง, node สแกน channel ใหม่, ข้อความ Discord ค้างส่งต่อ | ⏳ |
| F-08 | NETPIE ใช้ไม่ได้ | ใส่ token ผิด หรือบล็อก mqtt.netpie.io | `MQTT offline`, ลองใหม่ทุก 5 s, ธง/dashboard ยังทำงาน (UDP) | ⏳ |
| F-09 | Laptop/AI ปิด | ปิด `posture_ai.py` | 5 s ต่อมา `ai=off`, gateway ใช้แหล่งอื่นต่อ | 🧪 |
| F-10 | Discord ใช้ไม่ได้ | ปิดเน็ต hotspot หรือใช้ URL ผิด | ลองซ้ำ 3 ครั้ง (`Discord HTTP ...`), ระบบหลักไม่สะดุด | ⏳ |
| F-11 | ไฟตกตอน servo ขยับ | ใช้สาย USB ยาว/เล็ก แล้วยกธงหลายครั้ง | ถ้ารีบูต Discord บอก "ไฟตก (brownout)" | ⏳ |
| F-12 | ไฟดับตอนธงขึ้น | ถอดไฟ gateway ขณะธงขึ้น แล้วเสียบ | บูตมาธงลง, เริ่มนับใหม่ | ⏳ |
| F-13 | Gateway ดับชั่วคราว (node ฝั่งเดียวยังเปิด) | กด reset gateway ค้าง 8 s แล้วปล่อย | Node A ส่งไม่ถึง 15 ครั้ง → สแกน channel ใหม่ → ส่งต่อได้เอง | ✅ 29 พ.ย. (สแกน 6.6 s แล้วกลับมาส่ง 100%) |


## 4.1 Embedded Engineering Depth (E1, E4, E5, E6)

| ID | กรณี | ขั้นตอน | คาดหวัง | ผล |
|---|---|---|---|---|
| D-01 | E1 รอบ IMU สม่ำเสมอ | ดู `imu max gap` ใน Serial ของ Node A | ≈ 10 ms ทุกรอบ | ✅ 29 พ.ย. (10.0 ms) |
| D-02 | E1 งานช้าไม่บล็อก IMU | ทำ F-13 (comms task สแกน channel ~6 s) | `imu max gap` ยังใกล้ 10 ms | ✅ 29 พ.ย. (10.7 ms ระหว่างสแกน 6.6 s) |
| D-03 | E1 calibrate ผ่าน event group | กดปุ่ม BOOT ที่ Node A / กดปุ่ม gateway ค้าง 3 s | `[CAL] ...` ทำงาน, มุมกลับเป็น 0° | ✅ 29 พ.ย. (กดปุ่ม gateway: Node A รับทาง event group, calibrate เสร็จใน 2.3 s) |
| D-04 | E1 I2C mutex | เปิดทิ้ง ≥ 10 นาที (imu กับ light ใช้สาย I2C ร่วมกัน) | ไม่มี `read failing`, lux และมุมไม่กระโดด | ⏳ |
| D-05 | E5 MQTT over TLS | บูต gateway ดู Serial | `connecting to NETPIE ... OK` ที่พอร์ต 8883, publish ทุก 1 s | ✅ 29 พ.ย. (~1.3 s) |
| D-06 | E5 ตรวจ cert จริง | ใส่ root CA ผิดใน `include/netpie_ca.h` แล้ว upload | ต่อ NETPIE ไม่ได้ (พิสูจน์ว่าไม่ได้ `setInsecure`) | ⏳ |
| D-07 | E5 ไม่มี secret ใน repo | ดูผล CI job `secret-scan` (gitleaks) | ผ่าน | ✅ (CI ทุก push) |
| D-08 | E6 OTA | `pio run -e gateway_ota -t upload --upload-port <IP>` | อัปโหลดผ่าน Wi-Fi, บอร์ดรีบูตเป็นรุ่นใหม่, ธงลงระหว่างอัปเดต | ✅ 29 พ.ย. (อัปโหลด ~1 MB ผ่าน Wi-Fi `Result: OK`, gateway รีบูตทันทีและกลับมาต่อ NETPIE + node ครบ) |
| D-09 | E6 รหัสผิด | ใส่ `OTA_PASSWORD` ผิดใน `secrets.h` แล้ว upload OTA | `Authenticating...FAIL` ไม่มีการเขียน firmware | ⏳ |
| D-10 | E4 ACK ของคำสั่ง | กดปุ่ม gateway ค้าง 3 s (node ทั้งสองเปิด) | `[CAL] node A ACK (try 1, ...)`, `[CAL] node B ACK ...` ไม่ส่งซ้ำหลังได้ ACK | ✅ 29 พ.ย. (ทั้งสอง node ACK ครั้งแรก 22 ms, ไม่มีส่งซ้ำ, ทำงานต่อที่ 5 s) |
| D-11 | E4 node ไม่ตอบ | ถอดไฟ Node B แล้วกดค้าง 3 s ภายใน 3 s | Node A ACK, `[CAL] node B NO ACK after 8 tries` แล้วหยุดส่ง | ⏳ |
| D-12 | E4 store-and-forward | ทำให้ gateway หลุด NETPIE (ปิดเน็ตมือถือ หรือแย่ง Client ID) 30–45 s แล้วคืน | `[SAF] ... stored`, ต่อได้ → `sent N` → `NETPIE ACK: N record(s) stored (span ...)` เหลือ 0, feed มีข้อมูลช่วงที่หลุด | ✅ 29 พ.ย. (หลุด 45 s แบบขาด ๆ ติด ๆ: เก็บ 6 ชุด, batch ค้างกลางทาง 8 ครั้งไม่หาย, ACK `total` 6 span 30 s) |

---

## 5. Metrics ที่ต้องเก็บเพิ่ม (Quantitative Metrics, 4 คะแนน)

ต้องมีอย่างน้อย 3 metric พร้อมวิธีวัด และ**วัดซ้ำหลายรอบรายงาน mean / min / max** (ได้ +1 คะแนน)

| Metric | วิธีวัดที่แนะนำ | มีแล้ว |
|---|---|---|
| PDR node → gateway | เปิดทิ้ง ≥ 30 นาที × 3 รอบ อ่าน `a_pdr`/`b_pdr` จาก NETPIE Feed | รอบสั้น 100% |
| AI accuracy | `posture_ai.py train` (held-out + unseen person) จาก `ai/model/metrics.json` | 91.2% / 73.1% |
| End-to-end latency sensor → actuator | ก้มคอแล้วจับเวลาถึงธงขึ้น (ลบ 5 s ที่ตั้งใจหน่วง) หรือ timestamp จาก Serial 2 บอร์ด × 10 ครั้ง | ยังไม่มี |
| Uptime ต่อเนื่อง | เปิดทิ้ง 24 ชม. (ช่วยคะแนน Field Testing ระดับ 2) ดู `gw_uptime_s` และ Discord ว่ารีบูตไหม | ยังไม่มี |
| ความแม่นยำ HC-SR04 | วัดระยะ 30/50/80/120 cm เทียบตลับเมตร × 5 ครั้ง | ยังไม่มี |
