# Animation อธิบายการทำงานแต่ละ node (สำหรับวิดีโอ final)

animation ยาว ~70 วินาที มีเสียงพูดภาษาไทย (Microsoft `th-TH-NiwatNeural`)
ออกแบบไว้ใน [docs/superpowers/specs/2026-12-07-node-animation-design.md](../../docs/superpowers/specs/2026-12-07-node-animation-design.md)

| ไฟล์ | ทำอะไร |
|---|---|
| `script.json` | บทพูดและคำบนจอของแต่ละฉาก (แก้บทที่นี่ที่เดียว) |
| `tts.py` | สร้างเสียงทีละฉาก → `audio/`, `timeline.json`, `timeline.js` |
| `index.html` | ฉาก SVG + GSAP timeline (เปิดในเบราว์เซอร์เพื่อดูพร้อมเสียงได้) |
| `render.mjs` | Playwright ถ่ายทีละเฟรม + ffmpeg → `out/parallaxsense_nodes.mp4` และ `out/scenes/` |

## ใช้งาน

ต้องมี Node, Python 3.9+, ffmpeg ใน PATH

```
cd tools/animation
npm install
npx playwright install chromium
python -m pip install edge-tts

python tts.py            # ต้องต่อเน็ต (บทพูดถูกส่งไป Microsoft เพื่อสร้างเสียง); ฉากที่บทไม่เปลี่ยนใช้เสียงเดิม
node render.mjs --sheet  # ภาพนิ่งทุก 1 วินาที -> out/contact_sheet.png
node render.mjs          # mp4 เต็ม + คลิปแยกทีละฉาก (~4 นาที)
```
