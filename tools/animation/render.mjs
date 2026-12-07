// Render index.html ทีละเฟรมเป็น mp4 (1920x1080, 30 fps) พร้อมเสียง audio/full.mp3
//
//   node render.mjs                 # render เต็ม (ถึง window.END) -> out/parallaxsense_nodes.mp4
//   node render.mjs --sheet         # ภาพนิ่งทุก 1 วินาที -> out/sheet/ (ตรวจเร็วก่อน render เต็ม)
//   node render.mjs --end 12        # render แค่ 12 วินาทีแรก
//   node render.mjs --cut           # ตัดคลิปแยกทีละฉากจาก mp4 ที่มีอยู่ -> out/scenes/
//
// ต้องรัน `python tts.py` ก่อน (สร้าง audio/full.mp3 และ timeline.js)
import { chromium } from "playwright";
import { spawn } from "node:child_process";
import { mkdirSync, existsSync, readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath, pathToFileURL } from "node:url";

const HERE = dirname(fileURLToPath(import.meta.url));
const FPS = 30;
const args = process.argv.slice(2);
const opt = name => { const i = args.indexOf(name); return i >= 0 ? args[i + 1] : undefined; };
const sheet = args.includes("--sheet");
const outFile = opt("--out") ?? join(HERE, "out", "parallaxsense_nodes.mp4");

if (!existsSync(join(HERE, "timeline.js"))) {
  console.error("ไม่พบ timeline.js: รัน `python tts.py` ก่อน");
  process.exit(1);
}
mkdirSync(join(HERE, "out", "sheet"), { recursive: true });

const browser = await chromium.launch();
const page = await browser.newPage({ viewport: { width: 1920, height: 1080 }, deviceScaleFactor: 1 });
page.on("pageerror", e => console.error("[page]", e.message));
await page.goto(pathToFileURL(join(HERE, "index.html")).href + "?render=1");
await page.waitForFunction(() => window.ready === true);
await page.evaluate(() => document.fonts.ready);
const end = Number(opt("--end") ?? await page.evaluate(() => window.END));
const stage = page.locator("#stage");

if (sheet) {
  for (let t = 0; t <= end; t += 1) {
    await page.evaluate(x => window.seek(x), t);
    await stage.screenshot({ path: join(HERE, "out", "sheet", `t${String(t).padStart(3, "0")}.png`) });
  }
  // รวมเป็นภาพเดียว 6 คอลัมน์
  await new Promise((res, rej) => spawn("ffmpeg", ["-y", "-v", "error", "-framerate", "1", "-i", join(HERE, "out", "sheet", "t%03d.png"),
    "-vf", "scale=480:-1,tile=6x" + Math.ceil((end + 1) / 6), "-frames:v", "1", join(HERE, "out", "contact_sheet.png")],
    { stdio: "inherit" }).on("exit", c => c ? rej(new Error("ffmpeg " + c)) : res()));
  console.log("contact sheet -> out/contact_sheet.png");
  await browser.close();
  process.exit(0);
}

if (args.includes("--cut")) {   // ตัดคลิปแยกจาก mp4 ที่ render ไว้แล้ว ไม่ render ใหม่
  await browser.close();
  await cutScenes(end);
  process.exit(0);
}

const frames = Math.round(end * FPS);
const ff = spawn("ffmpeg", [
  "-y", "-v", "error",
  "-f", "image2pipe", "-framerate", String(FPS), "-c:v", "mjpeg", "-i", "-",
  "-i", join(HERE, "audio", "full.mp3"),
  "-map", "0:v", "-map", "1:a", "-t", end.toFixed(3),
  "-c:v", "libx264", "-preset", "medium", "-crf", "18", "-pix_fmt", "yuv420p",
  "-c:a", "aac", "-b:a", "192k", "-movflags", "+faststart",
  outFile,
], { stdio: ["pipe", "inherit", "inherit"] });
const done = new Promise((res, rej) => ff.on("exit", c => c ? rej(new Error("ffmpeg exit " + c)) : res()));

const t0 = Date.now();
for (let f = 0; f < frames; f++) {
  await page.evaluate(x => window.seek(x), f / FPS);
  const buf = await stage.screenshot({ type: "jpeg", quality: 92 });
  if (!ff.stdin.write(buf)) await new Promise(r => ff.stdin.once("drain", r));
  if (f % 60 === 0) process.stdout.write(`\r[render] ${f}/${frames} frames (${((Date.now() - t0) / 1000).toFixed(0)} s)`);
}
ff.stdin.end();
await done;
await browser.close();
console.log(`\n[render] ${frames} frames, ${end.toFixed(1)} s -> ${outFile}`);
if (!opt("--end")) await cutScenes(end);

// คลิปแยกทีละฉาก (ตัดตามรอยต่อใน timeline.json) เผื่อตัดสลับกับภาพเดโมจริง
async function cutScenes(videoEnd) {
  const { scenes } = JSON.parse(readFileSync(join(HERE, "timeline.json"), "utf8"));
  mkdirSync(join(HERE, "out", "scenes"), { recursive: true });
  for (const [i, sc] of scenes.entries()) {
    const from = sc.start, to = i === scenes.length - 1 ? videoEnd : sc.start + sc.duration;
    const name = join(HERE, "out", "scenes", `${String(i + 1).padStart(2, "0")}_${sc.id}.mp4`);
    await run(["-y", "-v", "error", "-ss", from.toFixed(3), "-i", outFile, "-t", (to - from).toFixed(3),
      "-c:v", "libx264", "-preset", "medium", "-crf", "18", "-pix_fmt", "yuv420p", "-c:a", "aac", "-b:a", "192k", name]);
    console.log(`[scene] ${name}`);
  }
}
function run(ffArgs) {
  return new Promise((res, rej) => spawn("ffmpeg", ffArgs, { stdio: "inherit" })
    .on("exit", c => c ? rej(new Error("ffmpeg " + c)) : res()));
}
