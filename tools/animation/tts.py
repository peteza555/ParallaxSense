"""สร้างเสียงพูดทีละฉากจาก script.json ด้วย edge-tts แล้วเขียน timeline.json + audio/full.mp3

    python tts.py            # ใช้ไฟล์เสียงเดิมถ้าบทของฉากนั้นไม่เปลี่ยน
    python tts.py --force    # สร้างเสียงใหม่ทุกฉาก

ต้องต่อเน็ต (บทพูดถูกส่งไป Microsoft เพื่อสร้างเสียง) และต้องมี ffmpeg/ffprobe ใน PATH
"""
import asyncio
import hashlib
import json
import subprocess
import sys
from pathlib import Path

import edge_tts

HERE = Path(__file__).resolve().parent
AUDIO = HERE / "audio"


def duration(path: Path) -> float:
    out = subprocess.run(
        ["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", str(path)],
        capture_output=True, text=True, check=True,
    )
    return float(out.stdout.strip())


async def synth(text: str, voice: str, rate: str, mp3: Path) -> list:
    words = []
    comm = edge_tts.Communicate(text, voice, rate=rate, boundary="WordBoundary")
    with open(mp3, "wb") as f:
        async for chunk in comm.stream():
            if chunk["type"] == "audio":
                f.write(chunk["data"])
            elif chunk["type"] == "WordBoundary":
                words.append({"t": chunk["offset"] / 1e7, "d": chunk["duration"] / 1e7, "w": chunk["text"]})
    return words


def find_cue(token: str, words: list, text: str, speech: float) -> float:
    """เวลา (วินาทีนับจากต้นเสียง) ที่คำ token เริ่มพูด"""
    flat, owner = "", []
    for i, w in enumerate(words):
        s = w["w"].replace(" ", "")
        flat += s
        owner += [i] * len(s)
    key = token.replace(" ", "")
    pos = flat.find(key)
    if pos >= 0:
        return words[owner[pos]]["t"]
    # ไม่เจอในคำที่ engine ตัดมา: เดาตามสัดส่วนตำแหน่งในบท
    p = text.find(token)
    print(f"  ! cue '{token}' not in word timings, estimating", file=sys.stderr)
    return speech * max(p, 0) / max(len(text), 1)


async def main(force: bool) -> None:
    script = json.loads((HERE / "script.json").read_text(encoding="utf-8"))
    voice, rate = script["voice"], script["rate"]
    lead, tail = script["lead"], script["tail"]
    AUDIO.mkdir(exist_ok=True)

    timeline, t = [], 0.0
    for n, sc in enumerate(script["scenes"], 1):
        digest = hashlib.sha1(f"{voice}|{rate}|{sc['text']}".encode()).hexdigest()[:12]
        mp3 = AUDIO / f"{n:02d}_{sc['id']}.mp3"
        meta = AUDIO / f"{n:02d}_{sc['id']}.json"
        cached = meta.exists() and json.loads(meta.read_text(encoding="utf-8")).get("hash") == digest
        if force or not cached or not mp3.exists():
            print(f"[tts] {n:02d} {sc['id']}")
            words = await synth(sc["text"], voice, rate, mp3)
            meta.write_text(json.dumps({"hash": digest, "words": words}, ensure_ascii=False, indent=1), encoding="utf-8")
        words = json.loads(meta.read_text(encoding="utf-8"))["words"]
        speech = duration(mp3)
        length = lead + speech + tail
        cues = {k: round(lead + find_cue(v, words, sc["text"], speech), 3) for k, v in sc.get("cues", {}).items()}
        timeline.append({
            "id": sc["id"], "start": round(t, 3), "duration": round(length, 3),
            "speech": round(speech, 3), "caption": sc.get("caption", ""), "cues": cues,
            "audio": mp3.name,
        })
        t += length

    (HERE / "timeline.json").write_text(
        json.dumps({"total": round(t, 3), "scenes": timeline}, ensure_ascii=False, indent=1), encoding="utf-8")
    # ให้หน้า preview เปิดผ่าน file:// ได้ (fetch ไฟล์ json ไม่ได้)
    (HERE / "timeline.js").write_text(
        "window.TIMELINE = " + json.dumps({"total": round(t, 3), "scenes": timeline}, ensure_ascii=False) + ";\n",
        encoding="utf-8")

    # รวมเสียงทุกฉากเป็นแทร็กเดียว วางแต่ละไฟล์ที่ start + lead
    inputs, filters = [], []
    for i, sc in enumerate(timeline):
        inputs += ["-i", str(AUDIO / sc["audio"])]
        ms = int(round((sc["start"] + lead) * 1000))
        filters.append(f"[{i}:a]adelay={ms}|{ms}[a{i}]")
    mix = "".join(f"[a{i}]" for i in range(len(timeline)))
    filters.append(f"{mix}amix=inputs={len(timeline)}:normalize=0,apad=whole_dur={t:.3f}[out]")
    subprocess.run(
        ["ffmpeg", "-y", "-v", "error", *inputs, "-filter_complex", ";".join(filters),
         "-map", "[out]", "-c:a", "libmp3lame", "-q:a", "2", str(AUDIO / "full.mp3")],
        check=True,
    )
    for sc in timeline:
        print(f"  {sc['id']:<8} start {sc['start']:6.2f}s  len {sc['duration']:5.2f}s")
    print(f"[tts] total {t:.1f}s -> audio/full.mp3, timeline.json")
    if t > 90:
        print("[tts] ! เกิน 90 วินาที: ตัดบทให้สั้นลง", file=sys.stderr)


if __name__ == "__main__":
    asyncio.run(main("--force" in sys.argv))
