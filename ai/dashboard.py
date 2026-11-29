"""ParallaxSense — dashboard บน laptop: ภาพกล้อง live + ข้อมูลทั้งหมดจาก gateway + ผล AI

posture_ai.py run เปิดให้เอง (http://127.0.0.1:8000) ไม่ต้องรันแยก
  /                 หน้า dashboard (ai/dashboard/index.html)
  /video.mjpg       ภาพกล้องที่วาดโครงร่าง + ผล AI แล้ว (MJPEG)
  /api/state?since  ค่าล่าสุด + ข้อมูลย้อนหลังที่ใหม่กว่า since (วินาที epoch)
  POST /api/use     selector: เลือกข้อมูลที่ gateway ใช้ตัดสินท่านั่ง {"use": bitmask}

ข้อมูล gateway มาตรงทาง Wi-Fi: gateway broadcast UDP ทุก 1 วินาที (JSON ชุดเดียวกับ shadow) ผ่าน LocalLink ใน posture_ai.py
ภาพกล้องไม่ออกจากเครื่อง: ค่าเริ่มต้นเปิดให้เฉพาะเครื่องนี้ (127.0.0.1); --lan = ให้มือถือใน hotspot เปิดได้
ใช้แค่ไลบรารีมาตรฐานของ Python (ไม่ต้องติดตั้งเพิ่ม)
"""
from __future__ import annotations

import json
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import cv2

PAGE = Path(__file__).resolve().parent / "dashboard" / "index.html"
HISTORY_S = 600          # เก็บย้อนหลัง 10 นาที (1 ค่า/วินาที)
VIDEO_FPS = 15           # ส่งภาพให้เบราว์เซอร์ไม่เกินนี้ (ประหยัด CPU ของ laptop)
JPEG_QUALITY = 70
GW_STALE_S = 5           # ไม่ได้ยิน gateway เกินนี้ = offline


class Dashboard:
    def __init__(self, host: str = "127.0.0.1", port: int = 8000):
        self.host, self.port = host, port
        self._lock = threading.Lock()
        self._frame_cv = threading.Condition()
        self._jpeg: bytes | None = None
        self._jpeg_id = 0
        self._last_encode = 0.0
        self._gw: dict = {}
        self._gw_t = 0.0
        self._gw_count = 0
        self._ai: dict = {}
        self._gw_netpie = None   # gateway ต่อ NETPIE อยู่ไหม (gateway บอกมาใน broadcast)
        self._link: dict = {}
        self._hist: deque = deque(maxlen=HISTORY_S)
        self._srv: ThreadingHTTPServer | None = None
        self.on_use = None  # callback(mask) -> bool: ส่ง selector ไป gateway (ตั้งโดย posture_ai.py)

    # ---------- ป้อนข้อมูล (เรียกจาก posture_ai.py) ----------
    def update_frame(self, bgr) -> None:
        now = time.time()
        if now - self._last_encode < 1.0 / VIDEO_FPS:
            return
        self._last_encode = now
        ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        if not ok:
            return
        with self._frame_cv:
            self._jpeg = buf.tobytes()
            self._jpeg_id += 1
            self._frame_cv.notify_all()

    def update_ai(self, **ai) -> None:
        with self._lock:
            self._ai = {**ai, "t": time.time()}

    def set_link(self, **link) -> None:
        self._link = link

    def update_gw(self, payload: bytes) -> bool:
        """payload จาก gateway: {"app":"parallaxsense","netpie":0/1,"data":{...}} คืน False ถ้าอ่านไม่ได้"""
        try:
            msg = json.loads(payload)
            data = msg.get("data", msg)
            if not isinstance(data, dict):
                return False
        except (ValueError, AttributeError):
            return False
        now = time.time()
        with self._lock:
            self._gw, self._gw_t = data, now
            self._gw_netpie = msg.get("netpie")
            self._gw_count += 1
            ai = self._ai if now - self._ai.get("t", 0) < GW_STALE_S else {}
            self._hist.append({
                "t": round(now, 2),
                "pitch": data.get("a_pitch"),
                "dist": data.get("gw_dist_cm"),
                "fsr1": data.get("b_fsr1"),
                "fsr2": data.get("b_fsr2"),
                "flag": data.get("gw_flag"),
                "p_bad": ai.get("p_bad") if ai.get("present") else None,
            })
        return True

    # ---------- อ่าน ----------
    def state(self, since: float) -> dict:
        now = time.time()
        with self._lock:
            return {
                "now": now,
                "netpie": self._gw_netpie if self._gw_t and now - self._gw_t < GW_STALE_S else None,
                "link": self._link,
                "gw": self._gw,
                "gw_age": (now - self._gw_t) if self._gw_t else None,
                "gw_online": bool(self._gw_t) and now - self._gw_t < GW_STALE_S,
                "gw_msgs": self._gw_count,
                "ai": self._ai,
                "samples": [s for s in self._hist if s["t"] > since],
                "history_s": HISTORY_S,
            }

    def next_jpeg(self, last_id: int, timeout: float = 2.0):
        with self._frame_cv:
            if self._jpeg_id == last_id:
                self._frame_cv.wait(timeout)
            return self._jpeg_id, self._jpeg

    # ---------- server ----------
    def start(self) -> None:
        dash = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, *_):  # ไม่พิมพ์ทุก request
                pass

            def _send(self, code, body: bytes, ctype: str):
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                url = urlparse(self.path)
                try:
                    if url.path in ("/", "/index.html"):
                        self._send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
                    elif url.path == "/api/state":
                        q = parse_qs(url.query)
                        since = float(q.get("since", ["0"])[0] or 0)
                        body = json.dumps(dash.state(since), separators=(",", ":")).encode()
                        self._send(200, body, "application/json")
                    elif url.path == "/video.mjpg":
                        self._stream()
                    else:
                        self._send(404, b"not found", "text/plain")
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                    pass  # ปิดแท็บไปแล้ว
                except ValueError:
                    self._send(400, b"bad request", "text/plain")

            def do_POST(self):
                # selector: {"use": 0..63} บังคับ Content-Type JSON -> เว็บอื่นที่เปิดในเบราว์เซอร์ส่งข้ามมาไม่ได้ (ติด CORS preflight)
                url = urlparse(self.path)
                if url.path != "/api/use" or not self.headers.get("Content-Type", "").startswith("application/json"):
                    self._send(404, b"not found", "text/plain")
                    return
                try:
                    n = min(int(self.headers.get("Content-Length", "0")), 256)
                    mask = json.loads(self.rfile.read(n))["use"]
                    if not isinstance(mask, int) or not 0 <= mask <= 63:
                        raise ValueError
                except (ValueError, KeyError, TypeError):
                    self._send(400, b'{"ok":false}', "application/json")
                    return
                ok = bool(dash.on_use and dash.on_use(mask))
                self._send(200 if ok else 503, json.dumps({"ok": ok}).encode(), "application/json")

            def _stream(self):
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "close")
                self.end_headers()
                last = -1
                while True:
                    last, jpg = dash.next_jpeg(last)
                    if jpg is None:
                        continue
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                     + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")

        self._srv = ThreadingHTTPServer((self.host, self.port), Handler)
        self._srv.daemon_threads = True
        threading.Thread(target=self._srv.serve_forever, name="dashboard", daemon=True).start()
        shown = "127.0.0.1" if self.host in ("127.0.0.1", "localhost") else self.host
        print(f"[DASH] dashboard: http://{shown}:{self.port}")
        if self.host == "0.0.0.0":
            print("[DASH] --lan: anyone on this network can open it (camera included) -> use only on your own hotspot")

    def stop(self) -> None:
        if self._srv:
            self._srv.shutdown()
            self._srv.server_close()
