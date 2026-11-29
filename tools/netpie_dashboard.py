"""สร้าง netpie/dashboard.json — dashboard ของ ParallaxSense บน NETPIE 2020 (M5) สำหรับกด Import

    ai/.venv/Scripts/python tools/netpie_dashboard.py      # สร้างใหม่หลังแก้ไฟล์นี้

Import: portal -> Console -> Dashboard -> Create -> เข้า dashboard -> Setting -> Add device:
        Device = parallaxsense-gw, Alias = ปล่อยค่าตั้งต้น "parallaxsense-gw" (ต้องตรงกับ ALIAS ข้างล่าง),
        Privileges = Read Shadow + Read Feed -> SAVE -> เมนู ⋮ -> Import -> เลือกไฟล์นี้ -> Save

รูปแบบไฟล์ของ NETPIE ไม่มีเอกสาร: key ของแต่ละ widget ลอกจากไฟล์ export จริงของ NETPIE 2020
(text_widget / indicator / gauge / Chart) แล้วใส่ค่าของเราแทน
ข้อควรรู้ของ NETPIE ที่ทำให้ expression ยาว:
  - shadow เก็บ field ล่าสุดไว้ตลอด: gateway เลิกส่ง a_pitch ตอน node หลุด แต่ shadow ยังมีค่าเก่า
    -> ค่าของ node / AI แสดงเฉพาะตอน *_online = 1
  - field ที่ยังไม่เคยส่ง = undefined -> ทุกค่าครอบด้วย == null แล้วแสดง "–"
  - ON/OFF TEXT ของ indicator เป็น JavaScript ต้องเป็น string literal (มีเครื่องหมายคำพูด)
"""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT_PATH = ROOT / "netpie" / "dashboard.json"

ALIAS = "parallaxsense-gw"  # = ชื่อ device ใน NETPIE (Alias ตั้งต้นของ NETPIE คือชื่อ device)
DASH = "–"

# bit ของ gw_use / gw_why ต้องตรงกับ rules::Src ใน src/gateway/main.cpp
SOURCES = [(1, "ก้ม/เงยคอ"), (2, "ใกล้จอ"), (4, "AI กล้อง"), (8, "นั่งเอียง"), (16, "เก้าอี้เอน"), (32, "ที่มืด")]


def shadow(key: str) -> str:
    return f'#["{ALIAS}"]["shadow"]["{key}"]'


def g(key: str, fallback: str) -> str:
    """ค่าใน shadow หรือ fallback (JS literal) ถ้ายังไม่มี field นี้"""
    return f'((#["{ALIAS}"]["shadow"] == null || {shadow(key)} == null) ? {fallback} : {shadow(key)})'


def lit(s: str) -> str:
    return json.dumps(s, ensure_ascii=False)


def online(node: str) -> str:
    return f'({g(node + "_online", "0")} == 1)'


def when_online(node: str, key: str, number: bool) -> str:
    """ค่าของ node เฉพาะตอน online (shadow ค้างค่าเก่าหลังหลุด)"""
    fb = "0" if number else lit(DASH)
    return f'({online(node)} ? {g(key, fb)} : {fb})'


def ai_on() -> str:
    return f'({g("ai_online", "0")} == 1)'


def sources_text(key: str, none: str) -> str:
    """bitmask -> ชื่อภาษาไทย เช่น 7 -> "ก้ม/เงยคอ, ใกล้จอ, AI กล้อง\""""
    names = "[" + ",".join(f"[{bit},{lit(name)}]" for bit, name in SOURCES) + "]"
    return (f'(function(w){{var n={names}.filter(function(s){{return w & s[0];}})'
            f'.map(function(s){{return s[1];}});return n.length ? n.join(", ") : {lit(none)};}})({g(key, "0")})')


class Builder:
    def __init__(self):
        self.n = 0

    def new_id(self) -> str:
        self.n += 1
        return f"ps{self.n:04d}"  # คงที่ ไฟล์เปลี่ยนเฉพาะตอนแก้ดีไซน์

    def text(self, title, value, units=""):
        return {"id": self.new_id(), "type": "text_widget",
                "settings": {"title": title, "size": "small", "value": value, "sparkline": False,
                             "animate": True, "units": units}}

    def light(self, title, value, on, off, color="#FFC773", blink=False):
        i = self.new_id()
        return {"id": i, "type": "indicator",
                "settings": {"title": title, "oncolor": color, "var_oncolor": None, "offcolor": "#222222",
                             "var_offcolor": None, "value": value, "blinking": "true" if blink else "false",
                             "blinkfrequency": "1", "on_text": lit(on), "off_text": lit(off), "id": i}}

    def gauge(self, title, value, units, lo, hi, decimal=0):
        i = self.new_id()
        return {"id": i, "type": "gauge",
                "settings": {"title": title, "value": value, "units": units, "min_value": lo, "max_value": hi,
                             "decimal": decimal, "human_friendly": False, "rangeonpercent": False, "id": i}}

    def chart(self, title, fields):
        i = self.new_id()
        # query_range "1d" = ค่าที่ยืนยันจากไฟล์ export จริง ปรับเป็นช่วงสั้นลงได้ในหน้า widget หลัง import
        return {"id": i, "type": "Chart",
                "settings": {"title": title, "datasource": f'#["{ALIAS}"]["feed"]', "filter": fields,
                             "query_range": "1d", "stricttimerange": False, "mode": "normal", "type": "line",
                             "yzero": False, "marker": True, "colors": "", "totalyaxis": 1, "height_block": 3,
                             "id": i}}

    def pane(self, title, col, widgets):
        return {"id": self.new_id(), "title": title, "width": 1, "row": {"5": 1}, "col": {"5": col},
                "col_width": 1, "widgets": widgets}


def build() -> dict:
    b = Builder()
    panes = [
        b.pane("ระบบ (Gateway)", 1, [
            b.light("Gateway ต่อ NETPIE", f'#["{ALIAS}"]["status"]', "online", "offline", color="#4CAF50"),
            b.light("ธงเตือน", f'({g("gw_flag", "0")} == 1)', "ธงขึ้น — นั่งท่าไม่ดี", "ปกติ", color="#F44336", blink=True),
            b.text("สาเหตุตอนนี้", sources_text("gw_why", "ท่าปกติ")),
            b.light("มีคนนั่ง", f'({g("gw_present", "0")} == 1)', "มีคน", "ไม่มีคน", color="#4CAF50"),
            b.light("หยุดด้วยปุ่ม", f'({g("gw_stop", "0")} == 1)', "หยุดอยู่", "ทำงาน"),
            b.light("กำลัง calibrate", f'({g("gw_cal", "0")} == 1)', "นั่งตรงนิ่ง ๆ", "–", blink=True),
            b.gauge("ระยะห่างจากจอ", g("gw_dist_cm", "0"), "cm", 0, 200),
            b.text("ใช้ตัดสินท่านั่ง", sources_text("gw_use", "ไม่ได้เลือก")),
            b.text("รอส่งย้อนหลัง (E4)", g("gw_backlog", "0"), "ชุด"),
            b.text("Gateway เปิดมาแล้ว", f'Math.floor({g("gw_uptime_s", "0")} / 60)', "นาที"),
        ]),
        b.pane("Node A — คอ", 2, [
            b.light("Node A", online("a"), "online", "offline", color="#4CAF50"),
            b.gauge("มุมก้ม/เงย", when_online("a", "a_pitch", True), "°", -60, 60),
            b.text("มุมเอียงซ้าย/ขวา", when_online("a", "a_roll", False), "°"),
            b.text("ความสว่าง", when_online("a", "a_lux", False), "lx"),
            b.text("ส่งถึง gateway (PDR)", g("a_pdr", lit(DASH)), "%"),
        ]),
        b.pane("Node B — เก้าอี้", 3, [
            b.light("Node B", online("b"), "online", "offline", color="#4CAF50"),
            b.text("FSR 1", when_online("b", "b_fsr1", False), "%"),
            b.text("FSR 2", when_online("b", "b_fsr2", False), "%"),
            b.gauge("เก้าอี้เอน", when_online("b", "b_pitch", True), "°", -45, 45),
            b.text("ส่งถึง gateway (PDR)", g("b_pdr", lit(DASH)), "%"),
        ]),
        b.pane("AI กล้อง", 4, [
            b.light("AI", ai_on(), "ทำงาน", "ไม่ได้รับผล", color="#4CAF50"),
            b.light("AI บอกว่าท่าไม่ดี", f'({ai_on()} && {g("ai_bad", "0")} == 1)', "ท่าไม่ดี", "ปกติ",
                    color="#F44336", blink=True),
            b.gauge("ความน่าจะเป็นท่าไม่ดี", f'({ai_on()} ? {g("ai_p", "0")} : 0)', "", 0, 1, decimal=2),
        ]),
        b.pane("กราฟย้อนหลัง (Feed)", 5, [
            b.chart("มุมก้ม/เงยของคอ (°)", "a_pitch"),
            b.chart("ระยะห่างจากจอ (cm)", "gw_dist_cm"),
            b.chart("ธงเตือน / มีคนนั่ง (0-1)", "gw_flag,gw_present"),
            b.chart("แรงกดเบาะ FSR (%)", "b_fsr1,b_fsr2"),
            b.chart("AI: ความน่าจะเป็นท่าไม่ดี", "ai_p"),
        ]),
    ]
    return {"version": 1, "allow_edit": True, "plugins": [], "panes": panes, "datasources": [], "columns": 16}


def main() -> None:
    OUT_PATH.write_text(json.dumps(build(), indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"wrote {OUT_PATH.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
