# PlatformIO extra script (env:gateway_ota): อ่าน OTA_PASSWORD จาก include/secrets.h แล้วส่งให้ espota เป็น --auth
# รหัสจึงไม่ต้องอยู่ใน platformio.ini (ไฟล์นั้นขึ้น git) และไม่ต้องพิมพ์ทุกครั้ง
import pathlib
import re

Import("env")  # noqa: F821  (PlatformIO/SCons ใส่ให้ตอนรัน)

if "upload" in COMMAND_LINE_TARGETS:  # noqa: F821  build เฉย ๆ ไม่ต้องใช้รหัส
    secrets = pathlib.Path(env.subst("$PROJECT_INCLUDE_DIR")) / "secrets.h"
    text = secrets.read_text(encoding="utf-8") if secrets.exists() else ""
    m = re.search(r'^\s*#define\s+OTA_PASSWORD\s+"([^"]+)"', text, re.M)
    if not m:
        print("[OTA] OTA_PASSWORD is not set in include/secrets.h -> set it, upload once over USB, then retry")
        env.Exit(1)
    env.Append(UPLOAD_FLAGS=["--auth=" + m.group(1)])
