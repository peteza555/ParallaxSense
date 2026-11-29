#pragma once
#include "Arduino.h"
// NVS ปลอมสำหรับ unit test: เก็บค่าในหน่วยความจำ (test ตั้ง/อ่านผ่าน fake_nvs ใน test_main.cpp)
class Preferences {
 public:
  bool begin(const char *, bool);
  uint8_t getUChar(const char *, uint8_t);
  size_t putUChar(const char *, uint8_t);
};
