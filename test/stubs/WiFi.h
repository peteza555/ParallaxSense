#pragma once
#include "Arduino.h"
#define WIFI_STA 1
#define WL_CONNECTED 3
struct IP { uint32_t v = 0; String toString() const; bool operator==(const IP &o) const { return v == o.v; } };
typedef IP IPAddress;
struct WiFiClass { void mode(int); bool disconnect(); String macAddress(); uint8_t* macAddress(uint8_t*); int scanNetworks(bool,bool); String SSID(int); int32_t channel(int); int32_t channel(); void scanDelete();
 void setSleep(bool); void setAutoReconnect(bool); void begin(const char*,const char*); int status(); IP localIP(); int8_t RSSI(); IPAddress broadcastIP(); };
extern WiFiClass WiFi;
class WiFiClient {};
struct WiFiUDP { uint8_t begin(uint16_t); int beginPacket(IPAddress, uint16_t); size_t write(const uint8_t*, size_t); int endPacket();
 int parsePacket(); int read(char*, size_t); IPAddress remoteIP(); };
