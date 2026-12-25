// Minimal ESP32 replacement (on top of the Mega one): runs both sketches of the wi-fi mode on a computer
#pragma once
#include "mocks.h"

#define SERIAL_8N1 0
#define WIFI_STA 1
enum { WL_CONNECTED = 3, WL_DISCONNECTED = 6 };

inline bool mockHasWifi = true;
inline int mockWifiConnections = 0;                // connections started by the sketch
inline uint32_t esp_random() { return 254; }

struct MockWifi {
  bool mode(int) { return true; }
  void persistent(bool) {}
  bool setHostname(const char*) { return true; }
  bool setAutoReconnect(bool) { return true; }
  bool disconnect() { return true; }
  int begin(const char*, const char*) {
    mockWifiConnections++;
    return status();
  }
  int status() { return mockHasWifi ? WL_CONNECTED : WL_DISCONNECTED; }
};
inline MockWifi WiFi;

class WiFiClient : public Client {
  public:
    void setConnectionTimeout(uint32_t) {}
};

inline MockSerial Serial2(256);

class String {
  public:
    bool reserve(size_t size) {
      _text.reserve(size);
      return true;
    }
    String& operator=(const char* text) {
      _text = text;
      return *this;
    }
    String& operator+=(const char* text) {
      _text += text;
      return *this;
    }
    size_t length() const { return _text.size(); }
    const char* c_str() const { return _text.c_str(); }
  private:
    std::string _text;
};
