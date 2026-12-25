// Minimal ESP8266 (NodeMCU) replacement, on top of "mocks.h": Wi-fi, MQTT, json, EEPROM and buzzer.
#pragma once
#include <ctime>
#include <deque>
#include "mocks.h"

#define D1 5
#define D2 4
#define D3 0
#define D4 2
#define D5 14
#define D6 12
#define D7 13
#define A0 17
#define FALLING 2
#define IRAM_ATTR
#define WIFI_STA 1
#define WL_CONNECTED 3
#define pgm_read_word(address) (*(address))
#define digitalPinToInterrupt(pin) (pin)

inline bool mockHasWifi = true;
inline time_t mockLocalTime = 0;                   // local time at "mockMillis = 0" (0: time server did not answer)
inline int mockBuzzer = 0;                         // buzzer activations
inline void (*mockInterrupts[20])() = {};
inline std::deque<std::string> mockCommands;       // MQTT messages waiting for "loop"

inline void attachInterrupt(int pin, void (*handler)(), int) { mockInterrupts[pin] = handler; }
inline long random(long low, long high) { return low + rand() % (high - low); }
inline void tone(int, unsigned int, unsigned long) { mockBuzzer++; }
inline void noTone(int) {}
inline void configTime(int, int, const char*) {}
inline time_t mockTime(void*) { return mockLocalTime ? mockLocalTime + (time_t)(mockMillis / 1000) : 0; }
#define time(pointer) mockTime(pointer)
#define localtime gmtime

//
// EEPROM: flash memory only changes on "commit"
//
struct MockFlash {
  void begin(size_t size) { memcpy(_ram, mockEeprom, size); }
  uint8_t read(int address) { return _ram[address]; }
  void write(int address, uint8_t value) { _ram[address] = value; }
  bool commit() {
    if (memcmp(mockEeprom, _ram, sizeof(_ram)) != 0)
      commits++;
    memcpy(mockEeprom, _ram, sizeof(_ram));
    return true;
  }
  int commits = 0;
  private:
    uint8_t _ram[2] = {};
};
inline MockFlash mockFlash;
#define EEPROM mockFlash

//
// network
//
struct MockAddress {
  std::string toString() const { return "192.168.100.200"; }
};
struct MockWifi {
  void mode(int) {}
  void setAutoReconnect(bool) {}
  void begin(const char*, const char*) {}
  int status() { return mockHasWifi ? WL_CONNECTED : 0; }
  int RSSI() { return -100; }
  MockAddress localIP() { return MockAddress(); }
  std::string macAddress() { return "FF:FF:FF:FF:FF:FF"; }
};
inline MockWifi WiFi;

struct WiFiClient {
  void setTimeout(int) {}
};

class PubSubClient {
  public:
    explicit PubSubClient(WiFiClient&) {}
    void setServer(const char*, int) {}
    void setSocketTimeout(int) {}
    void setBufferSize(size_t size) { _size = size; }
    void setCallback(void (*callback)(char*, uint8_t*, unsigned int)) { _callback = callback; }
    bool connected() { return _connected = _connected && mockHasWifi && mockHasBroker; }
    bool connect(const char*, const char*, const char*, const char*, int, bool, const char*) {
      mockConnections++;
      _connected = mockHasBroker;
      if (!_connected)
        // waits for the broker
        mockMillis += 2000;
      return _connected;
    }
    void subscribe(const char* topic) { _topic = topic; }
    bool publish(const char* topic, const char* message, bool = false) {
      // longer messages are silently discarded by the library
      if (strlen(topic) + strlen(message) + 7 > _size)
        return false;
      mockPublished.push_back({topic, message});
      return true;
    }
    void loop() {
      if (mockCommands.empty())
        return;
      // payload is not a null-terminated string
      std::string payload = mockCommands.front() + "9";
      mockCommands.pop_front();
      _callback(&_topic[0], reinterpret_cast<uint8_t*>(&payload[0]), payload.size() - 1);
    }
  private:
    size_t _size = 256;
    bool _connected = false;
    std::string _topic;
    void (*_callback)(char*, uint8_t*, unsigned int) = nullptr;
};

//
// json
//
class JsonDocument {
  public:
    struct Value {
      std::string text;
      void operator=(const std::string& value) { text = "\"" + value + "\""; }
      void operator=(const char* value) { *this = std::string(value); }
      void operator=(int value) { text = std::to_string(value); }
    };
    Value& operator[](const char* key) {
      _values.push_back({key, Value()});
      return _values.back().second;
    }
    std::string text() const {
      std::string result;
      for (const auto& value : _values)
        result += (result.empty() ? "{\"" : ",\"") + value.first + "\":" + value.second.text;
      return result + "}";
    }
  private:
    std::deque<std::pair<std::string, Value>> _values;
};
template <size_t N> void serializeJson(const JsonDocument& json, char (&message)[N]) {
  const std::string text = json.text();
  if (text.size() >= N)
    // truncated message
    abort();
  strcpy(message, text.c_str());
}
