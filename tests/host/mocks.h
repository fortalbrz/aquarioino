// Minimal Arduino (and libraries) replacement: runs the sketch on a computer, with a simulated clock.
#pragma once
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <string>
#include <vector>

typedef uint8_t byte;
#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define LED_BUILTIN 13
#define A6 60
#define PSTR(s) (s)
#define PROGMEM
#define strcmp_P strcmp
#define strstr_P strstr
#define strncmp_P strncmp
#define sscanf_P sscanf
#define snprintf_P snprintf
#define bitRead(value, bit) (((value) >> (bit)) & 0x01)
#define bitSet(value, bit) ((value) |= (1UL << (bit)))
#define bitClear(value, bit) ((value) &= ~(1UL << (bit)))
#define bitWrite(value, bit, b) ((b) ? bitSet(value, bit) : bitClear(value, bit))
class __FlashStringHelper;
#define F(s) (reinterpret_cast<const __FlashStringHelper*>(s))

//
// simulated hardware
//
inline unsigned long mockMillis = 0;
inline int mockPins[70];
inline int mockAnalog = 512;
inline uint8_t mockEeprom[4096];
inline uint32_t mockClockBase = 0;                 // unix time at "mockMillis = 0"
inline bool mockHasClock = true;
inline float mockWaterTemperature = 27;
inline float mockAirTemperature = 25;
inline float mockHumidity = 60;
inline int32_t mockPressure = 101300;
inline bool mockClockFails = false;                // clock stops answering
inline bool mockHasEthernet = true;
inline int mockMaintain = 0;                       // result of the DHCP lease renewal
inline int mockMaintainCalls = 0;
inline bool mockHasBroker = true;
inline int mockAvailabilityCalls = 0;
inline bool mockAvailableOnConnect = false;       // availability when the library publishes the default states
inline bool mockLastWill = false;
inline std::string mockBroker;
inline std::vector<std::string> mockSubscribed;
inline bool mockAvailable = false;                // availability of the home assistant entities
inline int mockFeederPulses = 0;                   // feeder relay activations
inline int mockConnections = 0;                    // MQTT connection attempts
inline std::vector<std::pair<std::string, std::string>> mockPublished;
inline std::string mockLcd[2];

inline unsigned long millis() { return mockMillis; }
inline void delay(unsigned long ms) { mockMillis += ms; }
inline void delayMicroseconds(unsigned int) {}
inline void pinMode(int, int) {}
inline int digitalRead(int pin) { return mockPins[pin]; }
inline void digitalWrite(int pin, int value) {
  if (pin == 15 && mockPins[pin] == HIGH && value == LOW)
    mockFeederPulses++;
  mockPins[pin] = value;
}
inline int analogRead(int) { return mockAnalog; }
#ifndef _WIN32
inline char* strlwr(char* s) {
  for (char* c = s; *c; c++)
    *c = (char)tolower(*c);
  return s;
}
#endif

class Print {
  public:
    virtual ~Print() {}
    virtual size_t write(uint8_t) = 0;
    size_t print(const char* s) {
      while (*s)
        write((uint8_t)*s++);
      return 0;
    }
    size_t print(const __FlashStringHelper* s) { return print(reinterpret_cast<const char*>(s)); }
    size_t print(char c) { return write((uint8_t)c); }
    size_t print(int value) { return print(std::to_string(value).c_str()); }
    size_t print(double value, int digits = 2) {
      char text[40];
      snprintf(text, sizeof(text), "%.*f", digits, value);
      return print(text);
    }
};

// serial port with the real buffers and speed
class MockSerial {
  public:
    explicit MockSerial(size_t size) : _size(size) {}
    std::string sent;                              // bytes sent by the sketch
    std::function<void(uint8_t)> wire;             // connected device
    bool stuck = false;                            // transmission buffer is always full
    unsigned long baud = 0;
    int rxPin = -1, txPin = -1;
    void begin(unsigned long speed, int = 0, int rx = -1, int tx = -1) {
      baud = speed;
      rxPin = rx;
      txPin = tx;
      _bytesPerMs = baud / 10000.0;
    }
    void setRxBufferSize(size_t size) { _size = size; }
    int availableForWrite() {
      drain();
      return stuck ? 0 : 63 - (int)ceil(_pending);
    }
    size_t write(uint8_t c) {
      if (stuck)
        abort();                                   // the sketch would wait forever
      while (availableForWrite() < 1)
        mockMillis++;
      _pending++;
      sent += (char)c;
      if (wire)
        wire(c);
      return 1;
    }
    size_t write(const char* text, size_t length) {
      for (size_t i = 0; i < length; i++)
        write((uint8_t)text[i]);
      return length;
    }
    int available() { return (int)_received.size(); }
    int read() {
      if (_received.empty())
        return -1;
      const uint8_t c = _received[0];
      _received.erase(0, 1);
      return c;
    }
    void receive(const std::string& text) {
      for (char c : text)
        if (_received.size() < _size)
          _received += c;                          // bytes are lost if the sketch does not read them
    }
  private:
    void drain() {
      _pending = std::max(0.0, _pending - (mockMillis - _last) * _bytesPerMs);
      _last = mockMillis;
    }
    std::string _received;
    size_t _size;
    double _pending = 0, _bytesPerMs = 1;
    unsigned long _last = 0;
};
inline MockSerial Serial1(63);

struct MockEeprom {
  uint8_t read(int address) { return mockEeprom[address]; }
  void update(int address, uint8_t value) { mockEeprom[address] = value; }
  template <typename T> void get(int address, T& value) { memcpy(&value, mockEeprom + address, sizeof(T)); }
  template <typename T> void put(int address, const T& value) { memcpy(mockEeprom + address, &value, sizeof(T)); }
};
inline MockEeprom EEPROM;

struct MockWire {
  void begin() {}
};
inline MockWire Wire;

class LiquidCrystal {
  public:
    LiquidCrystal(int, int, int, int, int, int) {}
    void begin(int, int) {}
    void clear() {}
    void setCursor(int, int row) { _row = row; }
    void print(const char* s) { mockLcd[_row] = s; }
    void print(const __FlashStringHelper* s) { print(reinterpret_cast<const char*>(s)); }
  private:
    int _row = 0;
};

//
// clock
//
class DateTime {
  public:
    DateTime() : DateTime(2000, 1, 1) {}
    DateTime(int year, int month, int day, int hour = 0, int minute = 0, int second = 0)
      : _year(year), _month(month), _day(day), _hour(hour), _minute(minute), _second(second) {}
    DateTime(const __FlashStringHelper*, const __FlashStringHelper*) : DateTime(2024, 1, 1) {}
    explicit DateTime(uint32_t time) {
      const uint32_t seconds = time % 86400;
      _hour = seconds / 3600;
      _minute = seconds / 60 % 60;
      _second = seconds % 60;
      // civil from days
      const long z = time / 86400 + 719468;
      const long era = z / 146097;
      const long doe = z - era * 146097;
      const long yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
      const long doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
      const long mp = (5 * doy + 2) / 153;
      _day = doy - (153 * mp + 2) / 5 + 1;
      _month = mp < 10 ? mp + 3 : mp - 9;
      _year = yoe + era * 400 + (_month <= 2);
    }
    uint32_t unixtime() const {
      // days from civil
      const long y = _year - (_month <= 2);
      const long era = y / 400;
      const long yoe = y - era * 400;
      const long doy = (153 * (_month > 2 ? _month - 3 : _month + 9) + 2) / 5 + _day - 1;
      const long doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
      return (era * 146097 + doe - 719468) * 86400UL + _hour * 3600UL + _minute * 60UL + _second;
    }
    bool isValid() const {
      const DateTime other(unixtime());
      return _hour < 24 && _minute < 60 && _second < 60 && _month >= 1 && _month <= 12 && other._day == _day && other._month == _month;
    }
    int year() const { return _year; }
    int month() const { return _month; }
    int day() const { return _day; }
    int hour() const { return _hour; }
    int minute() const { return _minute; }
    int second() const { return _second; }
  private:
    int _year, _month, _day, _hour, _minute, _second;
};

class RTC_DS3231 {
  public:
    bool begin() { return mockHasClock; }
    bool lostPower() { return false; }
    void adjust(const DateTime& time) { mockClockBase = time.unixtime() - mockMillis / 1000; }
    DateTime now() { return mockClockFails ? DateTime(2000, 0, 0) : DateTime(uint32_t(mockClockBase + mockMillis / 1000)); }
};

//
// sensors
//
class OneWire {
  public:
    explicit OneWire(int) {}
};

class DallasTemperature {
  public:
    explicit DallasTemperature(OneWire*) {}
    void begin() {}
    void setWaitForConversion(bool) {}
    void requestTemperatures() {}
    float getTempCByIndex(int) { return mockWaterTemperature; }
};

#define DHT11 11
class DHT {
  public:
    DHT(int, int) {}
    void begin() {}
    float readTemperature() { return mockAirTemperature; }
    float readHumidity() { return mockHumidity; }
};

class Adafruit_BMP085 {
  public:
    bool begin() { return true; }
    int32_t readPressure() { return mockPressure; }
};

//
// network and home assistant
//
enum EthernetHardwareStatus { EthernetNoHardware, EthernetENC28J60 };
class Client {};
class EthernetClient : public Client {
  public:
    void setConnectionTimeout(uint16_t) {}
};
struct MockEthernet {
  void init(int) {}
  EthernetHardwareStatus hardwareStatus() { return mockHasEthernet ? EthernetENC28J60 : EthernetNoHardware; }
  int begin(uint8_t*, unsigned long, unsigned long) { return 1; }
  int maintain() {
    mockMaintainCalls++;
    return mockMaintain;
  }
};
inline MockEthernet Ethernet;

class HADevice {
  public:
    HADevice(const byte*, uint16_t) {}
    void setName(const char*) {}
    void setSoftwareVersion(const char*) {}
    void setManufacturer(const char*) {}
    void enableSharedAvailability() {}
    void enableLastWill() { mockLastWill = true; }
    void setAvailability(bool available) {
      mockAvailable = available;
      mockAvailabilityCalls++;
    }
};

class HAMqtt {
  public:
    HAMqtt(Client&, HADevice&, uint8_t) {}
    void setDiscoveryPrefix(const char*) {}
    void setDataPrefix(const char*) {}
    void onMessage(void (*callback)(const char*, const uint8_t*, uint16_t)) { message = callback; }
    void onConnected(void (*callback)()) { _connected = callback; }
    void begin(const char* address, uint16_t, const char*, const char*) { mockBroker = address; }
    bool isConnected() { return _isConnected && mockHasBroker; }
    void loop() {
      if (isConnected())
        return;
      mockConnections++;
      _isConnected = mockHasBroker;
      if (_isConnected) {
        mockSubscribed.clear();
        _connected();
        mockAvailableOnConnect = mockAvailable;
      }
    }
    void subscribe(const char* topic) { mockSubscribed.push_back(topic); }
    bool beginPublish(const char* topic, uint16_t size, bool = false) {
      mockPublished.push_back({topic, ""});
      _size = size;
      return true;
    }
    void writePayload(const uint8_t* data, uint16_t length) { mockPublished.back().second.append((const char*)data, length); }
    void writePayload(const char* data, uint16_t length) { mockPublished.back().second.append(data, length); }
    bool endPublish() {
      // the size must be the announced one, or the MQTT stream is corrupted
      if (mockPublished.back().second.size() != _size)
        abort();
      return true;
    }
    void (*message)(const char*, const uint8_t*, uint16_t) = nullptr;
  private:
    void (*_connected)() = nullptr;
    bool _isConnected = false;
    size_t _size = 0;
};

class HANumeric {
  public:
    HANumeric(float value) : _value(value) {}
    bool isSet() const { return true; }
    float toFloat() const { return _value; }
  private:
    float _value;
};

template <typename T> class MockEntity {
  public:
    explicit MockEntity(const char*) {}
    void setName(const char*) {}
    void setDeviceClass(const char*) {}
    void setUnitOfMeasurement(const char*) {}
    void setMin(float) {}
    void setMax(float) {}
    void setStep(float) {}
    bool setState(T value) {
      state = value;
      updates++;
      return true;
    }
    bool setValue(T value) { return setState(value); }
    T state = T();
    int updates = 0;
};
class HASensor : public MockEntity<std::string> { using MockEntity::MockEntity; };
class HABinarySensor : public MockEntity<bool> { using MockEntity::MockEntity; };
class HASensorNumber : public HASensor {
  public:
    enum { PrecisionP0, PrecisionP1 };
    HASensorNumber(const char* id, int) : HASensor(id) {}
    bool setValue(float value) {
      state = value;
      return true;
    }
    float state = 0;
};
class HASwitch : public MockEntity<bool> {
  public:
    using MockEntity::MockEntity;
    void onCommand(void (*callback)(bool, HASwitch*)) { command = callback; }
    void (*command)(bool, HASwitch*) = nullptr;
};
class HALight : public MockEntity<bool> {
  public:
    using MockEntity::MockEntity;
    void onStateCommand(void (*callback)(bool, HALight*)) { command = callback; }
    void (*command)(bool, HALight*) = nullptr;
};
class HAButton : public MockEntity<bool> {
  public:
    using MockEntity::MockEntity;
    void onCommand(void (*callback)(HAButton*)) { command = callback; }
    void (*command)(HAButton*) = nullptr;
};
class HANumber : public MockEntity<float> {
  public:
    enum { PrecisionP0, PrecisionP1 };
    HANumber(const char* id, int) : MockEntity(id) {}
    void onCommand(void (*callback)(HANumeric, HANumber*)) { command = callback; }
    void (*command)(HANumeric, HANumber*) = nullptr;
};
