// Mega side of the serial link with the wi-fi module: runs the real sketch with USE_WIFI_MODULE=true (see "run.py")
#include "mocks.h"
#include "aquarioino.ino"

static std::vector<std::string> mockCommands;      // not used
static std::map<int, void (*)()> mockInterrupts;   // not used
#include "check.h"

static std::map<std::string, std::string> values;  // values sent by the Mega...
static std::map<std::string, unsigned long> times; // ...and when
static std::vector<std::string> answers;
static std::string json;
static size_t jsonSize = 0;

static std::string withChecksum(const std::string& content) {
  char end[8];
  snprintf(end, sizeof(end), "*%02X\n", crc8(content.c_str()));
  return content + end;
}

static void readLines() {
  // all lines must be valid
  size_t end;
  while ((end = Serial1.sent.find('\n')) != std::string::npos) {
    const std::string line = Serial1.sent.substr(0, end);
    Serial1.sent.erase(0, end + 1);
    CHECK(line.size() >= 4 && line.size() <= 62);
    const std::string content = line.substr(0, line.size() - 3);
    CHECK(withChecksum(content) == line + "\n");
    if (content[0] == 'v') {
      const size_t space = content.find(' ', 2);
      const std::string name = content.substr(2, space - 2);
      values[name] = content.substr(space + 1);
      times[name] = mockMillis;
    }
    else if (content[0] == 'a')
      answers.push_back(content);
    else if (content[0] == 'b') {
      jsonSize = atoi(content.c_str() + 2);
      json = "";
    }
    else if (content[0] == 'j')
      json += content.substr(2);
    else
      CHECK(content == "e");
  }
}

static void go(double seconds) {
  const unsigned long end = mockMillis + (unsigned long)(seconds * 1000);
  while (mockMillis < end) {
    loop();
    mockMillis += 5;
    readLines();
  }
}

static void sendLine(const std::string& content) {
  Serial1.receive(withChecksum(content));
  go(0.3);
}

static void begin(const char* name) {
  currentTest = name;
  printf("- %s\n", name);
  mockPins[DRAIN_WATER_LOW_LEVEL_SENSOR_PIN] = mockPins[SUMP_WATER_LOW_LEVEL_SENSOR_PIN] = HIGH;
  Serial1.stuck = false;
  answers.clear();
  go(12);                                          // forgets the last command
  answers.clear();
}

static void testChecksum() {
  begin("checksum");
  CHECK(crc8("123456789") == 0xF4);                // reference value of CRC-8 (polynomial 0x07)
  CHECK(crc8("") == 0);
}

static void testValues() {
  begin("values");
  const char* names[] = {"state", "alarm", "forecast", "temp", "ph", "air_temp", "humidity", "pressure", "drain_low", "sump_low", "light", "filter",
    "heater", "cooler", "sump", "repo", "drain", "timers", "feeder", "temp_max", "temp_min", "ph_max", "ph_min", "turns"};
  values.clear();
  go(12);
  for (const char* name : names)
    if (!values.count(name)) {
      printf("missing: %s\n", name);
      CHECK(false);
    }
  CHECK(values.size() == 24);
  CHECK(values["state"] == "running" && values["alarm"] == "ok" && values["forecast"] == "unknown");
  CHECK(values["temp"] == "27.0" && values["humidity"] == "60" && values["drain_low"] == "off" && values["temp_max"] == "29.1");
  CHECK(values["light"] == "on" && values["drain"] == "off" && values["timers"] == "on");

  // changes are sent soon, and only them
  times.clear();
  const unsigned long start = mockMillis;
  setOverride(RELAY_LIGHTS, false);
  go(1);
  CHECK(values["light"] == "off" && times["light"] - start < 1000);
  setOverride(RELAY_LIGHTS, true);

  mockWaterTemperature = -127;
  go(60);
  CHECK(values["temp"] == "-" && values["alarm"] == "temperature sensor failure");
  mockWaterTemperature = 27;
  go(30);
  CHECK(values["temp"] == "27.0" && values["alarm"] == "ok");
}

static void testCommands() {
  begin("commands");
  sendLine("c 7 turn off: light");
  CHECK(answers == std::vector<std::string>{"a 7 ok"} && !on(RELAY_LIGHTS_PIN) && values["light"] == "off");
  sendLine("c 8 turn on: pump");
  sendLine("c 9 ");
  CHECK(answers.size() == 3 && answers[1] == "a 8 invalid" && answers[2] == "a 9 invalid");
  sendLine("c 10 turn on: light");
  CHECK(on(RELAY_LIGHTS_PIN));

  begin("a repeated command is executed once");
  mockFeederPulses = 0;
  sendLine("c 11 feed");
  sendLine("c 11 feed");
  go(3);
  sendLine("c 11 feed");
  CHECK(answers == (std::vector<std::string>{"a 11 ok", "a 11 ok", "a 11 ok"}) && mockFeederPulses == 1);
  go(8);
  sendLine("c 11 feed");
  CHECK(answers.size() == 4 && mockFeederPulses == 2);     // module was restarted
  sendLine("c 11 turn off: light");
  CHECK(!on(RELAY_LIGHTS_PIN));                            // same id, but another command
  sendLine("c 12 turn on: light");

  begin("commands with the same hash");
  CHECK(linkHash("c 60 turn on: cooler") == linkHash("c 61 relays on"));
  sendLine("c 59 turn off: heater");
  sendLine("c 60 turn on: cooler");
  CHECK(!on(RELAY_HEATER_PIN));
  sendLine("c 61 relays on");
  CHECK(on(RELAY_HEATER_PIN) && answers.back() == "a 61 ok");
  sendLine("c 62 restart");

  begin("the longest line fits");
  sendLine("c 255 " + std::string(52, 'x'));
  CHECK(answers == std::vector<std::string>{"a 255 invalid"});
}

static void testNoise() {
  begin("noise");
  std::string line = withChecksum("c 20 turn off: light");
  line[line.size() - 2] ^= 1;
  Serial1.receive(line);
  go(0.3);
  for (const char* content : {"", "c", "c ", "c x feed", "c 21", "c 256 feed", "c -1 feed", "feed", "v light off"})
    sendLine(content);
  for (const char* text : {"\n", "*\n", "*00", "\n", "c 22 turn off: light\n", "c 23 turn off: light*\n"})
    Serial1.receive(text);
  go(0.3);
  CHECK(answers.empty() && on(RELAY_LIGHTS_PIN));

  for (int i = 0; i < 10; i++) {
    Serial1.receive(std::string(20, 'z'));
    go(0.1);
  }
  Serial1.receive("\n");
  sendLine("c 24 turn off: light");
  CHECK(answers == std::vector<std::string>{"a 24 ok"} && !on(RELAY_LIGHTS_PIN));

  // cut line: it is joined to the next one, but the following is fine
  answers.clear();
  Serial1.receive("c 25 turn o");
  sendLine("c 26 turn on: light");
  CHECK(answers.empty() && !on(RELAY_LIGHTS_PIN));
  sendLine("c 26 turn on: light");
  CHECK(answers == std::vector<std::string>{"a 26 ok"} && on(RELAY_LIGHTS_PIN));
}

static void testJson() {
  begin("states message (json)");
  json = "";
  sendLine("c 30 states");
  go(1);
  CHECK(answers == std::vector<std::string>{"a 30 ok"});
  CHECK(!json.empty() && json.size() == jsonSize);
  // validated by "run.py"
  printf("JSON %s\n", json.c_str());

  begin("states message waits for the pumps that may flood");
  setOverride(RELAY_DRAIN, true);
  go(0.5);
  json = "";
  sendLine("c 31 states");
  go(5);
  CHECK(on(RELAY_DRAIN_PUMP_PIN) && answers == std::vector<std::string>{"a 31 ok"} && json.empty());
  CHECK(mockMillis - times["temp"] < 11000);       // values are still sent
  setOverride(RELAY_DRAIN, false);
  go(2);
  CHECK(!json.empty() && json.size() == jsonSize);
}

static void testFullBuffer() {
  begin("control goes on if nothing can be sent");
  Serial1.stuck = true;                            // writing now is an error
  mockPins[SUMP_WATER_LOW_LEVEL_SENSOR_PIN] = LOW;
  Serial1.receive(withChecksum("c 40 states"));
  go(10);
  CHECK(!on(RELAY_SUMP_PUMP_PIN) && answers.empty());
  mockPins[SUMP_WATER_LOW_LEVEL_SENSOR_PIN] = HIGH;
  Serial1.stuck = false;
  json = "";
  go(25);                                          // the level sensor needs 20 s
  CHECK(answers == std::vector<std::string>{"a 40 ok"} && !json.empty() && on(RELAY_SUMP_PUMP_PIN));
}

int main() {
  for (int& pin : mockPins)
    pin = HIGH;
  memset(mockEeprom, 0xFF, sizeof(mockEeprom));
  mockAnalog = 468;                                // pH 8.2
  mockClockBase = DateTime(2026, 5, 10, 10, 0).unixtime();
  setup();
  currentTest = "startup";
  // a command sent before a reset may be repeated now: it is not executed
  mockFeederPulses = 0;
  for (int i = 0; i < 5; i++) {
    sendLine("c 1 feed");
    go(0.8);
  }
  CHECK(answers.empty() && mockFeederPulses == 0);
  go(3);
  sendLine("c 1 feed");
  CHECK(answers.size() == 1);
  testChecksum();
  testValues();
  testCommands();
  testNoise();
  testJson();
  testFullBuffer();
  return report();
}
