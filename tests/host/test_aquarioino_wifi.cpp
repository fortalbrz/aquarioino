// Runs the real sketch of the wi-fi module (aquarioino_wifi.ino): this test plays the Mega (see "run.py")
#include "mocks_esp32.h"
#include "aquarioino_wifi.ino"

static std::vector<std::string> mockCommands;      // not used
static std::map<int, void (*)()> mockInterrupts;   // not used
#include "check.h"

static std::vector<std::string> received;          // commands received by the Mega
static std::map<std::string, std::string> state = {  // values sent by the Mega
  {"state", "running"}, {"alarm", "ok"}, {"forecast", "unknown"}, {"temp", "27.0"}, {"ph", "8.2"}, {"air_temp", "25.0"}, {"humidity", "60"},
  {"pressure", "1013"}, {"drain_low", "off"}, {"sump_low", "off"}, {"light", "on"}, {"filter", "on"}, {"heater", "on"}, {"cooler", "off"},
  {"sump", "on"}, {"repo", "off"}, {"drain", "off"}, {"timers", "on"}, {"feeder", "on"}, {"temp_max", "29.1"}, {"temp_min", "26.0"},
  {"ph_max", "8.9"}, {"ph_min", "7.5"}, {"turns", "2"}};
static bool answering = true;
static bool alive = true;                          // the Mega sends all values each second
static unsigned long lastAlive = 0;

static void mega(const std::string& content) {
  char end[8];
  snprintf(end, sizeof(end), "*%02X\n", crc8(content.c_str()));
  Serial2.receive(content + end);
  const size_t space = content.find(' ', 2);
  if (content[0] == 'v' && space != std::string::npos && state.count(content.substr(2, space - 2)))
    state[content.substr(2, space - 2)] = content.substr(space + 1);
}

static void go(double seconds) {
  const unsigned long start = mockMillis;
  while (mockMillis - start < (unsigned long)(seconds * 1000)) {
    if (alive && mockMillis - lastAlive >= 1000) {
      lastAlive = mockMillis;
      for (const auto& value : std::map<std::string, std::string>(state))
        mega("v " + value.first + " " + value.second);
    }
    loop();
    mockMillis += 5;
    size_t end;
    while ((end = Serial2.sent.find('\n')) != std::string::npos) {
      const std::string line = Serial2.sent.substr(0, end);
      Serial2.sent.erase(0, end + 1);
      CHECK(line.size() <= 62 && line.substr(0, 2) == "c ");
      const std::string content = line.substr(0, line.size() - 3);
      char checksum[8];
      snprintf(checksum, sizeof(checksum), "*%02X", crc8(content.c_str()));
      CHECK(content + checksum == line);
      const size_t space = content.find(' ', 2);
      received.push_back(content.substr(space + 1));
      if (answering)
        mega("a " + content.substr(2, space - 2) + " ok");
    }
  }
}

static void begin(const char* name) {
  currentTest = name;
  printf("- %s\n", name);
  mockHasWifi = mockHasBroker = alive = answering = true;
  go(6);
  received.clear();
  mockPublished.clear();
}

static void send(const char* topic, const char* text) {
  // MQTT payload is not a null-terminated string
  std::vector<uint8_t> payload(text, text + strlen(text));
  payload.push_back('9');
  mqtt.message(topic, payload.data(), (uint16_t)strlen(text));
}

typedef std::vector<std::string> Texts;

static void testValues() {
  begin("values reach the entities");
  for (const char* line : {"v state pwc", "v alarm temperature sensor failure", "v forecast light rain", "v temp 26.3", "v ph 7.4", "v air_temp 21.5",
      "v humidity 61", "v pressure 1013", "v drain_low on", "v sump_low on", "v light on", "v filter on", "v heater on", "v cooler on", "v sump on",
      "v repo on", "v drain on", "v timers on", "v feeder on", "v temp_max 30.5", "v temp_min 25.5", "v ph_max 8.9", "v ph_min 7.1", "v turns 3"})
    mega(line);
  alive = false;
  go(0.5);
  CHECK(sensorState.state == "pwc" && sensorAlarm.state == "temperature sensor failure" && sensorWeatherForecast.state == "light rain");
  CHECK(fabs(sensorWaterTemp.state - 26.3) < 0.01 && fabs(sensorWaterPh.state - 7.4) < 0.01 && fabs(sensorAirTemp.state - 21.5) < 0.01);
  CHECK(sensorAirHumidity.state == 61 && sensorAirPressure.state == 1013 && sensorDrainLevel.state && sensorSumpLevel.state);
  CHECK(chkLightSwitch.state && chkFilterSwitch.state && chkHeaterSwitch.state && chkCoolerSwitch.state && chkSumpSwitch.state);
  CHECK(chkRepositionSwitch.state && chkDrainSwitch.state && chkTimersSwitch.state && chkFeederTimersSwitch.state);
  CHECK(fabs(lblTemperatureMax.state - 30.5) < 0.01 && fabs(lblTemperatureMin.state - 25.5) < 0.01 && lblFeederTurns.state == 3);
  CHECK(fabs(lblPhMax.state - 8.9) < 0.01 && fabs(lblPhMin.state - 7.1) < 0.01);

  mega("v light off");
  mega("v temp -");
  for (const char* line : {"v", "v ", "v light", "v lights on", "v color 1", "x light on", ""})
    mega(line);
  Serial2.receive("v heater off*00\n");
  Serial2.receive("v heater off\n\n*\n");
  Serial2.receive(std::string(200, 'z') + "\n");
  mega("v cooler off");
  go(0.5);
  CHECK(!chkLightSwitch.state && fabs(sensorWaterTemp.state - 26.3) < 0.01 && chkHeaterSwitch.state && !chkCoolerSwitch.state);
}

static void testCommands() {
  begin("entities send commands");
  struct { HASwitch* entity; const char* on; const char* off; } switches[] = {
    {&chkFilterSwitch, "turn on: filter", "turn off: filter"}, {&chkHeaterSwitch, "turn on: heater", "turn off: heater"},
    {&chkCoolerSwitch, "turn on: cooler", "turn off: cooler"}, {&chkSumpSwitch, "turn on: sump", "turn off: sump"},
    {&chkDrainSwitch, "turn on: drain", "turn off: drain"}, {&chkRepositionSwitch, "turn on: repo", "turn off: repo"},
    {&chkTimersSwitch, "enable timers", "disable timers"}, {&chkFeederTimersSwitch, "enable feeder", "disable feeder"}};
  for (auto& s : switches) {
    received.clear();
    s.entity->command(true, s.entity);
    s.entity->command(false, s.entity);
    go(0.2);
    CHECK(received == (Texts{s.on, s.off}));
  }
  received.clear();
  chkLightSwitch.command(true, &chkLightSwitch);
  chkLightSwitch.command(false, &chkLightSwitch);
  for (HAButton* button : {&btnTurnOff, &btnRestart, &btnManualCleaning, &btnStartPWC, &btnFeed, &btnSave})
    button->command(button);
  go(0.5);
  CHECK(received == (Texts{"turn on: light", "turn off: light", "off", "restart", "manual", "pwc", "feed", "save"}));
  received.clear();
  lblTemperatureMax.command(HANumeric(30.5), &lblTemperatureMax);
  lblTemperatureMin.command(HANumeric(25), &lblTemperatureMin);
  lblPhMax.command(HANumeric(8.9), &lblPhMax);
  lblPhMin.command(HANumeric(7), &lblPhMin);
  lblFeederTurns.command(HANumeric(3), &lblFeederTurns);
  go(0.5);
  CHECK(received == (Texts{"set temp max: 30.5", "set temp min: 25.0", "set ph max: 8.9", "set ph min: 7.0", "set feeder turns: 3"}));

  begin("text commands and time");
  send(MQTT_COMMAND_TOPIC, "add timer: 1 0 2 0 light");
  send(MQTT_TIME_SYNC_TOPIC, "25 12 2026 21 43 07");
  send("other/topic", "feed");
  send(MQTT_COMMAND_TOPIC, "two\nlines");
  send(MQTT_COMMAND_TOPIC, std::string(53, 'x').c_str());
  send(MQTT_COMMAND_TOPIC, std::string(300, 'x').c_str());
  send(MQTT_TIME_SYNC_TOPIC, std::string(50, '1').c_str());
  send(MQTT_COMMAND_TOPIC, std::string(52, 'y').c_str());
  go(0.5);
  CHECK(received == (Texts{"add timer: 1 0 2 0 light", "time: 25 12 2026 21 43 07", std::string(52, 'y')}));
}

static void testRetries() {
  begin("commands without answer are repeated 3 times");
  answering = false;
  btnFeed.command(&btnFeed);
  go(0.9);
  CHECK(received.size() == 1);
  go(1);
  CHECK(received.size() == 2);
  go(10);
  CHECK(received == (Texts{"feed", "feed", "feed"}));
  answering = true;
  btnSave.command(&btnSave);
  go(2);
  CHECK(received.size() == 4 && received[3] == "save");

  begin("wrong answers are ignored");
  answering = false;
  btnFeed.command(&btnFeed);
  go(0.2);
  for (const char* line : {"a 999 ok", "a", "a x ok"})
    mega(line);
  go(1);
  CHECK(received.size() == 2);

  begin("old commands are not executed");
  answering = false;
  for (int i = 0; i < 40; i++)                     // more than the queue size
    chkDrainSwitch.command(true, &chkDrainSwitch);
  go(5.5);
  answering = true;
  received.clear();
  go(10);
  CHECK(received.empty());
}

static void testSilence() {
  begin("unavailable without the Mega");
  CHECK(mockAvailable);
  alive = false;
  go(28);
  CHECK(mockAvailable);
  go(3);
  CHECK(!mockAvailable);
  chkDrainSwitch.command(true, &chkDrainSwitch);
  go(1);
  CHECK(received.empty());
  Serial2.receive("noise*00\n");
  go(0.1);
  CHECK(!mockAvailable);
  mega("v light on");
  go(1);
  CHECK(!mockAvailable);                           // some values are still unknown
  alive = true;
  go(3);
  CHECK(mockAvailable && received.empty());
  mockAvailabilityCalls = 0;
  go(125);
  CHECK(mockAvailabilityCalls == 2 && mockAvailable);
}

static void testNetwork() {
  begin("text sensors are published again after a reconnection");
  mega("v state running");
  mega("v alarm ok");
  go(0.2);
  const int updates = sensorAlarm.updates;
  mega("v alarm ok");
  go(1);
  CHECK(sensorAlarm.updates == updates);
  mockHasBroker = false;
  go(30);
  mega("v state manual");
  go(1);
  CHECK(sensorState.state == "running");
  mockHasBroker = true;
  go(15);
  CHECK(sensorState.state == "manual" && sensorAlarm.updates == updates + 1);
  // the library publishes "off" for all switches when it connects: entities should not be available yet
  CHECK(!mockAvailableOnConnect && mockAvailable);
  CHECK(mockSubscribed == (Texts{MQTT_COMMAND_TOPIC, MQTT_TIME_SYNC_TOPIC}));

  begin("wi-fi reconnection");
  mockHasWifi = false;
  mockWifiConnections = mockConnections = 0;
  go(100);
  CHECK(mockWifiConnections >= 2 && mockWifiConnections <= 4 && mockConnections == 0);
}

static void testJson() {
  begin("states json");
  for (const char* line : {"b 13", "j {\"a\": 1,", "j  \"b\"}", "e"})
    mega(line);
  go(0.2);
  CHECK(mockPublished.size() == 1 && mockPublished[0].first == MQTT_STATES_TOPIC && mockPublished[0].second == "{\"a\": 1, \"b\"}");
  mockPublished.clear();
  for (const char* line : {"b 13", "j {\"a\": 1,", "e", "e", "j x", "e", "b 3", "j abcd", "e", "b 0", "e", "b 999999", "j x", "e", "b -1", "e"})
    mega(line);
  go(0.2);
  CHECK(mockPublished.empty());

  begin("commands wait for the end of the json");
  mega("b 4");
  mega("j ab");
  go(0.1);
  btnFeed.command(&btnFeed);
  go(0.3);
  CHECK(received.empty());
  mega("j cd");
  mega("e");
  go(0.1);
  CHECK(received == Texts{"feed"} && mockPublished.size() == 1);
  mega("b 4");                                     // never ends
  go(0.1);
  received.clear();
  btnFeed.command(&btnFeed);
  go(3);
  CHECK(received == Texts{"feed"});
}

int main() {
  mockHasWifi = true;
  setup();
  currentTest = "startup";
  CHECK(!mockAvailable && mockLastWill && mockBroker == MQTT_BROKER_ADDRESS);
  CHECK(Serial2.rxPin == 16 && Serial2.txPin == 17 && Serial2.baud == 38400 && _commandId == 254);
  alive = false;
  mega("v light on");
  go(1);
  CHECK(!mockAvailable);
  testValues();
  testCommands();
  testRetries();
  testSilence();
  testNetwork();
  testJson();
  return report();
}
