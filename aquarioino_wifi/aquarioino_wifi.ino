//------------------------------------------------------------------------------------------------------------------
//
// AQUARIOINO_WIFI.INO - wi-fi module (ESP32) of the aquarioino
//
// Connects the aquarioino (Arduino Mega) to home assistant by wi-fi, instead of the RJ45 cable and the ethernet module.
// This sketch runs on an ESP32 connected to the serial port 1 of the Mega: all the aquarium control (and all the safety
// rules) stays on the Mega, which keeps working if this module or the wi-fi fails.
//
// usage:
//  1) "aquarioino.ino" (Mega): set "USE_WIFI_MODULE" to true
//  2) this file (ESP32): set the wi-fi and MQTT settings below
//  3) wiring: see the docs - [IMPORTANT] two relays use other pins, and the ESP32 is a 3.3v board!
//
// source code: https://github.com/fortalbrz/aquarioino
// see readme: https://github.com/fortalbrz/aquarioino#readme
//
// board: "ESP32 Dev Module" (ESP32-WROOM-32)
// libraries: home-assistant-integration (2.1.0)
//
//------------------------------------------------------------------------------------------------------------------
#include <WiFi.h>
#include <ArduinoHA.h>
//
// wi-fi
//
#define WIFI_SSID "wifi-name"                      // wi-fi network name (2.4 GHz)
#define WIFI_PASSWORD "wifi-pass"                  // wi-fi network password
//
// MQTT (the same topics of the LAN version)
//
#define MQTT_BROKER_ADDRESS "192.168.68.93"        // MQTT broker server ip
#define MQTT_BROKER_PORT 1883                      // MQTT broker port
#define MQTT_USERNAME "mqtt-user"                  // can be omitted if not needed
#define MQTT_PASSWORD "mqtt-pass"                  // can be omitted if not needed
#define MQTT_DISCOVERY_TOPIC "homeassistant"       // MQTT discovery topic prefix
#define MQTT_STATES_TOPIC "aquarioino/state"       // MQTT state topic prefix
#define MQTT_COMMAND_TOPIC "aquarioino/cmd"        // MQTT topic for custom text commands
#define MQTT_TIME_SYNC_TOPIC "ha/datetime"         // [optional] home assistant MQTT topic that broadcast current date/time (see the docs)
#define MQTT_AVAILABILITY_TIME 60000UL             // time to send MQTT availability (default: 1 min)
//
// serial link with the Mega
//
#define LINK_RX_PIN 16                             // connected to the Mega pin 18 (TX1) - [IMPORTANT] by a voltage divider (5v to 3.3v)!
#define LINK_TX_PIN 17                             // connected to the Mega pin 19 (RX1)
#define LINK_BAUD_RATE 38400                       // the same of "aquarioino.ino"
#define LINK_TIMEOUT 30000UL                       // entities are "unavailable" if nothing is received from the Mega for this long
#define LINK_ANSWER_TIME 1000UL                    // time waiting for the answer of a command
#define LINK_ATTEMPTS 3                            // a command is sent up to 3 times...
#define LINK_COMMAND_MAX_AGE 5000UL                // ...and it is discarded after this time: an old "turn on" should not be executed later (keep it below "LINK_STARTUP_TIME" of "aquarioino.ino")
#define WIFI_RETRY_TIME 30000UL                    // retry time for the wi-fi connection
#define DEBUG_MODE false                           // enable/disables serial debugging messages (USB)

// limits (the same of "aquarioino.ino", that also checks them)
#define TEMP_MIN 10
#define TEMP_MAX 32
#define PH_MIN 3
#define PH_MAX 12
#define FEEDER_TURNS_MAX 10
#define NUMBER_STEP 0.1
#define MQTT_ENTITIES 32                           // maximum number of home assistant entities (30 in use)

#define LINK_LINE_SIZE 64                          // the Mega only stores 64 received bytes: do not change
#define LINK_COMMAND_SIZE 53                       // maximum command size (52 characters)
#define LINK_QUEUE_SIZE 32                         // commands waiting to be sent
#define LINK_RX_BUFFER_SIZE 4096                   // connecting to the broker may take some seconds
#define JSON_MAX_SIZE 32768

struct Command {
  char text[LINK_COMMAND_SIZE];
  unsigned long time;                              // when it was received
};

struct Value {
  const char* name;                                // see "writeLinkValue" on "aquarioino.ino"
  bool (*publish)(const char* text);
  char text[32];
  bool changed;
};

//--------------------------------------------------------------------------------------------------
//
// home assistant (the same device and entities of the LAN version)
//
//--------------------------------------------------------------------------------------------------
byte _mac[] = {0xF0, 0x24, 0xAF, 0xE6, 0x32, 0xA4};  // just the device id: do not change it (or home assistant shows another device)
WiFiClient client;
HADevice device(_mac, sizeof(_mac));
HAMqtt mqtt(client, device, MQTT_ENTITIES);

// sensors
HASensor sensorState("aquarioino_state_sensor");
HASensor sensorAlarm("aquarioino_alarm_sensor");
HASensor sensorWeatherForecast("aquarioino_weather_forecast_sensor");
HASensorNumber sensorWaterTemp("aquarioino_water_temperature_sensor", HASensorNumber::PrecisionP1);
HASensorNumber sensorWaterPh("aquarioino_water_ph_sensor", HASensorNumber::PrecisionP1);
HASensorNumber sensorAirTemp("aquarioino_air_temperature_sensor", HASensorNumber::PrecisionP1);
HASensorNumber sensorAirHumidity("aquarioino_air_humidity_sensor", HASensorNumber::PrecisionP0);
HASensorNumber sensorAirPressure("aquarioino_air_pressure_sensor", HASensorNumber::PrecisionP0);
HABinarySensor sensorDrainLevel("aquarioino_drain_low_level_sensor");
HABinarySensor sensorSumpLevel("aquarioino_sump_low_level_sensor");

// switches
HALight chkLightSwitch("aquarioino_lights");
HASwitch chkFilterSwitch("aquarioino_uv_filter_switch");
HASwitch chkHeaterSwitch("aquarioino_heater_switch");
HASwitch chkCoolerSwitch("aquarioino_cooler_switch");
HASwitch chkSumpSwitch("aquarioino_sump_pump_switch");
HASwitch chkDrainSwitch("aquarioino_drain_pump_switch");
HASwitch chkRepositionSwitch("aquarioino_reposition_pump_switch");
HASwitch chkTimersSwitch("aquarioino_timers_switch");
HASwitch chkFeederTimersSwitch("aquarioino_feeder_timers_switch");

// buttons
HAButton btnTurnOff("aquarioino_turn_off_button");
HAButton btnRestart("aquarioino_restart_button");
HAButton btnManualCleaning("aquarioino_manual_cleaning_button");
HAButton btnStartPWC("aquarioino_pwc_button");
HAButton btnFeed("aquarioino_feed_button");
HAButton btnSave("aquarioino_save_button");

// parameters
HANumber lblTemperatureMax("aquarioino_temperature_max", HANumber::PrecisionP1);
HANumber lblTemperatureMin("aquarioino_temperature_min", HANumber::PrecisionP1);
HANumber lblPhMax("aquarioino_ph_max", HANumber::PrecisionP1);
HANumber lblPhMin("aquarioino_ph_min", HANumber::PrecisionP1);
HANumber lblFeederTurns("aquarioino_feeder_turns", HANumber::PrecisionP0);

//--------------------------------------------------------------------------------------------------
//
// values received from the Mega
//
// each function returns false if the value should be published again later
//
//--------------------------------------------------------------------------------------------------
template <typename T> bool publishState(T& entity, const char* text) {
  const bool on = (strcmp(text, "on") == 0);
  if (!on && strcmp(text, "off") != 0)
    return true;
  return entity.setState(on);
}

bool parseNumber(const char* text, float& value) {
  // "-": sensor is not available
  char* end;
  value = strtof(text, &end);
  return end != text && *end == '\0';
}

bool publishNumber(HASensorNumber& entity, const char* text) {
  float value;
  return !parseNumber(text, value) || entity.setValue(value);
}

bool publishNumber(HANumber& entity, const char* text) {
  float value;
  return !parseNumber(text, value) || entity.setState(value);
}

Value _values[] = {
  {"state", [](const char* text) { return sensorState.setValue(text); }, "", false},
  {"alarm", [](const char* text) { return sensorAlarm.setValue(text); }, "", false},
  {"forecast", [](const char* text) { return sensorWeatherForecast.setValue(text); }, "", false},
  {"temp", [](const char* text) { return publishNumber(sensorWaterTemp, text); }, "", false},
  {"ph", [](const char* text) { return publishNumber(sensorWaterPh, text); }, "", false},
  {"air_temp", [](const char* text) { return publishNumber(sensorAirTemp, text); }, "", false},
  {"humidity", [](const char* text) { return publishNumber(sensorAirHumidity, text); }, "", false},
  {"pressure", [](const char* text) { return publishNumber(sensorAirPressure, text); }, "", false},
  {"drain_low", [](const char* text) { return publishState(sensorDrainLevel, text); }, "", false},
  {"sump_low", [](const char* text) { return publishState(sensorSumpLevel, text); }, "", false},
  {"light", [](const char* text) { return publishState(chkLightSwitch, text); }, "", false},
  {"filter", [](const char* text) { return publishState(chkFilterSwitch, text); }, "", false},
  {"heater", [](const char* text) { return publishState(chkHeaterSwitch, text); }, "", false},
  {"cooler", [](const char* text) { return publishState(chkCoolerSwitch, text); }, "", false},
  {"sump", [](const char* text) { return publishState(chkSumpSwitch, text); }, "", false},
  {"repo", [](const char* text) { return publishState(chkRepositionSwitch, text); }, "", false},
  {"drain", [](const char* text) { return publishState(chkDrainSwitch, text); }, "", false},
  {"timers", [](const char* text) { return publishState(chkTimersSwitch, text); }, "", false},
  {"feeder", [](const char* text) { return publishState(chkFeederTimersSwitch, text); }, "", false},
  {"temp_max", [](const char* text) { return publishNumber(lblTemperatureMax, text); }, "", false},
  {"temp_min", [](const char* text) { return publishNumber(lblTemperatureMin, text); }, "", false},
  {"ph_max", [](const char* text) { return publishNumber(lblPhMax, text); }, "", false},
  {"ph_min", [](const char* text) { return publishNumber(lblPhMin, text); }, "", false},
  {"turns", [](const char* text) { return publishNumber(lblFeederTurns, text); }, "", false},
};

// serial link
char _line[LINK_LINE_SIZE];                        // line that is being received
size_t _lineLength = 0;
bool _discardLine = false;                         // line is too long
bool _megaFound = false;                           // the Mega is answering
bool _published = false;                           // home assistant has the current values
unsigned long _lastLineTime = 0;                   // last valid line
// commands (circular queue)
Command _commands[LINK_QUEUE_SIZE];
size_t _firstCommand = 0;
size_t _commandCount = 0;
uint8_t _commandId = 0;
byte _attempts = 0;                                // attempts of the first command
unsigned long _lastAttemptTime = 0;
// states json
String _json;
size_t _jsonSize = 0;                              // 0: no json is being received
unsigned long _jsonTime = 0;                       // last piece
// network
unsigned long _lastWifiAttempt = 0;
unsigned long _lastAvailabilityTime = 0;

//--------------------------------------------------------------------------------------------------
//
// commands to the Mega
//
//--------------------------------------------------------------------------------------------------
uint8_t crc8(const char* text) {
  // CRC-8 (polynomial 0x07)
  uint8_t crc = 0;
  while (*text) {
    crc ^= (uint8_t)*text++;
    for (byte i = 0; i < 8; i++)
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
  }
  return crc;
}

void queueCommand(const char* text) {
  //
  // adds a command to the queue - remark: it is discarded if the Mega is not answering
  //
  const size_t length = strlen(text);
  if (!_megaFound || _commandCount == LINK_QUEUE_SIZE || length >= LINK_COMMAND_SIZE)
    return;
  for (size_t i = 0; i < length; i++)
    if ((uint8_t)text[i] < ' ')
      // a line break would split the command
      return;

  Command& command = _commands[(_firstCommand + _commandCount) % LINK_QUEUE_SIZE];
  strcpy(command.text, text);
  command.time = millis();
  _commandCount++;
}

void removeCommand() {
  _firstCommand = (_firstCommand + 1) % LINK_QUEUE_SIZE;
  _commandCount--;
  _commandId++;
  _attempts = 0;
}

void sendCommands() {
  //
  // sends the first command of the queue, and waits for its answer before the next one (see "readLine")
  //
  if (!_megaFound) {
    while (_commandCount > 0)
      removeCommand();
    return;
  }
  if (_commandCount == 0)
    return;
  if (_jsonSize > 0 && millis() - _jsonTime < LINK_ANSWER_TIME)
    // the Mega is busy sending the json (remark: its end may be lost)
    return;

  const Command& command = _commands[_firstCommand];
  const bool waiting = (_attempts > 0 && millis() - _lastAttemptTime < LINK_ANSWER_TIME);
  if (millis() - command.time >= LINK_COMMAND_MAX_AGE || (!waiting && _attempts >= LINK_ATTEMPTS)) {
    #if (DEBUG_MODE == true)
      Serial.printf("command without answer: %s\n", command.text);
    #endif
    removeCommand();
    return;
  }
  if (waiting)
    return;

  char line[LINK_LINE_SIZE];
  const int length = snprintf(line, sizeof(line), "c %u %s", _commandId, command.text);
  snprintf(line + length, sizeof(line) - length, "*%02X\n", crc8(line));
  Serial2.write(line, strlen(line));
  _attempts++;
  _lastAttemptTime = millis();
}

//--------------------------------------------------------------------------------------------------
//
// messages from the Mega
//
//--------------------------------------------------------------------------------------------------
void readValue(char* text) {
  //
  // "[name] [value]"
  //
  char* value = strchr(text, ' ');
  if (value == NULL || value[1] == '\0')
    return;
  *value++ = '\0';
  for (Value& item : _values)
    if (strcmp(item.name, text) == 0) {
      if (strlen(value) < sizeof(item.text) && strcmp(item.text, value) != 0) {
        strcpy(item.text, value);
        item.changed = true;
      }
      return;
    }
}

void publishJson() {
  //
  // publishes the states json (it is discarded if some piece was lost)
  //
  if (_jsonSize > 0 && _json.length() == _jsonSize && mqtt.isConnected() && mqtt.beginPublish(MQTT_STATES_TOPIC, _jsonSize)) {
    mqtt.writePayload(_json.c_str(), _jsonSize);
    mqtt.endPublish();
  }
  _jsonSize = 0;
  _json = "";
}

void readLine() {
  //
  // reads a message: "[type] [content]*[checksum]"
  //
  if (_lineLength < 4 || _line[_lineLength - 3] != '*')
    return;
  char* end = _line + _lineLength - 3;
  *end = '\0';
  char checksum[3];
  snprintf(checksum, sizeof(checksum), "%02X", crc8(_line));
  if (strcmp(checksum, end + 1) != 0)
    return;

  _megaFound = true;
  _lastLineTime = millis();
  char* content = _line + 2;
  if (strcmp(_line, "e") == 0) {
    publishJson();
    return;
  }
  if (_line[1] != ' ')
    return;

  switch (_line[0]) {
    case 'v':
      readValue(content);
      break;
    case 'a': {
      // answer: "[id] [ok/invalid]"
      char* rest;
      const long id = strtol(content, &rest, 10);
      if (_attempts > 0 && rest != content && id == _commandId)
        removeCommand();
      break;
    }
    case 'b': {
      const long size = strtol(content, NULL, 10);
      _jsonSize = (size > 0 && size <= JSON_MAX_SIZE) ? size : 0;
      _json = "";
      _json.reserve(_jsonSize);
      _jsonTime = millis();
      break;
    }
    case 'j':
      if (_json.length() + strlen(content) <= _jsonSize)
        _json += content;
      else
        _jsonSize = 0;
      _jsonTime = millis();
      break;
  }
}

void receiveLink() {
  while (Serial2.available() > 0) {
    const char c = (char)Serial2.read();
    if (c == '\n') {
      _line[_lineLength] = '\0';
      if (!_discardLine)
        readLine();
      _lineLength = 0;
      _discardLine = false;
    }
    else if (_lineLength < LINK_LINE_SIZE - 1)
      _line[_lineLength++] = c;
    else
      _discardLine = true;
  }
}

//--------------------------------------------------------------------------------------------------
//
// messages from home assistant
//
//--------------------------------------------------------------------------------------------------
void onConnected() {
  //
  // connection to MQTT broker is established: publishes all known values
  //
  // [IMPORTANT] the library publishes "off" for all entities right after this function: they are "unavailable" until
  // the real values are published (or automations would see a heater failure, for example)
  //
  _published = false;
  device.setAvailability(false);
  mqtt.subscribe(MQTT_COMMAND_TOPIC);
  mqtt.subscribe(MQTT_TIME_SYNC_TOPIC);
  for (Value& item : _values)
    item.changed = (item.text[0] != '\0');
}

void onMessage(const char* topic, const uint8_t* payload, uint16_t length) {
  //
  // MQTT text messages (remark: payload is not a null-terminated string)
  //
  char text[LINK_COMMAND_SIZE] = "";
  if (strcmp(topic, MQTT_TIME_SYNC_TOPIC) == 0)
    strcpy(text, "time: ");
  else if (strcmp(topic, MQTT_COMMAND_TOPIC) != 0)
    return;

  const size_t start = strlen(text);
  if (start + length >= sizeof(text))
    return;
  memcpy(text + start, payload, length);
  text[start + length] = '\0';
  queueCommand(text);
}

void queueRelayCommand(const char* relay, bool state) {
  char text[LINK_COMMAND_SIZE];
  snprintf(text, sizeof(text), "turn %s: %s", state ? "on" : "off", relay);
  queueCommand(text);
}

void onLightStateCommand(bool state, HALight* sender) {
  (void)sender;
  queueRelayCommand("light", state);
}

void onSwitchCommand(bool state, HASwitch* sender) {
  //
  // MQTT switches handler: the new state is reported by the Mega
  //
  if (sender == &chkFilterSwitch)
    queueRelayCommand("filter", state);
  else if (sender == &chkHeaterSwitch)
    queueRelayCommand("heater", state);
  else if (sender == &chkCoolerSwitch)
    queueRelayCommand("cooler", state);
  else if (sender == &chkSumpSwitch)
    queueRelayCommand("sump", state);
  else if (sender == &chkDrainSwitch)
    queueRelayCommand("drain", state);
  else if (sender == &chkRepositionSwitch)
    queueRelayCommand("repo", state);
  else if (sender == &chkTimersSwitch)
    queueCommand(state ? "enable timers" : "disable timers");
  else if (sender == &chkFeederTimersSwitch)
    queueCommand(state ? "enable feeder" : "disable feeder");
}

void onButtonCommand(HAButton* sender) {
  if (sender == &btnTurnOff)
    queueCommand("off");
  else if (sender == &btnRestart)
    queueCommand("restart");
  else if (sender == &btnManualCleaning)
    queueCommand("manual");
  else if (sender == &btnStartPWC)
    queueCommand("pwc");
  else if (sender == &btnFeed)
    queueCommand("feed");
  else if (sender == &btnSave)
    queueCommand("save");
}

void onNumberChange(HANumeric value, HANumber* sender) {
  if (!value.isSet())
    return;
  char text[LINK_COMMAND_SIZE];
  if (sender == &lblFeederTurns)
    snprintf(text, sizeof(text), "set feeder turns: %.0f", value.toFloat());
  else {
    const char* name = (sender == &lblTemperatureMax) ? "temp max" : (sender == &lblTemperatureMin) ? "temp min" : (sender == &lblPhMax) ? "ph max" : "ph min";
    snprintf(text, sizeof(text), "set %s: %.1f", name, value.toFloat());
  }
  queueCommand(text);
}

//--------------------------------------------------------------------------------------------------
//
// setup
//
//--------------------------------------------------------------------------------------------------
void setupSensor(HASensor& entity, const char* name, const char* deviceClass, const char* unit) {
  entity.setName(name);
  if (deviceClass != nullptr)
    entity.setDeviceClass(deviceClass);
  if (unit != nullptr)
    entity.setUnitOfMeasurement(unit);
}

void setupSwitch(HASwitch& entity, const char* name) {
  entity.setName(name);
  entity.onCommand(onSwitchCommand);
}

void setupButton(HAButton& entity, const char* name) {
  entity.setName(name);
  entity.onCommand(onButtonCommand);
}

void setupNumber(HANumber& entity, const char* name, float min, float max, float step) {
  entity.setName(name);
  entity.setMin(min);
  entity.setMax(max);
  entity.setStep(step);
  entity.onCommand(onNumberChange);
}

void setupHomeAssistant() {
  // remark: the topics prefix must be set before "enableSharedAvailability"
  mqtt.setDiscoveryPrefix(MQTT_DISCOVERY_TOPIC);
  mqtt.setDataPrefix(MQTT_STATES_TOPIC);
  mqtt.onMessage(onMessage);
  mqtt.onConnected(onConnected);

  device.setName("aquarioino");
  device.setSoftwareVersion("2.1.0");
  device.setManufacturer("Jorge");
  device.enableSharedAvailability();
  device.enableLastWill();
  device.setAvailability(false);                   // until the first message of the Mega

  setupSensor(sensorState, "Tank State", nullptr, nullptr);
  setupSensor(sensorAlarm, "Tank Alarm", nullptr, nullptr);
  setupSensor(sensorWeatherForecast, "Weather Forecast", nullptr, nullptr);
  setupSensor(sensorWaterTemp, "Tank Water Temperature", "temperature", "°C");
  setupSensor(sensorWaterPh, "Tank pH", nullptr, "pH");
  setupSensor(sensorAirTemp, "Air Temperature", "temperature", "°C");
  setupSensor(sensorAirHumidity, "Humidity", "humidity", "%");
  setupSensor(sensorAirPressure, "Atmospheric Pressure", "atmospheric_pressure", "hPa");
  sensorDrainLevel.setName("Tank Low Water Level");
  sensorDrainLevel.setDeviceClass("problem");
  sensorSumpLevel.setName("Sump Low Water Level");
  sensorSumpLevel.setDeviceClass("problem");

  chkLightSwitch.setName("Tank Light");
  chkLightSwitch.onStateCommand(onLightStateCommand);
  setupSwitch(chkFilterSwitch, "Tank UV Filter");
  setupSwitch(chkHeaterSwitch, "Tank Heater");
  setupSwitch(chkCoolerSwitch, "Tank Cooler");
  setupSwitch(chkSumpSwitch, "Tank Sump Pump");
  setupSwitch(chkDrainSwitch, "Tank Drain Pump");
  setupSwitch(chkRepositionSwitch, "Tank Water Reposition Pump");
  setupSwitch(chkTimersSwitch, "Tank Timers");
  setupSwitch(chkFeederTimersSwitch, "Tank Feeder");

  setupButton(btnTurnOff, "Tank Turn Off");
  setupButton(btnRestart, "Tank Restart");
  setupButton(btnManualCleaning, "Tank Manual Cleaning");
  setupButton(btnStartPWC, "Tank PWC");
  setupButton(btnFeed, "Tank Feed");
  setupButton(btnSave, "Save Tank Setup");

  setupNumber(lblTemperatureMax, "Tank Temperature Max", TEMP_MIN, TEMP_MAX, NUMBER_STEP);
  setupNumber(lblTemperatureMin, "Tank Temperature Min", TEMP_MIN, TEMP_MAX, NUMBER_STEP);
  setupNumber(lblPhMax, "Tank pH Max", PH_MIN, PH_MAX, NUMBER_STEP);
  setupNumber(lblPhMin, "Tank pH Min", PH_MIN, PH_MAX, NUMBER_STEP);
  setupNumber(lblFeederTurns, "Tank Feeder Turns", 1, FEEDER_TURNS_MAX, 1);

  mqtt.begin(MQTT_BROKER_ADDRESS, MQTT_BROKER_PORT, MQTT_USERNAME, MQTT_PASSWORD);
}

void connectWifi() {
  _lastWifiAttempt = millis();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

void setup() {
  #if (DEBUG_MODE == true)
    Serial.begin(115200);
    Serial.println("starting...");
  #endif
  // the buffer size must be set before "begin"
  Serial2.setRxBufferSize(LINK_RX_BUFFER_SIZE);
  Serial2.begin(LINK_BAUD_RATE, SERIAL_8N1, LINK_RX_PIN, LINK_TX_PIN);
  _commandId = (uint8_t)esp_random();              // the Mega remembers the last command: starts from another id

  setupHomeAssistant();
  WiFi.persistent(false);
  WiFi.setHostname("aquarioino");
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  connectWifi();
}

//--------------------------------------------------------------------------------------------------
//
// main code
//
//--------------------------------------------------------------------------------------------------
void handleNetwork() {
  //
  // keeps the wi-fi and MQTT connections alive, and publishes the new values
  //
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - _lastWifiAttempt >= WIFI_RETRY_TIME) {
      WiFi.disconnect();
      connectWifi();
    }
    return;
  }
  _lastWifiAttempt = millis();
  mqtt.loop();
  if (!mqtt.isConnected())
    return;

  bool complete = _megaFound;
  for (Value& item : _values) {
    if (item.changed && item.publish(item.text))
      item.changed = false;
    if (item.changed || item.text[0] == '\0')
      complete = false;
  }
  if (complete && !_published) {
    // all values were received and published
    _published = true;
    _lastAvailabilityTime = millis();
    device.setAvailability(true);
  }
  if (millis() - _lastAvailabilityTime >= MQTT_AVAILABILITY_TIME) {
    _lastAvailabilityTime = millis();
    device.setAvailability(_published);
  }
}

void loop() {
  receiveLink();
  if (_megaFound && millis() - _lastLineTime >= LINK_TIMEOUT) {
    // forgets the values: entities are available again when all of them are received
    _megaFound = _published = false;
    for (Value& item : _values) {
      item.text[0] = '\0';
      item.changed = false;
    }
    device.setAvailability(false);
    #if (DEBUG_MODE == true)
      Serial.println("the Mega is not answering!");
    #endif
  }
  sendCommands();
  handleNetwork();
}
