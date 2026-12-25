// Runs the real sketch (aquarioino.ino) with simulated hardware: see "run.py"
#include "mocks.h"
#include "aquarioino.ino"
#if (USE_WIFI_MODULE == true)
  // home assistant is connected to the real sketch of the wi-fi module, and it is connected to the Mega
  #include "mocks_esp32.h"
  namespace wifi {
    #include "aquarioino_wifi.ino"
  }
  using wifi::mqtt;
  using wifi::sensorState, wifi::sensorAlarm;
  using wifi::chkLightSwitch, wifi::chkHeaterSwitch, wifi::chkSumpSwitch, wifi::chkDrainSwitch;
  using wifi::btnRestart, wifi::btnStartPWC, wifi::btnSave;
  using wifi::lblTemperatureMax, wifi::lblTemperatureMin, wifi::lblPhMax, wifi::lblPhMin, wifi::lblFeederTurns;
#endif

static int failures = 0;
static const char* currentTest = "";
#define CHECK(condition) \
  do { \
    if (!(condition)) { \
      failures++; \
      printf("  FAIL %s (line %d): %s\n", currentTest, __LINE__, #condition); \
    } \
  } while (0)

//
// water simulation (liters): the aquarium overflows into the sump
//
struct Water {
  bool enabled = false;
  bool drainSensorBroken = false;                  // never reports low level
  bool sumpSensorBroken = false;                   // always reports low level
  bool emptyContainer = false;                     // nothing to refill
  double tank = 100, sump = 20, refilled = 0, spilled = 0;
  void step(double seconds) {
    if (!enabled)
      return;
    if (mockPins[RELAY_DRAIN_PUMP_PIN] == LOW)
      tank -= 0.1 * seconds;
    if (mockPins[RELAY_SUMP_PUMP_PIN] == LOW && sump > 0) {
      sump -= 0.2 * seconds;
      tank += 0.2 * seconds;
    }
    if (mockPins[RELAY_WATER_REPOSITION_PUMP_PIN] == LOW && !emptyContainer) {
      tank += 0.1 * seconds;
      refilled += 0.1 * seconds;
    }
    if (tank > 100) {
      sump += tank - 100;
      tank = 100;
    }
    mockPins[DRAIN_WATER_LOW_LEVEL_SENSOR_PIN] = (drainSensorBroken || tank > 70) ? HIGH : LOW;
    mockPins[SUMP_WATER_LOW_LEVEL_SENSOR_PIN] = (!sumpSensorBroken && sump > 10) ? HIGH : LOW;
  }
} water;

static bool on(int pin) { return mockPins[pin] == LOW; }

static void run(double seconds) {
  const unsigned long end = mockMillis + (unsigned long)(seconds * 1000);
  while (mockMillis < end) {
    const unsigned long start = mockMillis;
    loop();
    #if (USE_WIFI_MODULE == true)
      wifi::loop();
    #endif
    mockMillis += 20;
    water.step((mockMillis - start) / 1000.0);
  }
}

static void setTime(int hour, int minute, int second = 0) {
  mockClockBase = DateTime(2026, 5, 10, hour, minute, second).unixtime() - mockMillis / 1000;
}

static void reboot() {
  // resets RAM contents (just what matters), but not the EEPROM
  clearOverrides();
  for (byte i = 0; i < RELAY_SIZE; i++)
    _relayOn[i] = _pumpBlocked[i] = false;
  _mode = MODE_RUNNING;
  _pwcFailed = false;
  _refillUse.set(0);
  _drainLevel = {DRAIN_WATER_LOW_LEVEL_SENSOR_PIN, false, false, 0};
  _sumpLevel = {SUMP_WATER_LOW_LEVEL_SENSOR_PIN, false, false, 0};
  _waterTemperature = measure();
  _waterPh = measure();
  _airPressure = measure();
  _pressureHistoryCount = 0;
  _pressureHistoryNext = 0;
  _pressureTask.started = false;
  _tooHot = false;
  _clockValid = false;
  _lastFeedMinute = 0;
  _feederPendingTurns = 0;
  #if (USE_WIFI_MODULE == false)
    _command[0] = '\0';
    _networkReady = false;
    _networkTask.started = false;
  #endif
  setup();
}

static void begin(const char* name) {
  // factory reset
  currentTest = name;
  printf("- %s\n", name);
  water = Water();
  for (int& pin : mockPins)
    pin = HIGH;
  memset(mockEeprom, 0xFF, sizeof(mockEeprom));
  mockHasClock = mockHasEthernet = mockHasBroker = true;
  mockClockFails = false;
  mockMaintain = 0;
  mockWaterTemperature = 27;
  mockAnalog = 468;                                // pH 8.2
  mockPressure = 101300;
  mockHumidity = 60;
  mockPublished.clear();
  setTime(10, 0);
  reboot();
  run(10);
  mockFeederPulses = 0;
}

static void send(const char* topic, const char* text) {
  // MQTT payload is not a null-terminated string
  std::vector<uint8_t> payload(text, text + strlen(text));
  payload.push_back('9');
  mqtt.message(topic, payload.data(), (uint16_t)strlen(text));
  run(0.5);
}
static void command(const char* text) { send(MQTT_COMMAND_TOPIC, text); }

static void press(int pin) {
  mockPins[pin] = LOW;
  run(0.2);
  mockPins[pin] = HIGH;
  run(0.2);
}

//--------------------------------------------------------------------------------------------------

static void testNormalOperation() {
  begin("normal operation");
  CHECK(on(RELAY_LIGHTS_PIN));
  CHECK(on(RELAY_SUMP_PUMP_PIN));
  CHECK(on(RELAY_HEATER_PIN));
  CHECK(on(RELAY_FILTER_UV_PIN));
  CHECK(!on(RELAY_COOLER_FAN_PIN));
  CHECK(!on(RELAY_DRAIN_PUMP_PIN));
  CHECK(!on(RELAY_WATER_REPOSITION_PUMP_PIN));
  CHECK(sensorState.state == "running");
  CHECK(sensorAlarm.state == "ok");
  CHECK(fabs(_waterPh.value - 8.2) < 0.05);
}

static void testLevelPumpNeverBlinks() {
  begin("water reposition pump does not blink (pin 13 is also the builtin led)");
  for (int i = 0; i < 500; i++) {
    run(0.02);
    CHECK(!on(RELAY_WATER_REPOSITION_PUMP_PIN));
  }
}

static void testTimers() {
  begin("timers");
  setTime(22, 59, 58);
  run(1);
  CHECK(on(RELAY_LIGHTS_PIN));
  run(3);
  CHECK(!on(RELAY_LIGHTS_PIN));
  // overnight window
  command("update timer: 0 20 30 5 15");
  setTime(23, 50);
  run(2);
  CHECK(on(RELAY_LIGHTS_PIN));
  setTime(5, 14);
  run(2);
  CHECK(on(RELAY_LIGHTS_PIN));
  setTime(5, 15);
  run(2);
  CHECK(!on(RELAY_LIGHTS_PIN));
  // two timers for the same relay
  command("add timer: 10 0 11 30 light");
  setTime(11, 0);
  run(2);
  CHECK(on(RELAY_LIGHTS_PIN));
  setTime(11, 31);
  run(2);
  CHECK(!on(RELAY_LIGHTS_PIN));
  CHECK(isTimeInWindow(0, 1200, 300) && !isTimeInWindow(300, 1200, 300) && !isTimeInWindow(700, 1200, 300));
}

static void testFeeding() {
  begin("feeds just once for each timer");
  setTime(11, 59, 50);
  run(180);
  CHECK(mockFeederPulses == 1);
  setTime(17, 59, 50);
  run(80);
  CHECK(mockFeederPulses == 2);
  command("disable feeder");
  setTime(6, 59, 50);
  run(80);
  CHECK(mockFeederPulses == 2);
  command("enable feeder");
  command("add timer: 0 0 0 0 feed");
  setTime(23, 59, 50);
  run(80);
  CHECK(mockFeederPulses == 3);
  command("feed");
  CHECK(mockFeederPulses == 4);
  press(PUSH_BUTTON_FEEDING_PIN);
  CHECK(mockFeederPulses == 5);
  CHECK(!on(RELAY_FEEDER_PIN));
}

static void testUserCommands() {
  begin("user commands are kept until next automatic change");
  chkHeaterSwitch.command(false, &chkHeaterSwitch);
  chkLightSwitch.command(false, &chkLightSwitch);
  run(600);
  CHECK(!on(RELAY_HEATER_PIN));
  CHECK(!on(RELAY_LIGHTS_PIN));
  CHECK(!chkHeaterSwitch.state);
  command("turn on: heater");
  CHECK(on(RELAY_HEATER_PIN));
  press(PUSH_BUTTON_LIGHTS_PIN);
  CHECK(on(RELAY_LIGHTS_PIN));
  press(PUSH_BUTTON_LIGHTS_PIN);
  CHECK(!on(RELAY_LIGHTS_PIN));
  setTime(23, 0);
  run(2);
  setTime(6, 0);
  run(2);
  CHECK(on(RELAY_LIGHTS_PIN));
  command("Relays OFF");
  CHECK(!on(RELAY_SUMP_PUMP_PIN));
  command("restart");
  CHECK(on(RELAY_SUMP_PUMP_PIN));
}

static void testModes() {
  begin("turn off, manual cleaning and restart");
  press(PUSH_BUTTON_TURN_OFF_PIN);
  CHECK(!on(RELAY_SUMP_PUMP_PIN) && !on(RELAY_HEATER_PIN) && on(RELAY_LIGHTS_PIN));
  chkSumpSwitch.command(true, &chkSumpSwitch);
  run(2);
  CHECK(!on(RELAY_SUMP_PUMP_PIN));
  CHECK(sensorState.state == "off");
  setTime(11, 59, 55);
  run(70);
  CHECK(mockFeederPulses == 0);
  press(PUSH_BUTTON_RESTART_PIN);
  CHECK(on(RELAY_SUMP_PUMP_PIN));
  command("manual");
  run(2);
  CHECK(sensorState.state == "manual" && !on(RELAY_SUMP_PUMP_PIN));
  btnRestart.command(&btnRestart);
  run(2);
  CHECK(sensorState.state == "running" && on(RELAY_SUMP_PUMP_PIN));
}

static void testThermostat() {
  begin("thermostat and temperature sensor failure");
  mockWaterTemperature = 30;
  run(12);
  CHECK(!on(RELAY_HEATER_PIN) && on(RELAY_COOLER_FAN_PIN));
  CHECK(sensorAlarm.state == "high temperature");
  chkHeaterSwitch.command(true, &chkHeaterSwitch);
  run(1);
  CHECK(!on(RELAY_HEATER_PIN));
  mockWaterTemperature = 29;
  run(12);
  CHECK(on(RELAY_COOLER_FAN_PIN));
  mockWaterTemperature = 28;
  run(12);
  CHECK(on(RELAY_HEATER_PIN) && !on(RELAY_COOLER_FAN_PIN));
  mockWaterTemperature = -127;
  run(7);
  CHECK(on(RELAY_HEATER_PIN));
  run(20);
  CHECK(!on(RELAY_HEATER_PIN));
  CHECK(sensorAlarm.state == "temperature sensor failure");
  CHECK(_waterTemperature.min >= 27);
  mockWaterTemperature = 27;
  run(12);
  CHECK(on(RELAY_HEATER_PIN));
}

static void testEvaporation() {
  begin("evaporation refill");
  water.enabled = true;
  water.sump = 9.5;
  run(3);
  CHECK(on(RELAY_WATER_REPOSITION_PUMP_PIN));
  CHECK(!on(RELAY_SUMP_PUMP_PIN) && !on(RELAY_HEATER_PIN));
  chkSumpSwitch.command(true, &chkSumpSwitch);
  run(1);
  CHECK(!on(RELAY_SUMP_PUMP_PIN));
  run(120);
  CHECK(!on(RELAY_WATER_REPOSITION_PUMP_PIN) && on(RELAY_SUMP_PUMP_PIN) && on(RELAY_HEATER_PIN));
  CHECK(water.sump > 10 && water.sump < 14);

  begin("evaporation refill stops when the sensor fails (flood protection)");
  water.enabled = true;
  water.sumpSensorBroken = true;
  run(3600);
  CHECK(water.refilled < 0.1 * (WATER_REPOSITION_MAX_TIME / 1000 + 5));
  CHECK(!on(RELAY_WATER_REPOSITION_PUMP_PIN));
  CHECK(sensorAlarm.state == "pump timeout");
}

static void testPwc() {
  begin("partial water change");
  water.enabled = true;
  btnStartPWC.command(&btnStartPWC);
  run(5);
  CHECK(on(RELAY_DRAIN_PUMP_PIN) && !on(RELAY_SUMP_PUMP_PIN) && !on(RELAY_HEATER_PIN));
  CHECK(sensorState.state == "pwc");
  run(1800);
  CHECK(_mode == MODE_RUNNING && !_pwcFailed);
  CHECK(!on(RELAY_DRAIN_PUMP_PIN) && !on(RELAY_WATER_REPOSITION_PUMP_PIN) && on(RELAY_SUMP_PUMP_PIN));
  // aquarium is full again and the water is back at the sump sensor (it cannot measure anything above that)
  CHECK(water.refilled > 20 && water.tank > 99 && water.sump > 10);

  begin("PWC can be aborted at any time");
  water.enabled = true;
  command("pwc");
  run(5);
  CHECK(on(RELAY_DRAIN_PUMP_PIN));
  press(PUSH_BUTTON_TURN_OFF_PIN);
  CHECK(!on(RELAY_DRAIN_PUMP_PIN));

  begin("PWC stops when the drain sensor fails");
  water.enabled = true;
  water.drainSensorBroken = true;
  command("pwc");
  run(PWC_DRAIN_MAX_TIME / 1000 + 10);
  CHECK(!on(RELAY_DRAIN_PUMP_PIN) && _mode == MODE_RUNNING);
  CHECK(sensorAlarm.state == "pwc failed");
  run(600);
  CHECK(!on(RELAY_DRAIN_PUMP_PIN) && sensorAlarm.state == "pwc failed");
  command("restart");
  run(2);
  CHECK(sensorAlarm.state == "low water level");

  begin("PWC stops when the water container is empty");
  water.enabled = true;
  water.emptyContainer = true;
  command("pwc");
  run(3600);
  CHECK(_mode == MODE_RUNNING && _pwcFailed && !on(RELAY_WATER_REPOSITION_PUMP_PIN));
  CHECK(!on(RELAY_SUMP_PUMP_PIN));
}

static void testManualDrain() {
  begin("manual drain does not start again after the refill");
  water.enabled = true;
  water.emptyContainer = true;
  chkDrainSwitch.command(true, &chkDrainSwitch);
  run(600);
  CHECK(!on(RELAY_DRAIN_PUMP_PIN) && water.tank < 71);
  water.tank = 100;
  run(120);
  CHECK(!on(RELAY_DRAIN_PUMP_PIN) && water.tank > 99);
}

static void testPwcRefused() {
  begin("PWC does not start with a low level (or a broken sensor)");
  mockPins[DRAIN_WATER_LOW_LEVEL_SENSOR_PIN] = mockPins[SUMP_WATER_LOW_LEVEL_SENSOR_PIN] = LOW;
  run(WATER_REPOSITION_MAX_TIME / 1000 + 10);
  CHECK(!on(RELAY_WATER_REPOSITION_PUMP_PIN) && _pumpBlocked[RELAY_REPOSITION]);
  command("pwc");
  run(5);
  CHECK(_mode == MODE_RUNNING && !on(RELAY_WATER_REPOSITION_PUMP_PIN) && _pumpBlocked[RELAY_REPOSITION]);
  CHECK(sensorAlarm.state == "pwc failed");
  mockPins[DRAIN_WATER_LOW_LEVEL_SENSOR_PIN] = mockPins[SUMP_WATER_LOW_LEVEL_SENSOR_PIN] = HIGH;
  run(25);
  command("pwc");
  CHECK(_mode == MODE_RUNNING);                    // failure must be acknowledged before
  command("restart");
  command("pwc");
  run(1);
  CHECK(_mode == MODE_PWC && on(RELAY_DRAIN_PUMP_PIN));

  for (int pin : {SUMP_WATER_LOW_LEVEL_SENSOR_PIN, DRAIN_WATER_LOW_LEVEL_SENSOR_PIN}) {
    begin("PWC does not start right after a power on, before a low level is confirmed");
    mockPins[pin] = LOW;
    reboot();
    loop();
    startPwc();
    CHECK(_mode == MODE_RUNNING && _pwcFailed);
    run(5);
    CHECK(_mode == MODE_RUNNING && !on(RELAY_DRAIN_PUMP_PIN));
  }

  begin("PWC fails if the sump pump is broken and the aquarium is still low");
  mockPins[DRAIN_WATER_LOW_LEVEL_SENSOR_PIN] = HIGH;
  command("pwc");
  mockPins[DRAIN_WATER_LOW_LEVEL_SENSOR_PIN] = LOW;
  run(PWC_SUMP_MAX_TIME / 1000 + 10);
  CHECK(_mode == MODE_RUNNING && sensorAlarm.state == "pwc failed");
}

static void testBlockSurvivesPowerLoss() {
  begin("a blocked pump keeps blocked after a power loss");
  water.enabled = true;
  water.sumpSensorBroken = true;
  run(WATER_REPOSITION_MAX_TIME / 1000 + 60);
  const double refilled = water.refilled;
  reboot();
  run(60);
  CHECK(!on(RELAY_WATER_REPOSITION_PUMP_PIN) && water.refilled == refilled && sensorAlarm.state == "pump timeout");
  command("restart");
  run(2);
  CHECK(on(RELAY_WATER_REPOSITION_PUMP_PIN));
  reboot();
  run(5);
  CHECK(on(RELAY_WATER_REPOSITION_PUMP_PIN));      // released before the power loss
}

static double oscillate(double seconds) {
  // broken sensor (or a leak): the level keeps changing. Returns how long the refill pump was on
  double pumpTime = 0;
  for (double time = 0; time < seconds; time++) {
    mockPins[SUMP_WATER_LOW_LEVEL_SENSOR_PIN] = (fmod(time, 85) < 60 ? LOW : HIGH);
    run(1);
    pumpTime += on(RELAY_WATER_REPOSITION_PUMP_PIN);
  }
  return pumpTime;
}

static void testDailyLimit() {
  begin("refill pump has a daily limit (oscillating sensor)");
  const double limit = WATER_REPOSITION_DAILY_MAX_TIME / 1000.0;
  const double pumpTime = oscillate(3600);
  CHECK(pumpTime > limit - 10 && pumpTime < limit + 10);
  CHECK(sensorAlarm.state == "pump timeout");
  CHECK(oscillate(26 * 3600) == 0);                // keeps blocked until "restart"
  command("restart");
  CHECK(oscillate(600) > 300);

  begin("daily limit: a normal refill each day is never blocked");
  for (int day = 0; day < 10; day++) {
    mockPins[SUMP_WATER_LOW_LEVEL_SENSOR_PIN] = LOW;
    run(limit / 2 - 30);
    mockPins[SUMP_WATER_LOW_LEVEL_SENSOR_PIN] = HIGH;
    run(24 * 3600);
  }
  CHECK(sensorAlarm.state == "ok");

  begin("daily limit does not include the partial water change");
  water.enabled = true;
  command("pwc");
  run(1800);
  CHECK(_mode == MODE_RUNNING && !_pwcFailed && _refillUse.total() < 60000);
}

static void testFrozenLoop() {
  begin("frozen main loop: pumps and heater are turned off by the timer interruption");
  water.enabled = true;
  water.sump = 0;
  run(5);
  CHECK(on(RELAY_WATER_REPOSITION_PUMP_PIN));
  for (long i = 0; i < 29000; i++)
    checkHeartbeat();
  CHECK(on(RELAY_WATER_REPOSITION_PUMP_PIN));      // it may be just a slow connection
  for (long i = 0; i < 3000; i++)
    checkHeartbeat();
  CHECK(!on(RELAY_WATER_REPOSITION_PUMP_PIN) && !on(RELAY_HEATER_PIN));
  run(10);
  CHECK(!on(RELAY_WATER_REPOSITION_PUMP_PIN) && sensorAlarm.state == "pump timeout");
  command("restart");
  run(2);
  CHECK(on(RELAY_WATER_REPOSITION_PUMP_PIN));

  begin("heater goes back when a frozen main loop recovers");
  for (long i = 0; i < 32000; i++)
    checkHeartbeat();
  CHECK(!on(RELAY_HEATER_PIN) && on(RELAY_SUMP_PUMP_PIN));
  run(1);
  CHECK(on(RELAY_HEATER_PIN));
}

#if (USE_WIFI_MODULE == false)
static void testDhcpFailure() {
  begin("DHCP server is off: does not block the main loop all the time");
  mockMaintain = 3;
  mockMaintainCalls = 0;
  run(60);
  CHECK(mockMaintainCalls >= 1 && mockMaintainCalls <= 5);
  mockMaintain = 0;
  water.enabled = true;
  water.sump = 0;
  run(40);
  mockMaintainCalls = 0;
  run(10);
  CHECK(on(RELAY_WATER_REPOSITION_PUMP_PIN) && mockMaintainCalls == 0);
}

#else
static void testWifiModuleFailure() {
  begin("scene: all commands are executed");
  chkLightSwitch.command(false, &chkLightSwitch);
  chkHeaterSwitch.command(false, &chkHeaterSwitch);
  chkSumpSwitch.command(false, &chkSumpSwitch);
  wifi::chkFilterSwitch.command(false, &wifi::chkFilterSwitch);
  wifi::chkCoolerSwitch.command(true, &wifi::chkCoolerSwitch);
  run(1);
  CHECK(!on(RELAY_LIGHTS_PIN) && !on(RELAY_HEATER_PIN) && !on(RELAY_SUMP_PUMP_PIN) && !on(RELAY_FILTER_UV_PIN) && on(RELAY_COOLER_FAN_PIN));
  run(1);
  CHECK(!chkLightSwitch.state && !chkSumpSwitch.state && wifi::chkCoolerSwitch.state);

  begin("more commands than usual while the Mega is busy");
  chkDrainSwitch.command(true, &chkDrainSwitch);
  run(1);
  CHECK(on(RELAY_DRAIN_PUMP_PIN));
  for (HASwitch* entity : {&wifi::chkFilterSwitch, &chkHeaterSwitch, &wifi::chkCoolerSwitch, &chkSumpSwitch, &wifi::chkRepositionSwitch, &wifi::chkCoolerSwitch,
      &wifi::chkFilterSwitch, &chkHeaterSwitch, &wifi::chkCoolerSwitch, &chkDrainSwitch}) {
    entity->command(false, entity);
    wifi::loop();                                  // the Mega is not reading
    mockMillis += 20;
  }
  run(2);
  CHECK(!on(RELAY_DRAIN_PUMP_PIN) && !on(RELAY_SUMP_PUMP_PIN) && !on(RELAY_HEATER_PIN) && !on(RELAY_FILTER_UV_PIN));

  begin("the Mega restarts before its answer: the command is not executed again");
  const auto answersWire = Serial1.wire;
  Serial1.wire = nullptr;
  wifi::btnFeed.command(&wifi::btnFeed);
  chkDrainSwitch.command(true, &chkDrainSwitch);
  run(0.5);
  CHECK(mockFeederPulses == 1);
  reboot();
  Serial1.wire = answersWire;
  run(15);
  CHECK(mockFeederPulses == 1 && !on(RELAY_DRAIN_PUMP_PIN) && mockAvailable);

  begin("the Mega restarts");
  chkLightSwitch.command(false, &chkLightSwitch);
  run(2);
  CHECK(!chkLightSwitch.state);
  reboot();
  run(12);
  CHECK(on(RELAY_LIGHTS_PIN) && chkLightSwitch.state && mockAvailable);

  begin("aquarium works without the module, that executes nothing later");
  water.enabled = true;
  const auto wire = Serial1.wire;
  const auto wireBack = Serial2.wire;
  Serial1.wire = Serial2.wire = nullptr;           // unplugged
  chkDrainSwitch.command(true, &chkDrainSwitch);
  run(120);
  CHECK(!mockAvailable && on(RELAY_SUMP_PUMP_PIN) && !on(RELAY_DRAIN_PUMP_PIN));
  water.sump = 5;
  run(5);
  CHECK(!on(RELAY_SUMP_PUMP_PIN) && on(RELAY_WATER_REPOSITION_PUMP_PIN));
  Serial1.wire = wire;
  Serial2.wire = wireBack;
  run(15);
  CHECK(mockAvailable && !on(RELAY_DRAIN_PUMP_PIN) && sensorAlarm.state == "low water level");
}
#endif

static void testClockFailure() {
  begin("timers are suspended while the clock does not answer");
  setTime(22, 50);
  run(2);
  CHECK(bitRead(_hasTimer, RELAY_LIGHTS));
  mockClockFails = true;
  run(5);
  CHECK(bitRead(_hasTimer, RELAY_LIGHTS));         // just a glitch
  run(20);
  CHECK(!bitRead(_hasTimer, RELAY_LIGHTS) && on(RELAY_LIGHTS_PIN));
  mockClockFails = false;
  setTime(23, 10);
  run(3);
  CHECK(bitRead(_hasTimer, RELAY_LIGHTS) && !on(RELAY_LIGHTS_PIN));
}

static void testInvalidBounds() {
  begin("alarm bounds out of range are ignored");
  for (float value : {100.0f, 32.5f, 2.0f, -5.0f, NAN}) {
    lblTemperatureMax.command(HANumeric(value), &lblTemperatureMax);
    lblTemperatureMin.command(HANumeric(value), &lblTemperatureMin);
    lblPhMax.command(HANumeric(value), &lblPhMax);
    lblPhMin.command(HANumeric(value), &lblPhMin);
    run(0.5);
  }
  CHECK(fabs(_temperatureMax - DEFAULT_ALARM_BOUND_TEMP_MAX) < 0.01 && fabs(_temperatureMin - DEFAULT_ALARM_BOUND_TEMP_MIN) < 0.01);
  CHECK(fabs(_phMax - DEFAULT_ALARM_BOUND_PH_MAX) < 0.01 && fabs(_phMin - DEFAULT_ALARM_BOUND_PH_MIN) < 0.01);
  _temperatureMax = 100;
  saveConfigurations();
  reboot();
  CHECK(fabs(_temperatureMax - DEFAULT_ALARM_BOUND_TEMP_MAX) < 0.01);
}

static void testPersistence() {
  begin("timers and configurations survive a restart");
  command("add timer: 1 2 3 4 cooler");
  command("delete timer: 1");
  command("disable timer: 0");
  lblTemperatureMax.command(HANumeric(30.5), &lblTemperatureMax);
  lblFeederTurns.command(HANumeric(3), &lblFeederTurns);
  btnSave.command(&btnSave);
  run(0.5);
  _temperatureMax = 0;
  _feederTurns = 1;
  cleanTimers();
  reboot();
  CHECK(fabs(_temperatureMax - 30.5) < 0.01);
  CHECK(_feederTurns == 3);
  CHECK(_timers[0].active && !_timers[0].enabled);
  CHECK(!_timers[1].active);
  CHECK(_timers[5].active && _timers[5].relayIndex == RELAY_COOLER && _timers[5].turnOffHour == 3 && _timers[5].turnOffMinute == 4);
  run(7);                                          // commands are ignored after a restart (wi-fi)
  command("delete all timers");
  reboot();
  CHECK(!_timersEnabled && !_timers[0].active);
  run(7);
  command("default timers");
  reboot();
  CHECK(_timersEnabled && _timers[4].active);
}

static void testInvalidCommands() {
  begin("invalid commands");
  const std::vector<timer> before(_timers, _timers + MAX_NUMBER_OF_TIMERS);
  const char* commands[] = {"", ":", ": ", "add timer: 25 0 1 0 light", "add timer: 1 0 1 0 light", "add timer: 1 0 2 0 lights",
    "add timer: 1 0 2", "update timer: 99 1 0 2 0", "delete timer: 50", "enable timer: x", "turn on: pump",
    "this message is much longer than the largest command that could be accepted by the sketch"};
  for (const char* text : commands)
    command(text);
  CHECK(memcmp(before.data(), _timers, sizeof(_timers)) == 0);
  for (int i = 0; i < MAX_NUMBER_OF_TIMERS + 5; i++)
    command("add timer: 1 0 2 0 light");
  CHECK(_timers[MAX_NUMBER_OF_TIMERS - 1].active);
}

static void testSetCommands() {
  begin("set commands");
  command("set temp max: 30.5");
  CHECK(fabs(_temperatureMax - 30.5) < 0.01);
  for (const char* text : {"set temp max: 40", "set temp max: abc", "set temp max: ", "set temp max: 29x", "set temp max: nan", "set temp max: 25", "set color: 1"})
    command(text);
  CHECK(fabs(_temperatureMax - 30.5) < 0.01);
  command("set temp min: 25");
  command("set ph max: 8");
  command("set ph min: 7");
  command("set feeder turns: 3");
  CHECK(fabs(_temperatureMin - 25) < 0.01 && fabs(_phMax - 8) < 0.01 && fabs(_phMin - 7) < 0.01 && _feederTurns == 3);
  command("set feeder turns: 0");
  command("set feeder turns: 11");
  CHECK(_feederTurns == 3);
  command("time: 25 12 2026 21 43 07");
  run(1);
  CHECK(_now.day() == 25 && _now.hour() == 21 && _now.minute() == 43);
}

static void testTimeSynchronization() {
  begin("time synchronization");
  send(MQTT_TIME_SYNC_TOPIC, "25 12 2026 21 43 07");
  run(1);
  CHECK(_now.year() == 2026 && _now.month() == 12 && _now.day() == 25 && _now.hour() == 21 && _now.minute() == 43);
  send(MQTT_TIME_SYNC_TOPIC, "31 02 2026 10 00 00");
  send(MQTT_TIME_SYNC_TOPIC, "unavailable");
  run(1);
  CHECK(_now.month() == 12 && _now.hour() == 21);
}

static void testStatesMessage() {
  begin("states message (json)");
  command("states");
  CHECK(mockPublished.size() == 1);
  if (mockPublished.empty())
    return;
  // validated by "run.py"
  printf("JSON %s\n", mockPublished[0].second.c_str());
}

static void testMissingHardware() {
  begin("works without clock, ethernet and sensors");
  mockHasClock = false;
  mockHasEthernet = false;
  mockWaterTemperature = -127;
  mockHumidity = NAN;
  reboot();
  run(60);
  CHECK(on(RELAY_LIGHTS_PIN) && on(RELAY_SUMP_PUMP_PIN) && !on(RELAY_HEATER_PIN));
  CHECK(!isnan(_airHumidity.average));
  mockAirTemperature = 25;

  #if (USE_WIFI_MODULE == false)
  begin("does not connect while a pump is running");
  mockHasBroker = false;
  mockConnections = 0;
  run(120);
  CHECK(mockConnections >= 2 && mockConnections <= 5);
  water.enabled = true;
  water.sump = 0;
  run(3);
  CHECK(on(RELAY_WATER_REPOSITION_PUMP_PIN));
  mockConnections = 0;
  run(60);
  CHECK(on(RELAY_WATER_REPOSITION_PUMP_PIN) && mockConnections == 0);
  #endif
}

static void testWeather() {
  begin("weather forecast");
  CHECK(getForecast() == WEATHER_NO_FORECAST);
  run(3 * 3600 + 60);
  CHECK(getForecast() == WEATHER_NO_CHANGES);
  for (int i = 0; i < 180; i++) {
    mockPressure -= 5;
    run(60);
  }
  CHECK(getForecast() == WEATHER_THUNDERSTORM);
  CHECK(forecastFromTrend(2, 60) == WEATHER_GOOD && forecastFromTrend(0, 20) == WEATHER_DRY && forecastFromTrend(-2, 60) == WEATHER_LIGHT_RAIN);
}

static void testClockOverflow() {
  begin("millis() overflow (each 49 days)");
  // host "unsigned long" may have 64 bits: just checks the arithmetic of the tasks near the 32 bits limit
  if (sizeof(unsigned long) == 4) {
    mockMillis = (unsigned long)-30000;
    setTime(10, 0);
    water.enabled = true;
    command("pwc");
    run(20);
    CHECK(on(RELAY_DRAIN_PUMP_PIN));
    for (int i = 0; i < 1000; i++) {
      loop();
      mockMillis += 20;
      water.step(0.02);
    }
    CHECK(on(RELAY_DRAIN_PUMP_PIN) && _mode == MODE_PWC);
  }
}

int main() {
  #if (USE_WIFI_MODULE == true)
    Serial1.wire = [](uint8_t c) { Serial2.receive(std::string(1, (char)c)); };
    Serial2.wire = [](uint8_t c) { Serial1.receive(std::string(1, (char)c)); };
    wifi::setup();
  #endif
  testNormalOperation();
  testLevelPumpNeverBlinks();
  testTimers();
  testFeeding();
  testUserCommands();
  testModes();
  testThermostat();
  testEvaporation();
  testPwc();
  testManualDrain();
  testPwcRefused();
  testBlockSurvivesPowerLoss();
  testDailyLimit();
  testFrozenLoop();
  #if (USE_WIFI_MODULE == false)
    testDhcpFailure();
  #else
    testWifiModuleFailure();
  #endif
  testClockFailure();
  testInvalidBounds();
  testPersistence();
  testInvalidCommands();
  testSetCommands();
  testTimeSynchronization();
  testStatesMessage();
  testMissingHardware();
  testWeather();
  testClockOverflow();
  printf("%s (%d failures)\n", failures ? "FAILED" : "OK", failures);
  return failures ? 1 : 0;
}
