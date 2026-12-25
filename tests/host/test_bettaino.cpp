// Runs the real sketch (bettaino.ino) with simulated hardware: see "run.py"
#include "mocks_esp8266.h"
#include "bettaino.ino"
#include "check.h"

#define STATUS MQTT_STATUS_TOPIC
#define SUMP RELAY_SUMP_PUMP_PIN
#define REPO RELAY_WATER_REPOSITION_PUMP_PIN
#define LIMIT (WATER_REPOSITION_MAX_TIME / 1000.0)

static void waterLow(bool low) { mockAnalog = low ? 3 : 1000; }

static void reboot() {
  // resets RAM contents (just what matters), but not the EEPROM
  _refillUse.set(0);
  _lightOn = _sumpOn = _repoOn = _repoBlocked = _lowWaterLevel = _relaysDebug = _feeding = false;
  _sensorEnabled = _sumpEnabled = _repoEnabled = _alarmEnabled = true;
  _state = 0;
  for (int& pin : mockPins)
    pin = HIGH;
  setup();
  run(20);
}

static void begin(const char* name) {
  // factory reset
  currentTest = name;
  printf("- %s\n", name);
  memset(mockEeprom, 0xFF, sizeof(mockEeprom));
  mockHasWifi = mockHasBroker = true;
  mockLocalTime = 0;
  mockCommands.clear();
  mockPublished.clear();
  waterLow(false);
  reboot();
}

static void testNormalOperation() {
  begin("normal operation");
  CHECK(on(SUMP) && !on(REPO) && !on(RELAY_LIGHT_PIN) && !on(RELAY_FEEDER_PIN));
  CHECK(published(MQTT_AVAILABILITY_TOPIC, "online"));
  CHECK(published(STATUS, "\"water_low\":\"off\"") && published(STATUS, "\"st\":0"));
  command("light on");
  CHECK(on(RELAY_LIGHT_PIN) && published(STATUS, "\"light\":\"on\""));
  press(PUSH_BUTTON_LIGHT_PIN);
  CHECK(!on(RELAY_LIGHT_PIN));
}

static void testEvaporation() {
  begin("evaporation: refills, with the sump pump protected");
  waterLow(true);
  run(0.6);
  waterLow(false);
  run(5);
  CHECK(on(SUMP) && !on(REPO));                    // false alarm
  waterLow(true);
  run(3);
  CHECK(!on(SUMP) && on(REPO) && published(STATUS, "\"water_low\":\"on\""));
  run(60);
  waterLow(false);
  run(10);
  CHECK(on(REPO));                                 // refill margin
  run(12);
  CHECK(on(SUMP) && !on(REPO) && published(STATUS, "\"water_low\":\"off\""));
}

static void testRefillLimit() {
  begin("sensor is broken or container is empty: refill stops");
  waterLow(true);
  run(LIMIT - 5);
  CHECK(on(REPO));
  run(10);
  CHECK(!on(REPO) && !on(SUMP) && published(STATUS, "\"repo_fail\":\"on\""));
  run(3 * LIMIT);
  CHECK(!on(REPO));                                // keeps blocked
  command("repo enable");
  CHECK(on(REPO));                                 // released by the user
  run(LIMIT + 5);
  CHECK(!on(REPO));
  waterLow(false);
  run(25);
  CHECK(on(SUMP) && published(STATUS, "\"repo_fail\":\"off\""));
}

static void testRefillLimitWithoutNetwork() {
  begin("network fails during the refill: pumps control goes on");
  waterLow(true);
  run(5);
  mockHasBroker = false;
  mockConnections = 0;
  run(LIMIT - 10);
  CHECK(on(REPO) && mockConnections == 0);         // connection attempts would block the control
  run(15);
  CHECK(!on(REPO) && mockConnections > 0);
  mockHasWifi = false;
  waterLow(false);
  run(30);
  CHECK(on(SUMP));
}

static void testPumpsSettings() {
  begin("pumps settings survive a power loss");
  const int commits = mockFlash.commits;
  command("sump disable");
  command("repo disable");
  command("repo disable");
  CHECK(mockFlash.commits == commits + 2);         // spares the flash memory
  CHECK(!on(SUMP));
  reboot();
  CHECK(!on(SUMP) && published(STATUS, "\"sump_en\":\"off\""));
  waterLow(true);
  run(5);
  CHECK(!on(REPO) && !on(SUMP));
  command("repo enable");
  CHECK(on(REPO));
}

static void testLongestMessage() {
  begin("the longest states message fits on the MQTT buffer");
  for (const char* text : {"sump disable", "repo disable", "alarm off", "sensor off"})
    command(text);
  CHECK(published(STATUS, "\"alarm\":\"off\"") && published(STATUS, "\"sensor\":\"off\""));
}

static void testDebugCommands() {
  begin("debug commands");
  command("relays on");
  CHECK(on(SUMP) && on(REPO) && on(RELAY_LIGHT_PIN) && on(RELAY_FEEDER_PIN));
  run(LIMIT + 5);
  CHECK(!on(REPO));                                // the limit is always on
  command("relays off");
  run(5);
  CHECK(!on(SUMP) && !on(REPO) && !on(RELAY_LIGHT_PIN) && !on(RELAY_FEEDER_PIN));
  command("sensor on");
  CHECK(on(SUMP));
  command("relays on");
  command("sensor on");
  CHECK(!on(RELAY_FEEDER_PIN));
}

static void testBlockSurvivesPowerLoss() {
  begin("a blocked pump keeps blocked after a power loss");
  waterLow(true);
  run(LIMIT + 10);
  reboot();
  run(10);
  CHECK(!on(REPO) && published(STATUS, "\"repo_fail\":\"on\""));
  reboot();
  waterLow(false);
  run(30);
  CHECK(on(SUMP) && published(STATUS, "\"repo_fail\":\"off\""));
  waterLow(true);
  run(5);
  CHECK(on(REPO));                                 // released by the refill
  reboot();
  CHECK(on(REPO));
}

static double oscillate(double seconds) {
  // broken sensor (or a leak): the level keeps changing. Returns how long the refill pump was on
  double pumpTime = 0;
  for (double time = 0; time < seconds; time++) {
    waterLow(fmod(time, 85) < 60);
    run(1);
    pumpTime += on(REPO);
  }
  return pumpTime;
}

static void testDailyLimit() {
  begin("refill pump has a daily limit (oscillating sensor)");
  const double limit = WATER_REPOSITION_DAILY_MAX_TIME / 1000.0;
  const double pumpTime = oscillate(3600);
  CHECK(pumpTime > limit - 10 && pumpTime < limit + 10);
  CHECK(published(STATUS, "\"repo_fail\":\"on\""));
  reboot();
  CHECK(oscillate(3600) == 0);                     // a power loss does not release it
  command("repo enable");
  CHECK(oscillate(600) > 300);

  begin("daily limit is released after 24 hours with the water level ok");
  oscillate(3600);
  waterLow(false);
  run(20 * 3600);
  CHECK(published(STATUS, "\"repo_fail\":\"on\""));
  run(6 * 3600);
  CHECK(published(STATUS, "\"repo_fail\":\"off\""));
  waterLow(true);
  run(5);
  CHECK(on(REPO));
}

static void testDailyLimitOnDebug() {
  begin("daily limit is also checked while the relays are being tested");
  double pumpTime = 0;
  for (int i = 0; i < 20; i++) {
    command("relays on");
    for (int second = 0; second < 60; second++) {
      run(1);
      pumpTime += on(REPO);
    }
    command("relays off");
  }
  CHECK(pumpTime < WATER_REPOSITION_DAILY_MAX_TIME / 1000.0 + 20);
}

static void testLongPress() {
  begin("a long press acts just once");
  longPress(PUSH_BUTTON_LIGHT_PIN);
  CHECK(on(RELAY_LIGHT_PIN));
  longPress(PUSH_BUTTON_LIGHT_PIN);
  CHECK(!on(RELAY_LIGHT_PIN));
}

static void testEmergency() {
  begin("emergency alarm does not stop until \"emergency off\"");
  command("emergency on");
  command("beep");
  command("play mario");
  run(5);
  CHECK(mockPins[BUZZER_PIN] == HIGH);
  command("emergency off");
  CHECK(mockPins[BUZZER_PIN] == LOW);
  mockBuzzer = 0;
  command("play mario");
  CHECK(mockBuzzer > 0);
}

static void testFeeder() {
  begin("feeder");
  mockCommands.push_back("feed");
  run(0.1);
  CHECK(on(RELAY_FEEDER_PIN));
  run(0.4);
  CHECK(!on(RELAY_FEEDER_PIN));
}

static void testSilence() {
  begin("silence time");
  const time_t midnight = 1777593600;              // 2026-05-01
  mockLocalTime = midnight + 22 * 3600 - (time_t)(mockMillis / 1000);
  run(60);
  mockBuzzer = 0;
  command("play mario");
  CHECK(mockBuzzer == 0 && _tune < 0);
  mockLocalTime += 12 * 3600;
  command("play mario");
  CHECK(mockBuzzer > 0);
}

static void testClockOverflow() {
  // host "unsigned long" may have 64 bits
  if (sizeof(unsigned long) != 4)
    return;
  begin("millis() overflow (each 49 days)");
  mockMillis = (unsigned long)-60000;
  run(1);
  waterLow(true);
  run(LIMIT - 5);
  CHECK(on(REPO));
  run(10);
  CHECK(!on(REPO));
}

int main() {
  testNormalOperation();
  testEvaporation();
  testRefillLimit();
  testRefillLimitWithoutNetwork();
  testPumpsSettings();
  testLongestMessage();
  testDebugCommands();
  testBlockSurvivesPowerLoss();
  testDailyLimit();
  testDailyLimitOnDebug();
  testLongPress();
  testEmergency();
  testFeeder();
  testSilence();
  testClockOverflow();
  return report();
}
