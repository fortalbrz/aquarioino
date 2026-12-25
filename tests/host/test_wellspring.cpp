// Runs the real sketch (wellspring.ino) with simulated hardware: see "run.py"
#include "mocks_esp8266.h"
#include "wellspring.ino"
#include "check.h"

#define STATUS MQTT_STATUS_TOPIC

static void begin(const char* name) {
  currentTest = name;
  printf("- %s\n", name);
  for (int& pin : mockPins)
    pin = HIGH;
  mockHasWifi = mockHasBroker = true;
  mockCommands.clear();
  mockPublished.clear();
  _lightOn = _pumpOn = _relay2On = false;
  setup();
  run(20);
}

static void testCommands() {
  begin("commands");
  CHECK(on(RELAY_WATER_PUMP_PIN) && !on(RELAY_EXTRA_PIN));
  CHECK(mockPins[RELAY_BUDDHA_LIGHT_PIN] == LOW);  // transistor: active HIGH
  CHECK(published(MQTT_AVAILABILITY_TOPIC, "online"));
  CHECK(published(STATUS, "\"pump\":\"on\""));
  command("pump off");
  CHECK(!on(RELAY_WATER_PUMP_PIN) && published(STATUS, "\"pump\":\"off\""));
  command("light on");
  CHECK(mockPins[RELAY_BUDDHA_LIGHT_PIN] == HIGH && published(STATUS, "\"light\":\"on\""));
  command("relay2 on");
  CHECK(on(RELAY_EXTRA_PIN) && published(STATUS, "\"relay2\":\"on\""));
  command("relay2 off");
  CHECK(!on(RELAY_EXTRA_PIN));
}

static void testInvalidCommands() {
  begin("invalid commands");
  for (const char* text : {"", "pump", "PUMP OFF", "pump off ", "a very long message that does not fit on the buffer"})
    command(text);
  CHECK(on(RELAY_WATER_PUMP_PIN));
}

static void testButtons() {
  begin("push buttons, also without network");
  press(PUSH_BUTTON_WATER_PUMP_PIN);
  CHECK(!on(RELAY_WATER_PUMP_PIN));
  mockHasWifi = false;
  press(PUSH_BUTTON_WATER_PUMP_PIN);
  CHECK(on(RELAY_WATER_PUMP_PIN));
  press(PUSH_BUTTON_BUDDHA_LIGHT_PIN);
  CHECK(mockPins[RELAY_BUDDHA_LIGHT_PIN] == HIGH);
  mockHasWifi = true;
  run(20);
  CHECK(published(STATUS, "\"light\":\"on\""));
}

static void testLongPress() {
  begin("a long press acts just once");
  longPress(PUSH_BUTTON_WATER_PUMP_PIN);
  CHECK(!on(RELAY_WATER_PUMP_PIN));
  longPress(PUSH_BUTTON_WATER_PUMP_PIN);
  CHECK(on(RELAY_WATER_PUMP_PIN));
}

static void testReconnection() {
  begin("broker is off: retries, but not all the time");
  mockHasBroker = false;
  mockConnections = 0;
  run(60);
  CHECK(mockConnections >= 3 && mockConnections <= 5);
  mockHasBroker = true;
  run(20);
  command("pump off");
  CHECK(!on(RELAY_WATER_PUMP_PIN));
}

static void testTunes() {
  begin("all tunes play until the end");
  for (const char* tune : {"play sw", "play dv", "play tetris", "play mario", "play got", "play gf", "play brahms", "play cannon", "play"}) {
    mockBuzzer = 0;
    command(tune);
    CHECK(_tune >= 0);
    run(300);
    CHECK(_tune < 0 && mockBuzzer > 10);
  }
}

int main() {
  testCommands();
  testInvalidCommands();
  testButtons();
  testLongPress();
  testReconnection();
  testTunes();
  return report();
}
