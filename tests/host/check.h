// Test helpers shared by the simulations
#pragma once
#include <cstdio>

static int failures = 0;
static const char* currentTest = "";
#define CHECK(condition) \
  do { \
    if (!(condition)) { \
      failures++; \
      printf("  FAIL %s (line %d): %s\n", currentTest, __LINE__, #condition); \
    } \
  } while (0)

[[maybe_unused]] static bool on(int pin) { return mockPins[pin] == LOW; }

static void run(double seconds) {
  const unsigned long start = mockMillis;
  while (mockMillis - start < (unsigned long)(seconds * 1000))
    loop();
}

[[maybe_unused]] static void command(const char* text) {
  mockCommands.push_back(text);
  run(0.5);
}

[[maybe_unused]] static void press(int pin) {
  // the button bounces (an even number: without debounce the state would not change)
  for (int i = 0; i < 4; i++) {
    mockInterrupts[pin]();
    run(0.01);
  }
  run(0.5);
}

[[maybe_unused]] static void longPress(int pin) {
  // the contact also bounces when the button is released
  mockPins[pin] = LOW;
  mockInterrupts[pin]();
  run(2);
  mockInterrupts[pin]();
  mockPins[pin] = HIGH;
  run(0.5);
}

[[maybe_unused]] static bool published(const char* topic, const char* text) {
  // checks the last message of the topic
  for (auto message = mockPublished.rbegin(); message != mockPublished.rend(); ++message)
    if (message->first == topic)
      return message->second.find(text) != std::string::npos;
  return false;
}

static int report() {
  printf("%s (%d failures)\n", failures ? "FAILED" : "OK", failures);
  return failures ? 1 : 0;
}
