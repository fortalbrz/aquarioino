//------------------------------------------------------------------------------------------------------------------
//
//
// BETTA.INO - Aquarium Automation with Home Assistant and NodeMCU
//   - Optimized for NodeMCU 1.0 (ESP-12E Module)
//
// light version of Aquario.ino (https://github.com/fortalbrz/aquarioino/)
//
//           /`-._
//          /_,.._`:-
//      ,.-'  ,   `-:..-')
//     : o ):';      _  {
//      `-._ `'__,.-'\`-.)
//          `\\  \,.-'`
//
//------------------------------------------------------------------------------------------------------------------
// source code: https://github.com/fortalbrz/aquarioino/tree/main/bettaino
//
// Overview:
//
// Home Assistant is free and open-source software used for home automation (https://www.home-assistant.io). It serves as an integration platform and smart home hub,
// allowing users to control smart home devices. This project objective is to control and integrate a small fisk tank with Home Assistant using the MQTT protocol
// (https://www.home-assistant.io/integrations/mqtt/). The MQTT (aka MQ Telemetry Transport) is a machine-to-machine or “Internet of Things” connectivity protocol
// on top of TCP/IP. It allows extremely lightweight publish/subscribe messaging transport.
//
//   -----------                 -------------               ------------  
//  |           |               |             |             |            | 
//  |  Home     |  <=[addon]=>  |  mosquitto  | <=[MQTT]=>  |  NodeMCU   | ---> relays
//  | Assistant |               |   broker    |             |            | ---> sensors
//  |           |               |             |             |            | 
//   -----------                 -------------               ------------   
//  (integrator)                 (MQTT broker)                 (Wi-Fi)     
//                                                          [betaino.ino]  
//
// Features:
// - fully integrated with Home Assistant (MQTT)
// - automation of water replenishment by evaporation (optional, see ENABLE_WATER_REPOSITION configuration flag)
// - four relays: feeder, lights, sump pump, water reposition pump, etc
// - feeding 
// - push buttons: 
//    - lightning turn on/off button
//    - feeding button
// - home assistant switches:
//   - feeding button
//   - lightening switch
//   - "sump" and "water reposition" pumps automation switches
// - buzzer for error notifications (and play star wars tunes!)
//
// Water Replenishment (by evaporation loses):
//  this routine uses a water level sensor to refill the fisk tank with clean water (from an external container)
//  when the water level is low.
//
//    |~~~~~~~~~~~~~~~~~~~~~~|        --------------------
//    |[water level sensor]  |       |   water container  |
//    |      fish tank       | <=====|["repo pump"]       |
//     ----------------------         --------------------
//
// Materials:
//   - 1 x NodeMCU (ESP 8266-12e) [25 BRL](https://produto.mercadolivre.com.br/MLB-1211973212-modulo-wifi-esp8266-nodemcu-esp-12e-_JM)
//   - 1 x relay module 5v 4-channels [24 BRL](https://produto.mercadolivre.com.br/MLB-1758894951-modulo-rele-rele-5v-4-canais-para-arduino-pic-raspberry-pi-_JM)
//   - 1 x water level sensor [R$ 14]https://produto.mercadolivre.com.br/MLB-3164716754-sensor-de-nivel-de-agua-interruptor-de-boia-e-mini-boia-c-_JM) (optional, see ENABLE_WATER_REPOSITION configuration flag)
//   - 1 x active buzzer 5v [2.30 BRL](https://www.a2robotics.com.br/buzzer-ativo-5v)
//   - 1 x NPN BC548 transistor [1.20  BRL](https://produto.mercadolivre.com.br/MLB-1712833525-transistor-bc548-npn-para-projetos-10-pecas-_JM )
//   - 2 x tactile push button [0.20 BRL](https://www.a2robotics.com.br/chave-tactil-6x6x5mm-4-terminais)
//   - 3 x resistor 10k ohms (1/8w) 
//   - 1 x resistor 1k ohms (1/8w) 
//   - 1 x power supply 5vdc (1A) [14 BRL](https://produto.mercadolivre.com.br/MLB-3445635491-fonte-alimentaco-5v-1a-bivolt-roteador-wireles-modem-d-link-_JM)
//   - 1 x led and resistor 10k ohms (optional, indicates "power on")
//   - 1 x electrolytic capacitor 100 uF (optional)
//   - 1 x large plastic water container (reused, optional as "water reposition container")
//   - plastic hoses (connect bumps)
//   - flexible cab (22 agw)
//
// Circuit Wiring Instruction:
//   - NodeMCU (GND) --> power supply 5vdc (negative/Gnd)
//   - NodeMCU (Vin) --> power supply 5vdc (positive/Vcc)
//   - Relay 4 ch (VCC) --> power supply 5vdc (positive/Vcc)
//   - Relay 4 ch (GND) --> power supply 5vdc (negative/Gnd)
//   - Relay 4 ch (In 1) --> NodeMCU (D4)
//   - Relay 4 ch (In 2) --> NodeMCU (D5)
//   - Relay 4 ch (In 3) --> NodeMCU (D6)
//   - Relay 4 ch (In 4) --> NodeMCU (D7)
//   - NodeMCU "D1" --> resistor 10k ohms "A" terminal 1 
//   - resistor 10k ohms "A" terminal 2 --> NodeMCU (3.3V)
//   - NodeMCU "D2" --> resistor 10k ohms "B" terminal 1
//   - resistor 10k ohms "B" terminal 2 --> NodeMCU (3.3V)
//   - NodeMCU "D1" --> tactile push button "FEED" terminal 1 (NC)
//   - tactile push button "FEED" terminal 2 (NC) --> -5 V power source (GND)
//   - NodeMCU "D2" --> tactile push button "LIGHT" terminal 1 (NC)
//   - tactile push button "LIGHT" terminal 2 (NC) --> -5 V power source (GND)
//   - NodeMCU "A0" --> water level sensor terminal 1 (optional, see ENABLE_WATER_REPOSITION configuration flag)
//   - water level sensor terminal 2 --> NodeMCU (3.3V)  (optional, see ENABLE_WATER_REPOSITION configuration flag)
//   - NodeMCU "A0" --> resistor 10k ohms "C" terminal 1 (optional, see ENABLE_WATER_REPOSITION configuration flag)
//   - resistor 10k ohms "C" terminal 2 --> NodeMCU "GND" (optional, see ENABLE_WATER_REPOSITION configuration flag)
//   - NodeMCU "D3" --> resistor 1k ohms terminal 1
//   - resistor 1k ohms terminal 2 --> BC548 transistor base (pin 2 - leg at middle)
//   - BC548 transistor collector (pin 1 - left leg) --> buzzer 5v negative terminal (-)
//   - buzzer 5v positive terminal (+) --> +5 V power source (Vcc)
//   - BC548 transistor emitter (pin 3 - right leg) --> -5 V power source (GND)
//   - Led terminal 1 (positive) --> +5 V power source (VCC) (optional, "power on led")
//   - Led terminal 2 (negative/bevel) --> resistor 10k ohms "D" terminal 1 (optional, "power on led")
//   - resistor 10k ohms "D" terminal 2 --> -5 V power source (GND) (optional, "power on led")
//   - capacitor 100uF (positive) --> +5 V power source (VCC) (optional)
//   - capacitor 100uF (negative/"minus sign") --> resistor 10k ohms "D" terminal 2 (optional)
//
//   Snubber Filter:
//
//   The suppressor filter (aka "snubber"), is a device that serves to limit voltage spikes. On this project
//   is recommend the snubber filter in parallel with the pumps (eletric motors) outlets.
//
//      ---------------[relay]----
//      o         |               |
//     pump    [R=10R]            |
//    outlet      |              Vac              
//      o     [C=470nF]           |
//      |         |               |
//      --------------------------
//
//   The snubber is a RC filter, with recommended values of R=10 olhm (1/8 w) and C=470nf (600v)
//   REMARK: Do not use the snubber filter within a LED light outlet, or a "ghost light" effect 
//   may happen when the light is off.
//
//   Flashing the code:
//
//   Drivers (CH340g) for NodeMCU:
//    - CH340g USB/Serial driver (windows 11 compatible driver): https://bit.ly/44WdzVF 
//    - driver install instructions (pt): https://bit.ly/3ZqIqc0
//   
//   The NodeMCU module should be programed with the sketch with the [Arduino IDE](https://www.arduino.cc/en/software) 
//    - go to File > Preferences
//    - on "Additonal boards manager", set the value "http://arduino.esp8266.com/stable/package_esp8266com_index.json"
//    - go to Tools > Board > Board Manager
//    - search for “ESP8266”
//    - install the ESP8266 Community package ("esp8266" by ESP8266 Community)
//    - on library manager, install "PubSubClient" (Nick O'Leary) and "ArduinoJson" (Benoit Blanchon, version 7)
//    - select board "NodeMCU 1.0 (ESP-12E Module)" and coonected COM port (checks at Windows "device manager")
//    - select "Sketch" > "Upload"
//
//
// Error Codes (buzzer)
//   - 2 fast bips: Wifi error
//   - 3 fast bips: MQTT broker error
//   - 5 bips: low water level
//
// Wiring Testing:
//  sets the macro "WIRING_TEST_MODE" as true in order to check buttons, relays and water sensor connections (testing only)
//
// Serial Monitor:
//  sets the macro "DEBUG_MODE" as true in order to debug on serial monitor (testing only) - ensure the baud rate setup!
//
// Configuration flags:
//   - WIFI_SSID: Wi-fi SSID (required)
//   - WIFI_PASSWORD: Wi-fi password (required)
//   - MQTT_BROKER_ADDRESS MQTT: broker server ip address (required)
//   - MQTT_BROKER_PORT: MQTT broker port (required) (default: 1883)
//   - MQTT_USERNAME: mqtt broker username (required)
//   - MQTT_PASSWORD: mqtt broker password (required)
//   - MQTT_DEVICE_ID: MQTT session identifier (changes for more then one gardeino on the same MQTT broker)
//   - ENABLE_WATER_REPOSITION: enables/disables the water reposition pump
//   - USE_WATER_LEVEL_SENSOR: enables/disables the water level sensor (disable it if there is no sensor)
//   - WATER_SENSOR_LOW_LEVEL_TIME: waiting time ensures "low water level": avoids false positives, in miliseconds (default: 1s)
//   - WATER_SENSOR_HIGH_LEVEL_TIME: waiting time to ensure some margin to the "water refill", in miliseconds (default: 20 s)
//   - WATER_REPOSITION_MAX_TIME: maximum run of the water reposition pump, in miliseconds (default: 5 min) - set it just above the time that your pump needs!
//   - DEBUG_MODE: enables/disables serial monitor debugging messages
//   - WIRING_TEST_MODE: enables/disables a wiring test mode
//   - PLAY_TUNES: enables play music themes
//   - KEEP_SILENCE_TIME: true to not play sounds at dawn, false otherwise
//   - SILENCE_HOUR_START: silence time starting hour (default: 20)
//   - SILENCE_HOUR_END: silence time finishing hour (default: 8) 
//   - TIME_ZONE_GMT_SHIFT: timezone as GMT shift in hours (e.g. -3 for GMT-3) 
//
//  MQTT topics:
//    - bettaino/available: sensors availability ["online"/"offline"]
//    - bettaino/cmd: pushes commands to NodeMCU [home assistant -> bettaino]:
//         "feed": feeding routine (simulate a use button press on relay #1 - connect to feeder button)
//         "light on/off": turns on/off the lights (i.e. relay #2)
//         "sump enable/disable": enables/disables sump pump automation routine
//         "repo enable/disable": enables/disables water reposition pump automation routine
//         "alarm on/off": turns on/off a low water level alarm sound
//         "beep": plays a beep sound [for any notification]
//         "play [sw/dv/tetris/mario/got/gf/nokia/notice]": plays an tune by name [for any notification] (none for random)
//         "emergency on/off": emergency alarm [for any notification]
//         "sensor on/off": enables/disables the water level sensor to block the sump pump [debug only]
//         "relays on/off": turn on/off all relays and suspends the pumps automation until "sensor on" [debug only]
//         "refresh": update MQTT state [debug only]
//    - bettaino/state: retrieves NodeMCU states as json [bettaino -> home assistant]
//         {
//            "light": "on",               // relay #2 state (lights): [on/off]
//            "sump": "on",                // relay #3 state (sump pump): [on/off]
//            "repo": "off",               // relay #4 state (water reposition pump): [on/off]
//            "sump_en": "on",             // sump pump automation routine enabled: [on/off]
//            "repo_en": "off",            // water reposition pump automation routine enabled: [on/off]
//            "repo_fail": "off",          // water reposition pump was blocked by its maximum time (send "repo enable" to release): [on/off]
//            "alarm": "on",               // play a alarm sound on low water level: [on/off]
//            "sensor": "on",              // water level sensor enabled to block the sump pump: [on/off]
//            "water_low": "off",          // low water level: [on/off]
//            "rssi": -68,                 // wifi signal power 
//            "ip": "192.168.0.58",        // ip address
//            "mac": "1E:23:42:E3:21:F4",  // MAC address
//            "st": 0                      // finite machine state  
//         } 
//------------------------------------------------------------------------------------------------------------------
//
// Jorge Albuquerque (2024) - https://linkedin.com/in/jorgealbuquerque
// https://www.jorgealbuquerque.com
//
#define DEBUG_MODE false                              // enables/disables serial debugging messages
#define WIRING_TEST_MODE false                        // enables/disables testing mode
#define ENABLE_WATER_REPOSITION true                  // true for enable water reposition (reposition pump), false otherwise
#define USE_WATER_LEVEL_SENSOR true                   // true if there is a water level sensor (protects the sump pump), false otherwise
#define PLAY_TUNES true                               // enables play music
//------------------------------------------------------------------------------------------------------------------
//
// Configuration flags (enables or disables features in order to "skip" unwanted hardware)
//
//------------------------------------------------------------------------------------------------------------------
// Wi-fi setup
#define WIFI_SSID "wifi-ssid"                         // Wi-fi SSID (required)
#define WIFI_PASSWORD "wifi-password"                 // Wi-fi password (required)
// MQTT setup
#define MQTT_BROKER_ADDRESS "192.168.68.10"           // MQTT broker server IP (required)
#define MQTT_BROKER_PORT 1883                         // MQTT broker port (required)
#define MQTT_USERNAME "mqtt-user"                     // MQTT broker username (required)
#define MQTT_PASSWORD "mqtt-password"                 // MQTT broker password (required) 
// MQTT topics
#define MQTT_COMMAND_TOPIC "bettaino/cmd"             // MQTT topic for commands
#define MQTT_STATUS_TOPIC "bettaino/state"            // MQTT topic for states
#define MQTT_AVAILABILITY_TOPIC "bettaino/available"  // MQTT topic for availability notification (home assistant "unavailable" state)
#define MQTT_DEVICE_ID "bettaino_12fmo43iowerwe2"     // MQTT session identifier
// others
#define KEEP_SILENCE_TIME true                        // true to not play sounds at dawn, false otherwise
#define SILENCE_HOUR_START 20                         // silence time starting hour
#define SILENCE_HOUR_END 8                            // silence time finishing hour  
#define TIME_ZONE_GMT_SHIFT -3                        // timezone as GMT shift in hours (e.g. -3 for GMT-3) 
#define MQTT_STATUS_UPDATE_TIME 300000                // maximum time to send the MQTT state update, in miliseconds (default: 5 min)
#define MQTT_AVAILABILITY_TIME 60000                  // elapsed time to send MQTT availability, in miliseconds (default: 1 min)
#define BUTTON_SINGLE_PUSH_TIME 300                   // feeder pulse and time to avoid double push button press, in miliseconds
#define WATER_SENSOR_LOW_LEVEL_TIME 1000              // waiting time ensures "low water level": avoids false positives, in miliseconds (default: 1s)
#define WATER_SENSOR_HIGH_LEVEL_TIME 20000            // waiting time  to ensure some margin to the "water refill", in miliseconds (default: 20 s)
#define WATER_REPOSITION_MAX_TIME 300000UL            // maximum run of the water reposition pump (avoids floods if the sensor fails), in miliseconds (default: 5 min)
#define WATER_REPOSITION_DAILY_MAX_TIME 600000UL      // maximum run of the water reposition pump on 24 hours, in miliseconds (default: 10 min)
#define MQTT_RETRY_TIME 15000                         // elapsed time between MQTT connection attempts, in miliseconds
#define MQTT_CONNECT_TIMEOUT 2000                     // maximum time waiting for the MQTT broker, in miliseconds
#define LOOP_TIME 200                                 // water level checking time, in miliseconds
#define SERIAL_BAUDRATE 9600                          // serial monitor baud rate (only for debuging)
#define EEPROM_CRC 0x18                               // eeprom error check
#define RELAY_SIZE 4                                  // relay module number of channels 
//
// pins definitions (ModeMCU)
//
#define WATER_LOW_LEVEL_SENSOR_PIN A0                 // A0: water level sensor (should be located at desired aquarium level: open when water is low)
#define PUSH_BUTTON_FEEDING_PIN D1                    // D1: pull-up (high) - tactile push button "feed"
#define PUSH_BUTTON_LIGHT_PIN D2                      // D2: pull-up (high) - tactile push button "lights"
#define BUZZER_PIN D3                                 // D3: pull-up (high) (remark: boot fails on low) - buzzer
#define RELAY_FEEDER_PIN D4                           // D4: pull-up (high) - relay #1: feeder push button [connected to build-in LED]
#define RELAY_LIGHT_PIN D5                            // D5: pull-up (high) - relay #2: light (normally open)
#define RELAY_SUMP_PUMP_PIN D6                        // D6: pull-up (high) - relay #3: sump pump (normally open, common on 110vac)
#define RELAY_WATER_REPOSITION_PUMP_PIN D7            // D7: pull-up (high) - relay #4: water reposition pump (normally open, common on 110vac)
//
// protocol commands
//
#define MQTT_COMMAND_FEED "feed"
#define MQTT_COMMAND_LIGHT_ON "light on"
#define MQTT_COMMAND_LIGHT_OFF "light off"
#define MQTT_COMMAND_SUMP_PUMP_ON "sump enable"
#define MQTT_COMMAND_SUMP_PUMP_OFF "sump disable"
#define MQTT_COMMAND_REPO_PUMP_ON "repo enable"
#define MQTT_COMMAND_REPO_PUMP_OFF "repo disable"
#define MQTT_COMMAND_DEBUG_SENSOR_ON "sensor on"
#define MQTT_COMMAND_DEBUG_SENSOR_OFF "sensor off"
#define MQTT_COMMAND_DEBUG_RELAYS_ON "relays on"
#define MQTT_COMMAND_DEBUG_RELAYS_OFF "relays off"
#define MQTT_COMMAND_DEBUG_REFRESH "refresh"
#define MQTT_COMMAND_DEBUG_BEEP "beep"
#define MQTT_COMMAND_DEBUG_PLAY "play"
#define MQTT_COMMAND_DEBUG_PLAY_NOTICE "play notice"
#define MQTT_COMMAND_DEBUG_PLAY_STAR_WARS "play sw"
#define MQTT_COMMAND_DEBUG_PLAY_DARTH_VADER "play dv"
#define MQTT_COMMAND_DEBUG_PLAY_TETRIS "play tetris"
#define MQTT_COMMAND_DEBUG_PLAY_MARIO "play mario"
#define MQTT_COMMAND_DEBUG_PLAY_GOT "play got"
#define MQTT_COMMAND_DEBUG_PLAY_GODFATHER "play gf"
#define MQTT_COMMAND_DEBUG_PLAY_NOKIA "play nokia"
#define MQTT_COMMAND_DEBUG_LOW_LEVEL_ALARM_ON "alarm on"
#define MQTT_COMMAND_DEBUG_LOW_LEVEL_ALARM_OFF "alarm off"
#define MQTT_COMMAND_DEBUG_EMERGENCY_ALARM_ON "emergency on"
#define MQTT_COMMAND_DEBUG_EMERGENCY_ALARM_OFF "emergency off"


//------------------------------------------------------------------------------------------------------------------

// librarys (see doc above)
#include <ESP8266WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <EEPROM.h>
#include <time.h>

WiFiClient espClient;
PubSubClient MQTT(espClient);

// how long a pump was running on the last 24 hours (it does not need a clock)
#define DAILY_USE_SIZE 25                          // one position for each hour, and the current one
struct DailyUse {
  unsigned long hours[DAILY_USE_SIZE];             // in miliseconds
  byte current;
  unsigned long hourStart;
  unsigned long last;
  void update(bool running) {
    const unsigned long now = millis();
    if (running)
      hours[current] += now - last;
    last = now;
    while (now - hourStart >= 3600000UL) {
      hourStart += 3600000UL;
      current = (current + 1) % DAILY_USE_SIZE;
      hours[current] = 0;
    }
  }
  unsigned long total() const {
    unsigned long sum = 0;
    for (byte i = 0; i < DAILY_USE_SIZE; i++)
      sum += hours[i];
    return sum;
  }
  void set(unsigned long value) {
    memset(hours, 0, sizeof(hours));
    hours[current] = value;
  }
};

//
// internal states (globals)
//
DailyUse _refillUse;           // water reposition pump
bool _lightOn = false;         // fish tank light is on
bool _sumpOn = false;          // fish tank sump pump is on
bool _repoOn = false;          // water reposition pump is turned on
bool _repoBlocked = false;     // water reposition pump exceeded its maximum time
bool _lowWaterLevel = false;   // low water level is detected
bool _sensorEnabled = USE_WATER_LEVEL_SENSOR; // water level sensor is enabled
bool _sumpEnabled = true;      // sump pump is enabled
bool _repoEnabled = true;      // water reposition pump is enabled
bool _alarmEnabled = true;     // alarm is enabled
bool _relaysDebug = false;     // relays are being tested: pumps automation is suspended
bool _statesChanged = true;    // there are changes to publish
bool _feeding = false;         // feeder button is "pressed"
bool _emergency = false;       // emergency alarm is on
byte _state = 0x00;            // current water level sensor state
volatile bool _lightButtonPressed = false;
volatile bool _feedButtonPressed = false;

unsigned long _stateTime = 0;
unsigned long _repoTime = 0;
unsigned long _feedTime = 0;
unsigned long _lastLoopTime = 0;
unsigned long _lastConnectionTime = 0;
unsigned long _lastWifiWarningTime = 0;
unsigned long _lastAvailabilityTime = 0;
unsigned long _lastStatusUpdateTime = 0;
unsigned long _lastLowWaterLevelWarningTime = 0;
// buzzer
unsigned int _beepSteps = 0;
unsigned long _beepTime = 0;
unsigned long _buzzerNextTime = 0;
// relays pins cache
const byte RELAY_PINS[] = {RELAY_FEEDER_PIN, RELAY_LIGHT_PIN, RELAY_SUMP_PUMP_PIN, RELAY_WATER_REPOSITION_PUMP_PIN};

#if (PLAY_TUNES == true)
  /* ----------------------------------------------------------------------
    Songs available at https://github.com/robsoncouto/arduino-songs                                                                                          
                                                Robson Couto, 2019
    ----------------------------------------------------------------------*/
  #define NOTE_B0 31
  #define NOTE_C1 33
  #define NOTE_CS1 35
  #define NOTE_D1 37
  #define NOTE_DS1 39
  #define NOTE_E1 41
  #define NOTE_F1 44
  #define NOTE_FS1 46
  #define NOTE_G1 49
  #define NOTE_GS1 52
  #define NOTE_A1 55
  #define NOTE_AS1 58
  #define NOTE_B1 62
  #define NOTE_C2 65
  #define NOTE_CS2 69
  #define NOTE_D2 73
  #define NOTE_DS2 78
  #define NOTE_E2 82
  #define NOTE_F2 87
  #define NOTE_FS2 93
  #define NOTE_G2 98
  #define NOTE_GS2 104
  #define NOTE_A2 110
  #define NOTE_AS2 117
  #define NOTE_B2 123
  #define NOTE_C3 131
  #define NOTE_CS3 139
  #define NOTE_D3 147
  #define NOTE_DS3 156
  #define NOTE_E3 165
  #define NOTE_F3 175
  #define NOTE_FS3 185
  #define NOTE_G3 196
  #define NOTE_GS3 208
  #define NOTE_A3 220
  #define NOTE_AS3 233
  #define NOTE_B3 247
  #define NOTE_C4 262
  #define NOTE_CS4 277
  #define NOTE_D4 294
  #define NOTE_DS4 311
  #define NOTE_E4 330
  #define NOTE_F4 349
  #define NOTE_FS4 370
  #define NOTE_G4 392
  #define NOTE_GS4 415
  #define NOTE_A4 440
  #define NOTE_AS4 466
  #define NOTE_B4 494
  #define NOTE_C5 523
  #define NOTE_CS5 554
  #define NOTE_D5 587
  #define NOTE_DS5 622
  #define NOTE_E5 659
  #define NOTE_F5 698
  #define NOTE_FS5 740
  #define NOTE_G5 784
  #define NOTE_GS5 831
  #define NOTE_A5 880
  #define NOTE_AS5 932
  #define NOTE_B5 988
  #define NOTE_C6 1047
  #define NOTE_CS6 1109
  #define NOTE_D6 1175
  #define NOTE_DS6 1245
  #define NOTE_E6 1319
  #define NOTE_F6 1397
  #define NOTE_FS6 1480
  #define NOTE_G6 1568
  #define NOTE_GS6 1661
  #define NOTE_A6 1760
  #define NOTE_AS6 1865
  #define NOTE_B6 1976
  #define NOTE_C7 2093
  #define NOTE_CS7 2217
  #define NOTE_D7 2349
  #define NOTE_DS7 2489
  #define NOTE_E7 2637
  #define NOTE_F7 2794
  #define NOTE_FS7 2960
  #define NOTE_G7 3136
  #define NOTE_GS7 3322
  #define NOTE_A7 3520
  #define NOTE_AS7 3729
  #define NOTE_B7 3951
  #define NOTE_C8 4186
  #define NOTE_CS8 4435
  #define NOTE_D8 4699
  #define NOTE_DS8 4978
  #define REST 0

  // notes of the melody followed by the duration.
  // a 4 means a quarter note, 8 an eighteenth , 16 sixteenth, so on
  // !!negative numbers are used to represent dotted notes,
  // so -4 means a dotted quarter note, that is, a quarter plus an eighteenth!!
  
  // star wars theme
  const int16_t melody_star_wars[] PROGMEM = {
    NOTE_F5, 2, NOTE_C6, 2,
    NOTE_AS5, 8, NOTE_A5, 8, NOTE_G5, 8, NOTE_F6, 2, NOTE_C6, 4,
    NOTE_AS5, 8, NOTE_A5, 8, NOTE_G5, 8, NOTE_F6, 2, NOTE_C6, 4,
    NOTE_AS5, 8, NOTE_A5, 8, NOTE_AS5, 8, NOTE_G5, 2
  };

  // darth vader imperial march
  const int16_t melody_darth_vader[] PROGMEM = {  
    NOTE_A4,4, NOTE_A4,4, NOTE_A4,4, NOTE_F4,-8, NOTE_C5,16,
    NOTE_A4,4, NOTE_F4,-8, NOTE_C5,16, NOTE_A4,2,//4
    NOTE_E5,4, NOTE_E5,4, NOTE_E5,4, NOTE_F5,-8, NOTE_C5,16,
    NOTE_A4,4, NOTE_F4,-8, NOTE_C5,16, NOTE_A4,2,    
    NOTE_A5,4, NOTE_A4,-8, NOTE_A4,16, NOTE_A5,4, NOTE_GS5,-8, NOTE_G5,16, //7 
    NOTE_DS5,16, NOTE_D5,16, NOTE_DS5,8, REST,8, NOTE_A4,8, NOTE_DS5,4, NOTE_D5,-8, NOTE_CS5,16,
    NOTE_C5,16, NOTE_B4,16, NOTE_C5,16, REST,8, NOTE_F4,8, NOTE_GS4,4, NOTE_F4,-8, NOTE_A4,-16,//9
    NOTE_C5,4, NOTE_A4,-8, NOTE_C5,16, NOTE_E5,2
  };

  // tetris
  const int16_t melody_tetris[] PROGMEM = {
    NOTE_E5, 4,  NOTE_B4,8,  NOTE_C5,8,  NOTE_D5,4,  NOTE_C5,8,  NOTE_B4,8,
    NOTE_A4, 4,  NOTE_A4,8,  NOTE_C5,8,  NOTE_E5,4,  NOTE_D5,8,  NOTE_C5,8,
    NOTE_B4, -4,  NOTE_C5,8,  NOTE_D5,4,  NOTE_E5,4,
    NOTE_C5, 4,  NOTE_A4,4,  NOTE_A4,8,  NOTE_A4,4,  NOTE_B4,8,  NOTE_C5,8,
    NOTE_D5, -4,  NOTE_F5,8,  NOTE_A5,4,  NOTE_G5,8,  NOTE_F5,8,
    NOTE_E5, -4,  NOTE_C5,8,  NOTE_E5,4,  NOTE_D5,8,  NOTE_C5,8,
    NOTE_B4, 4,  NOTE_B4,8,  NOTE_C5,8,  NOTE_D5,4,  NOTE_E5,4,
    NOTE_C5, 4,  NOTE_A4,4,  NOTE_A4,4, REST, 4
  };

  // super mario bros
  const int16_t melody_mario[] PROGMEM = {
    NOTE_E5,8, NOTE_E5,8, REST,8, NOTE_E5,8, REST,8, NOTE_C5,8, NOTE_E5,8, //1
    NOTE_G5,4, REST,4, NOTE_G4,8, REST,4, 
    NOTE_C5,-4, NOTE_G4,8, REST,4, NOTE_E4,-4, // 3
    NOTE_A4,4, NOTE_B4,4, NOTE_AS4,8, NOTE_A4,4,
    NOTE_G4,-8, NOTE_E5,-8, NOTE_G5,-8, NOTE_A5,4, NOTE_F5,8, NOTE_G5,8,
    REST,8, NOTE_E5,4,NOTE_C5,8, NOTE_D5,8, NOTE_B4,-4,
    NOTE_C5,-4, NOTE_G4,8, REST,4, NOTE_E4,-4, // repeats from 3
    NOTE_A4,4, NOTE_B4,4, NOTE_AS4,8, NOTE_A4,4,
    NOTE_G4,-8, NOTE_E5,-8, NOTE_G5,-8, NOTE_A5,4, NOTE_F5,8, NOTE_G5,8,
    REST,8, NOTE_E5,4,NOTE_C5,8, NOTE_D5,8, NOTE_B4,-4,
    
    REST,4, NOTE_G5,8, NOTE_FS5,8, NOTE_F5,8, NOTE_DS5,4, NOTE_E5,8,//7
    REST,8, NOTE_GS4,8, NOTE_A4,8, NOTE_C4,8, REST,8, NOTE_A4,8, NOTE_C5,8, NOTE_D5,8,
    REST,4, NOTE_DS5,4, REST,8, NOTE_D5,-4,
    NOTE_C5,2, REST,2,

    REST,4, NOTE_G5,8, NOTE_FS5,8, NOTE_F5,8, NOTE_DS5,4, NOTE_E5,8,//repeats from 7
    REST,8, NOTE_GS4,8, NOTE_A4,8, NOTE_C4,8, REST,8, NOTE_A4,8, NOTE_C5,8, NOTE_D5,8,
    REST,4, NOTE_DS5,4, REST,8, NOTE_D5,-4,
    NOTE_C5,2, REST,2
  };

  // game of thrones theme
  const int16_t melody_game_of_thrones[] PROGMEM = {
    NOTE_G4,8, NOTE_C4,8, NOTE_DS4,16, NOTE_F4,16, NOTE_G4,8, NOTE_C4,8, NOTE_DS4,16, NOTE_F4,16, //1
    NOTE_G4,8, NOTE_C4,8, NOTE_DS4,16, NOTE_F4,16, NOTE_G4,8, NOTE_C4,8, NOTE_DS4,16, NOTE_F4,16,
    NOTE_G4,8, NOTE_C4,8, NOTE_E4,16, NOTE_F4,16, NOTE_G4,8, NOTE_C4,8, NOTE_E4,16, NOTE_F4,16,
    NOTE_G4,8, NOTE_C4,8, NOTE_E4,16, NOTE_F4,16, NOTE_G4,8, NOTE_C4,8, NOTE_E4,16, NOTE_F4,16,
    NOTE_G4,-4, NOTE_C4,-4,//5

    NOTE_DS4,16, NOTE_F4,16, NOTE_G4,4, NOTE_C4,4, NOTE_DS4,16, NOTE_F4,16, //6
    NOTE_D4,-1, //7 and 8
    NOTE_F4,-4, NOTE_AS3,-4,
    NOTE_DS4,16, NOTE_D4,16, NOTE_F4,4, NOTE_AS3,-4,
    NOTE_DS4,16, NOTE_D4,16, NOTE_C4,-1, //11 and 12
  };

  // godfather theme
  const int16_t melody_godfather[] PROGMEM = {
    REST, 4, REST, 8, REST, 8, REST, 8, NOTE_E4, 8, NOTE_A4, 8, NOTE_C5, 8, //1
    NOTE_B4, 8, NOTE_A4, 8, NOTE_C5, 8, NOTE_A4, 8, NOTE_B4, 8, NOTE_A4, 8, NOTE_F4, 8, NOTE_G4, 8,
    NOTE_E4, 2, NOTE_E4, 8, NOTE_A4, 8, NOTE_C5, 8,
    NOTE_B4, 8, NOTE_A4, 8, NOTE_C5, 8, NOTE_A4, 8, NOTE_C5, 8, NOTE_A4, 8, NOTE_E4, 8, NOTE_DS4, 8,
    
    NOTE_D4, 2, NOTE_D4, 8, NOTE_F4, 8, NOTE_GS4, 8, //5
    NOTE_B4, 2, NOTE_D4, 8, NOTE_F4, 8, NOTE_GS4, 8,
    NOTE_A4, 2, NOTE_C4, 8, NOTE_C4, 8, NOTE_G4, 8, 
    NOTE_F4, 8, NOTE_E4, 8, NOTE_G4, 8, NOTE_F4, 8, NOTE_F4, 8, NOTE_E4, 8, NOTE_E4, 8, NOTE_GS4, 8,
    NOTE_A4, 2, 
  };

  // nokia ringtone 
  const int16_t melody_nokia[] PROGMEM = {
    NOTE_E5, 8, NOTE_D5, 8, NOTE_FS4, 4, NOTE_GS4, 4, 
    NOTE_CS5, 8, NOTE_B4, 8, NOTE_D4, 4, NOTE_E4, 4, 
    NOTE_B4, 8, NOTE_A4, 8, NOTE_CS4, 4, NOTE_E4, 4,
    NOTE_A4, 2, 
  };

  struct Melody {
    const int16_t* notes;
    unsigned int size;         // number of values (two for each note: pitch and duration)
    unsigned int tempo;        // change this to make the song slower or faster
  };
  #define MELODY(notes, tempo) {notes, sizeof(notes) / sizeof(notes[0]), tempo}

  // available melodies
  const Melody MELODIES[] = {
    MELODY(melody_star_wars, 108),
    MELODY(melody_darth_vader, 120),
    MELODY(melody_tetris, 144),
    MELODY(melody_mario, 200),
    MELODY(melody_game_of_thrones, 85),
    MELODY(melody_godfather, 80),
    MELODY(melody_nokia, 180)
  };
  #define NUMBER_OF_TUNES (sizeof(MELODIES) / sizeof(MELODIES[0]))

  int _tune = -1;              // current tune (-1 for none)
  unsigned int _tuneNote = 0;  // next note

#endif



//------------------------------------------------------------------------------------------------------------------
//
// prototypes
//
//------------------------------------------------------------------------------------------------------------------
void onFeedPushButton();
void onLightPushButton();
void handleButtons();
void feed();
void updateFeeder();
void updateWaterLevel();
void updatePumps();
void setState(byte state);
void blockRepositionPump(bool blocked);
void setRelay(byte relayPin, bool state);
void onMessage(char* topic, byte* payload, unsigned int length);
void handleNetwork();
void connectMQTT();
void publishStates();
void alarm();
void beep(uint8_t n, unsigned long time);
void playTune(unsigned int song);
void stopTune();
void updateBuzzer();
void loadConfig();
void saveConfig();
void wiringTest();
bool isSilent();
const char* toStr(bool value);

//--------------------------------------------------------------------------------------------------
//
// main code
//
//--------------------------------------------------------------------------------------------------

void setup() {
  //
  // initialization
  //
  #if (DEBUG_MODE == true || WIRING_TEST_MODE == true)
    Serial.begin(SERIAL_BAUDRATE);
    Serial.println();
    Serial.println(F("-- Debug Mode --"));
  #endif

  // start eeprom for 2 bytes
  EEPROM.begin(2);
  loadConfig();

  // relays
  for (unsigned int i = 0; i < RELAY_SIZE; i++) {
    // relays off (active LOW): sets the level before the pin mode, or the relays blink on startup
    digitalWrite(RELAY_PINS[i], HIGH);
    pinMode(RELAY_PINS[i], OUTPUT);
  }

  // buzzer
  digitalWrite(BUZZER_PIN, LOW);
  pinMode(BUZZER_PIN, OUTPUT);

  // push buttons
  pinMode(PUSH_BUTTON_FEEDING_PIN, INPUT_PULLUP);
  pinMode(PUSH_BUTTON_LIGHT_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PUSH_BUTTON_FEEDING_PIN), onFeedPushButton, FALLING);
  attachInterrupt(digitalPinToInterrupt(PUSH_BUTTON_LIGHT_PIN), onLightPushButton, FALLING);

  // starting beep
  beep(1, 100);

  #if (WIRING_TEST_MODE == false)
    // Wi-fi connection (in background)
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    #if (KEEP_SILENCE_TIME == true)
      // time server (in background)
      configTime(TIME_ZONE_GMT_SHIFT * 3600, 0, "pool.ntp.org");
    #endif

    // MQTT broker setup
    espClient.setTimeout(MQTT_CONNECT_TIMEOUT);
    MQTT.setServer(MQTT_BROKER_ADDRESS, MQTT_BROKER_PORT);
    MQTT.setSocketTimeout(MQTT_CONNECT_TIMEOUT / 1000);
    // the states message is close to the default size (256 bytes)
    MQTT.setBufferSize(512);
    MQTT.setCallback(onMessage);
  #endif
}


void loop() {
  //
  // main loop: nothing here waits, so the water level is always being checked (even without network)
  //
  #if (WIRING_TEST_MODE == true)
    // wiring test routine
    wiringTest();
    return;
  #endif

  handleButtons();
  updateFeeder();
  updateBuzzer();

  if (millis() - _lastLoopTime >= LOOP_TIME) {
    _lastLoopTime = millis();
    updateWaterLevel();
    updatePumps();
  }

  handleNetwork();
  // let the Wi-fi stack work
  delay(1);
}

//--------------------------------------------------------------------------------------------------
//
// water level & pumps
//
//--------------------------------------------------------------------------------------------------

void updateWaterLevel() {
  //
  // water level state machine (finite automata): avoids false positive/negatives
  //
  //  water level ok        wait some    low water level       wait some 
  //       (0) -[water low]-> (1) -----------> (2) -[water ok]-> (3)
  //         <---------------------------------------------------- 
  //    
  if (!_sensorEnabled) {
    setState(0x00);
    return;
  }

  // sensor is opened (0 v) when the water is low. It is an analog pin: never expects exactly zero!
  const bool lowWaterLevel = analogRead(WATER_LOW_LEVEL_SENSOR_PIN) < 512;
  const unsigned long elapsed = millis() - _stateTime;
  switch (_state) {
    // state "0": water level ok (sump on)
    case 0x00:
      if (lowWaterLevel)
        setState(0x01);
      break;
    // state "1": waiting to confirm low water level!
    case 0x01:
      if (!lowWaterLevel)
        // false alarm!
        setState(0x00);
      else if (elapsed > WATER_SENSOR_LOW_LEVEL_TIME)
        setState(0x02);
      break;
    // state "2": low water level (sump off)
    case 0x02:
      if (!lowWaterLevel)
        // water seens to be refilled
        setState(0x03);
      break;
    // state "3": waiting to confirm water level is ok again!
    case 0x03:
      if (lowWaterLevel)
        // false alarm
        setState(0x02);
      else if (elapsed > WATER_SENSOR_HIGH_LEVEL_TIME)
        setState(0x00);
      break;
  }
}

void setState(byte state) {
  //
  // set water level finite machine state 
  //
  if (_state == state)
    // nothing to do
    return;
  _state = state;
  _stateTime = millis();
  _statesChanged = true;
}

void updatePumps() {
  //
  // sump pump is off (protection) and water reposition pump is on (refill) while the water level is low
  //
  const bool lowWaterLevel = (_state == 0x02 || _state == 0x03);
  bool refilled = (_state == 0x00 && millis() - _stateTime > WATER_SENSOR_HIGH_LEVEL_TIME);
  if (_lowWaterLevel != lowWaterLevel) {
    _lowWaterLevel = lowWaterLevel;
    _statesChanged = true;
    if (!lowWaterLevel)
      refilled = true;
  }
  _refillUse.update(_repoOn);
  const bool dailyTimeout = (_refillUse.total() >= WATER_REPOSITION_DAILY_MAX_TIME);
  if (refilled && !dailyTimeout)
    // releases the pump
    blockRepositionPump(false);
  if (_repoOn && dailyTimeout) {
    // oscillating sensor (or a leak): never reaches the maximum time of a single run
    blockRepositionPump(true);
    setRelay(RELAY_WATER_REPOSITION_PUMP_PIN, false);
  }

  if (!_relaysDebug) {
    setRelay(RELAY_SUMP_PUMP_PIN, _sumpEnabled && !lowWaterLevel);
    setRelay(RELAY_WATER_REPOSITION_PUMP_PIN, ENABLE_WATER_REPOSITION && _repoEnabled && lowWaterLevel && !_repoBlocked);
  }

  // [IMPORTANT] never runs the water reposition pump forever: the sensor may fail, or the container may be empty
  if (_repoOn && millis() - _repoTime > WATER_REPOSITION_MAX_TIME) {
    blockRepositionPump(true);
    setRelay(RELAY_WATER_REPOSITION_PUMP_PIN, false);
  }

  if (_repoBlocked || (_state == 0x02 && !_repoOn))
    // nobody is refilling the tank!
    alarm();
}

void blockRepositionPump(bool blocked) {
  //
  // the block is saved: a power loss does not release the pump (the sensor may still be broken)
  //
  if (_repoBlocked == blocked)
    return;
  _repoBlocked = blocked;
  _statesChanged = true;
  saveConfig();
}

void setRelay(byte relayPin, bool state) {
  //
  // sets the relay states (on/off)
  //
  // parameters:
  //     relayPin       relay pin number
  //     state          true for turn on, false for turn off
  //
  bool* current = NULL;
  switch (relayPin) {
    case RELAY_LIGHT_PIN:
      current = &_lightOn;
      break;
    case RELAY_SUMP_PUMP_PIN:
      current = &_sumpOn;
      break;
    case RELAY_WATER_REPOSITION_PUMP_PIN:
      current = &_repoOn;
      if (state && !_repoOn)
        _repoTime = millis();
      break;
  }
  if (current != NULL) {
    if (*current == state)
      // current state: do nothing!
      return;
    *current = state;
    _statesChanged = true;
  }

  // relays are active LOW
  digitalWrite(relayPin, (state ? LOW : HIGH));
}

//--------------------------------------------------------------------------------------------------
//
// push buttons & feeder
//
//--------------------------------------------------------------------------------------------------

// interruptions: just take a note, "handleButtons" does the job
IRAM_ATTR void onLightPushButton() {
  _lightButtonPressed = true;
}

IRAM_ATTR void onFeedPushButton() {
  _feedButtonPressed = true;
}

void handleButtons() {
  //
  // executes the push buttons actions (ignores the button bounces)
  //
  static unsigned long lastLightTime = 0;
  static unsigned long lastFeedTime = 0;

  if (_lightButtonPressed) {
    _lightButtonPressed = false;
    if (millis() - lastLightTime > BUTTON_SINGLE_PUSH_TIME)
      // inverts light state (on/off)
      setRelay(RELAY_LIGHT_PIN, !_lightOn);
    lastLightTime = millis();
  }
  else if (digitalRead(PUSH_BUTTON_LIGHT_PIN) == LOW)
    // still pressed: the contact also bounces when it is released
    lastLightTime = millis();

  if (_feedButtonPressed) {
    _feedButtonPressed = false;
    if (millis() - lastFeedTime > BUTTON_SINGLE_PUSH_TIME)
      feed();
    lastFeedTime = millis();
  }
  else if (digitalRead(PUSH_BUTTON_FEEDING_PIN) == LOW)
    // still pressed: the contact also bounces when it is released
    lastFeedTime = millis();
}

void feed() {
  //
  // feeds the fishes: simulates a push button press (pulsed) - see "updateFeeder"
  //
  if (_feeding)
    return;
  _feeding = true;
  _feedTime = millis();
  setRelay(RELAY_FEEDER_PIN, true);
  playTune(0);
}

void updateFeeder() {
  if (_feeding && millis() - _feedTime >= BUTTON_SINGLE_PUSH_TIME) {
    _feeding = false;
    setRelay(RELAY_FEEDER_PIN, false);
  }
}

//--------------------------------------------------------------------------------------------------
//
// MQTT
//
//--------------------------------------------------------------------------------------------------
void onMessage(char* topic, byte* payload, unsigned int length) {
  //
  // On MQTT message
  //
  (void)topic;
  char msg[32];
  if (length >= sizeof(msg))
    // there is no such long command
    return;
  memcpy(msg, payload, length);
  msg[length] = '\0';

  #if (DEBUG_MODE == true)
    Serial.print(F(" - mqtt command: ["));
    Serial.print(msg);
    Serial.println(F("]"));
  #endif

  // reports the states after any command
  _statesChanged = true;

  // decode Home Assistant command (MQTT)
  if (strcmp(msg, MQTT_COMMAND_FEED) == 0) {
    feed();

  } else if (strcmp(msg, MQTT_COMMAND_LIGHT_ON) == 0) {
    setRelay(RELAY_LIGHT_PIN, true);

  } else if (strcmp(msg, MQTT_COMMAND_LIGHT_OFF) == 0) {
    setRelay(RELAY_LIGHT_PIN, false);

  } else if (strcmp(msg, MQTT_COMMAND_SUMP_PUMP_ON) == 0) {
    _sumpEnabled = true;
    saveConfig();

  } else if (strcmp(msg, MQTT_COMMAND_SUMP_PUMP_OFF) == 0) {
    _sumpEnabled = false;
    saveConfig();

  } else if (strcmp(msg, MQTT_COMMAND_REPO_PUMP_ON) == 0) {
    _repoEnabled = true;
    // also releases a blocked pump, that gets a new daily limit
    if (_repoBlocked)
      _refillUse.set(0);
    _repoBlocked = false;
    saveConfig();

  } else if (strcmp(msg, MQTT_COMMAND_REPO_PUMP_OFF) == 0) {
    _repoEnabled = false;
    saveConfig();

  } else if (strcmp(msg, MQTT_COMMAND_DEBUG_LOW_LEVEL_ALARM_ON) == 0) {
    _alarmEnabled = true;
    saveConfig();

  } else if (strcmp(msg, MQTT_COMMAND_DEBUG_LOW_LEVEL_ALARM_OFF) == 0) {
    _alarmEnabled = false;
    saveConfig();

  } else if (strcmp(msg, MQTT_COMMAND_DEBUG_SENSOR_ON) == 0) {
    // enables water level sensor (and goes back from debug mode)
    _sensorEnabled = USE_WATER_LEVEL_SENSOR;
    if (_relaysDebug && !_feeding)
      setRelay(RELAY_FEEDER_PIN, false);
    _relaysDebug = false;

  } else if (strcmp(msg, MQTT_COMMAND_DEBUG_SENSOR_OFF) == 0) {
    // disables water level sensor
    _sensorEnabled = false;

  } else if (strcmp(msg, MQTT_COMMAND_DEBUG_RELAYS_ON) == 0 || strcmp(msg, MQTT_COMMAND_DEBUG_RELAYS_OFF) == 0) {
    // turns on/off all relays (debug): pumps automation is suspended until "sensor on"
    _relaysDebug = true;
    for (unsigned int i = 0; i < RELAY_SIZE; i++)
      setRelay(RELAY_PINS[i], strcmp(msg, MQTT_COMMAND_DEBUG_RELAYS_ON) == 0);

  } else if (strcmp(msg, MQTT_COMMAND_DEBUG_EMERGENCY_ALARM_ON) == 0) {
    // play loud sound (non stop)
    stopTune();
    _beepSteps = 0;
    _emergency = true;
    digitalWrite(BUZZER_PIN, HIGH);

  } else if (strcmp(msg, MQTT_COMMAND_DEBUG_EMERGENCY_ALARM_OFF) == 0) {
    // turn buzzer off
    _emergency = false;
    stopTune();
    _beepSteps = 0;

  } else if (strcmp(msg, MQTT_COMMAND_DEBUG_BEEP) == 0) {
    beep(3, 100);

  } else if (strcmp(msg, MQTT_COMMAND_DEBUG_PLAY) == 0) {
    // plays random tune
    playTune(random(0, 7));

  } else if (strcmp(msg, MQTT_COMMAND_DEBUG_PLAY_NOTICE) == 0) {
    // plays random tune (short list)
    playTune(random(1, 5));

  } else if (strcmp(msg, MQTT_COMMAND_DEBUG_PLAY_STAR_WARS) == 0) {
    playTune(0);

  } else if (strcmp(msg, MQTT_COMMAND_DEBUG_PLAY_DARTH_VADER) == 0) {
    playTune(1);

  } else if (strcmp(msg, MQTT_COMMAND_DEBUG_PLAY_TETRIS) == 0) {
    playTune(2);

  } else if (strcmp(msg, MQTT_COMMAND_DEBUG_PLAY_MARIO) == 0) {
    playTune(3);

  } else if (strcmp(msg, MQTT_COMMAND_DEBUG_PLAY_GOT) == 0) {
    playTune(4);

  } else if (strcmp(msg, MQTT_COMMAND_DEBUG_PLAY_GODFATHER) == 0) {
    playTune(5);

  } else if (strcmp(msg, MQTT_COMMAND_DEBUG_PLAY_NOKIA) == 0) {
    playTune(6);
  }
  // remark: "refresh" just needs to publish the states
}


void publishStates() {
  //
  // MQTT publish states update
  //
  JsonDocument json;
  json["light"] = toStr(_lightOn);
  json["sump"] = toStr(_sumpOn);
  json["repo"] = toStr(_repoOn);
  json["sump_en"] = toStr(_sumpEnabled);
  json["repo_en"] = toStr(_repoEnabled);
  json["repo_fail"] = toStr(_repoBlocked);
  json["alarm"] = toStr(_alarmEnabled);
  json["sensor"] = toStr(_sensorEnabled);
  json["water_low"] = toStr(_lowWaterLevel);
  json["rssi"] = WiFi.RSSI();
  json["ip"] = WiFi.localIP().toString();
  json["mac"] = WiFi.macAddress();
  json["st"] = _state;

  char message[400];
  serializeJson(json, message);

  #if (DEBUG_MODE == true)
    Serial.print(F("mqtt update: "));
    Serial.println(message);
  #endif

  _statesChanged = false;
  _lastStatusUpdateTime = millis();
  MQTT.publish(MQTT_STATUS_TOPIC, message);
}

//--------------------------------------------------------------------------------------------------
//
// buzzer (nothing here waits: "updateBuzzer" is called on every main loop)
//
//--------------------------------------------------------------------------------------------------

void beep(uint8_t n, unsigned long time) {
  //
  // plays a beep sound
  //
  // parameters:
  //     n       number of beeps
  //     time    beep duration (in miliseconds)
  //
  if (_emergency || isSilent())
    return;

  stopTune();
  _beepTime = time;
  // each beep has two steps: on / off
  _beepSteps = n * 2;
  _buzzerNextTime = millis();
}

void playTune(unsigned int song) {
  //
  // plays a tune by its index: see "melodies"
  //
  if (_emergency || isSilent())
    return;

  #if (PLAY_TUNES == true)
    if (song >= NUMBER_OF_TUNES)
      return;
    stopTune();
    _beepSteps = 0;
    _tune = song;
    _tuneNote = 0;
    _buzzerNextTime = millis();
  #else
    (void)song;
    beep(4, 200);
  #endif
}

void stopTune() {
  #if (PLAY_TUNES == true)
    _tune = -1;
    noTone(BUZZER_PIN);
  #endif
  digitalWrite(BUZZER_PIN, LOW);
}

void updateBuzzer() {
  //
  // executes the next step of current beep / tune
  //
  if ((long)(millis() - _buzzerNextTime) < 0)
    // current step is not over
    return;

  if (_beepSteps > 0) {
    _beepSteps--;
    digitalWrite(BUZZER_PIN, (_beepSteps % 2 == 1 ? HIGH : LOW));
    _buzzerNextTime = millis() + _beepTime;
    return;
  }

  #if (PLAY_TUNES == true)
    if (_tune < 0)
      return;
    const Melody& melody = MELODIES[_tune];
    if (_tuneNote >= melody.size) {
      stopTune();
      return;
    }
    const int note = (int16_t)pgm_read_word(&melody.notes[_tuneNote]);
    const int divider = (int16_t)pgm_read_word(&melody.notes[_tuneNote + 1]);
    _tuneNote += 2;

    // duration of a whole note (in ms) divided by the note type: negative values are dotted notes (+50%)
    unsigned long duration = (60000UL * 4) / melody.tempo / abs(divider);
    if (divider < 0)
      duration += duration / 2;
    // we only play the note for 90% of the duration, leaving 10% as a pause
    if (note == REST)
      noTone(BUZZER_PIN);
    else
      tone(BUZZER_PIN, note, duration * 9 / 10);
    _buzzerNextTime = millis() + duration;
  #endif
}

//--------------------------------------------------------------------------------------------------
//
// network
//
//--------------------------------------------------------------------------------------------------

void handleNetwork() {
  //
  // keeps Wi-fi and MQTT connections alive.
  //
  // It never waits for the network: buttons and pumps protection should keep working without internet!
  // (Wi-fi reconnection is automatic: see "setup")
  //
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - _lastWifiWarningTime > MQTT_RETRY_TIME) {
      _lastWifiWarningTime = millis();
      beep(2, 100);
    }
    return;
  }

  if (!MQTT.connected()) {
    if (_repoOn)
      // a connection attempt may take some seconds: not while the water is running
      return;
    if (_lastConnectionTime != 0 && millis() - _lastConnectionTime < MQTT_RETRY_TIME)
      return;
    _lastConnectionTime = millis();
    connectMQTT();
    return;
  }

  MQTT.loop();

  // sends MQTT "availability" message
  if (millis() - _lastAvailabilityTime > MQTT_AVAILABILITY_TIME) {
    MQTT.publish(MQTT_AVAILABILITY_TOPIC, "online", true);
    _lastAvailabilityTime = millis();
  }

  // status update: on changes or at each 5 minutes
  if (_statesChanged || millis() - _lastStatusUpdateTime > MQTT_STATUS_UPDATE_TIME)
    publishStates();
}

void connectMQTT() {
  //
  // Connects to MQTT broker (just one attempt)
  //
  #if (DEBUG_MODE == true)
    Serial.print(F("connecting to MQTT broker: "));
    Serial.println(MQTT_BROKER_ADDRESS);
  #endif

  // the broker itself sends the "offline" message if this device disappears (last will)
  if (MQTT.connect(MQTT_DEVICE_ID, MQTT_USERNAME, MQTT_PASSWORD, MQTT_AVAILABILITY_TOPIC, 0, true, "offline")) {
    #if (DEBUG_MODE == true)
      Serial.println(F("MQTT broker connected!"));
    #endif
    MQTT.subscribe(MQTT_COMMAND_TOPIC);
    MQTT.publish(MQTT_AVAILABILITY_TOPIC, "online", true);
    _lastAvailabilityTime = millis();
    _statesChanged = true;
  } else {
    #if (DEBUG_MODE == true)
      Serial.print(F("Fail connecting to MQTT broker: "));
      Serial.println(MQTT.state());
    #endif
    beep(3, 100);
  }
}

const char* toStr(bool value) {
  //
  // Encodes a boolean value as "on"/"off" string
  //
  return (value ? "on" : "off");
}

//--------------------------------------------------------------------------------------------------

void alarm() {
  //
  // alarm sound (i.e. low water level alarm)
  //
  if (_alarmEnabled && millis() - _lastLowWaterLevelWarningTime > 5000) {
    _lastLowWaterLevelWarningTime = millis();
    beep(5, 100);
  }
}

bool isSilent() {
  //
  // Returns true if "silent mode" is on (plays no sound at night / dawn!)
  //
  #if (KEEP_SILENCE_TIME == true)
    const time_t now = time(nullptr);
    if (now < 1600000000)
      // time server did not answer yet
      return false;
    const int hour = localtime(&now)->tm_hour;
    if (SILENCE_HOUR_START <= SILENCE_HOUR_END)
      return hour >= SILENCE_HOUR_START && hour < SILENCE_HOUR_END;
    return hour >= SILENCE_HOUR_START || hour < SILENCE_HOUR_END;
  #else
    return false;
  #endif
}

//--------------------------------------------------------------------------------------------------

void loadConfig() {
  //
  // loads configurations from EEPROM
  //
  if (EEPROM.read(0) == EEPROM_CRC) {
    byte states = EEPROM.read(1);
    _sumpEnabled = (bitRead(states, 0) == 1);
    _repoEnabled = (bitRead(states, 1) == 1);
    _alarmEnabled = (bitRead(states, 2) == 1);
    _repoBlocked = (bitRead(states, 3) == 1);
    if (bitRead(states, 4) == 1)
      // blocked by the daily limit: a power loss does not give a new one
      _refillUse.set(WATER_REPOSITION_DAILY_MAX_TIME);
  } else
    // previous data not found: saves default values
    saveConfig();

  #if (DEBUG_MODE == true)
    Serial.println(F(" - configuration loaded: "));
    Serial.print(F("   sump:"));
    Serial.println(toStr(_sumpEnabled));
    Serial.print(F("   repo:"));
    Serial.println(toStr(_repoEnabled));     
    Serial.print(F("   alarm:"));
    Serial.println(toStr(_alarmEnabled));
  #endif
}

void saveConfig() {
  //
  // saves configurations to EEPROM
  //
  byte states = 0x00;  
  bitWrite(states, 0, _sumpEnabled);
  bitWrite(states, 1, _repoEnabled);
  bitWrite(states, 2, _alarmEnabled);
  bitWrite(states, 3, _repoBlocked);
  bitWrite(states, 4, _repoBlocked && _refillUse.total() >= WATER_REPOSITION_DAILY_MAX_TIME);

  // remark: "commit" does nothing if there are no changes
  EEPROM.write(0, EEPROM_CRC);
  EEPROM.write(1, states);
  EEPROM.commit();
}

//--------------------------------------------------------------------------------------------------

void wiringTest() {
  //
  // Testing routine (serial monitor)
  //
  #if (WIRING_TEST_MODE == true)
    static bool showMenu = true;
    static bool showLevel = false;
    static unsigned long lastTime = 0;

    // buttons, feeder and buzzer keep working
    handleButtons();
    updateFeeder();
    updateBuzzer();

    if (showMenu) {
      showMenu = false;
      Serial.println(F("TESTING MODE"));
      Serial.println(F("1) Water Level Sensor (on/off)"));
      Serial.println(F("2) Relay 1 - Feeder"));
      Serial.println(F("3) Relay 2 - Light (on/off)"));
      Serial.println(F("4) Relay 3 - Sump Pump (on/off)"));
      Serial.println(F("5) Relay 4 - Water Repo Pump (on/off)"));
      Serial.println(F("6) Buzzer"));
      Serial.println(F("Select one option [1-6]:"));
    }

    if (showLevel && millis() - lastTime > 1000) {
      lastTime = millis();
      Serial.print(F("Water Level: "));
      Serial.println(analogRead(WATER_LOW_LEVEL_SENSOR_PIN) < 512 ? F("LOW") : F("ok"));
    }

    switch (Serial.read()) {
      case '1':
        showLevel = !showLevel;
        break;
      case '2':
        feed();
        break;
      case '3':
        setRelay(RELAY_LIGHT_PIN, !_lightOn);
        break;
      case '4':
        setRelay(RELAY_SUMP_PUMP_PIN, !_sumpOn);
        break;
      case '5':
        setRelay(RELAY_WATER_REPOSITION_PUMP_PIN, !_repoOn);
        break;
      case '6':
        beep(5, 100);
        break;
      case '\n':
      case '\r':
      case -1:
        return;
    }
    showMenu = true;
  #endif
}
