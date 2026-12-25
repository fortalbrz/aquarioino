//------------------------------------------------------------------------------------------------------------------
//
//
// AQUARIO.INO - Aquarium Automation with Home Assistant/MQTT
//
//                                 _.'.__
//                              _.'      .
//        ':'.               .''   __ __  .
//          '.:._          ./  _ ''     "-'.__
//        .'''-: """-._    | .                "-"._
//         '.     .    "._.'                       "
//            '.   "-.___ .        .'          .  :o'.
//              |   .----  .      .           .'     (
//               '|  ----. '   ,.._                _-'
//                .' .---  |.""  .-:;.. _____.----'
//                |   .-""""    |      '
//              .'  _'         .'    _'
//             |_.-'            '-.'
//
//------------------------------------------------------------------------------------------------------------------
// source code: https://github.com/fortalbrz/aquarioino
// see readme: https://github.com/fortalbrz/aquarioino#readme
//
// For a "light" version of this project please check: https://github.com/fortalbrz/aquarioino/tree/main/bettaino
//
//
// making off: https://youtu.be/3CjU-o5LTEI (version 1.0) [pt]
// overview: https://youtu.be/8RszBkeuUlk (version 1.0) [pt]
//
// optimized for Arduino Mega 2560 pro mini (CI CH340G)
// - 70 digital I/O, 16 analog inputs, 14 PWM, 4 UART
//
// Change log:
//   - version 2.1:
//     - [IMPORTANT] heater relay moved from pin 20 to pin 22 (pin 20 is the I2C bus): rewire it before flashing!
//     - non-blocking main loop: buttons, water levels and MQTT are always being checked
//     - safety limits for pumps and heater (see "water safety" flags)
//     - pH sensor readings, water levels, alarm and weather forecast sensors on home assistant
//     - timers and alarm bounds are saved on EEPROM
//   - version 2.0: IoT 
//     - home assistant integration (MQTT)
//     - 200 programmable timers
//     - refactored code for enabling/disabling most of the features (adaptation for use needs)
//     - stepper motor feeder
//   - version 1.0: standalone controller 
//     - water temperature control (cooler/heater)
//     - pH measurements
//     - relays timers (lightning, UV filter)
//     - automated partial water change (PWC) routine     
//     - automated water replenishment (due evaporation losses)
//     - feeding control (timers)
//     - water levels, water temperature and pH alarms
//     - weather station (air temperature, humidity and pressure sensors, local / standalone forecasting)
//     - LCD display
//
// Features:
// - fully integrated with home assistant (MQTT) or standalone (optional - see configuration flags)
// - automation of the partial water change (PWC / TPA) routine (optional - see configuration flags)
// - automation of water replenishment by evaporation (optional - see configuration flags)
// - lightning and UV filter turn on/off timers (optional - see configuration flags)
// - water temperature control (heating/cooler fan) (optional - see configuration flags)
// - feeding timer (optional - see configuration flags)
// - pH measurement (optional - see configuration flags)
// - up to 200 standalone timers (remotely programmable with MQTT):
//   - lightning, UV filter, heater, cooler, pumps (i.e., all relays) turn on/off timers  
//   - feeding timers
// - alarms (optional - see configuration flags):
//   - temperature (max/min)
//   - pH (max/min)
//   - water levels (aquarium low water level, sump pump low water level)
// - home assistant sensors:
//   - water temperature
//   - water pH
//   - water levels
//   - air temperature
//   - air humidity
//   - air pressure
//   - weather station forecasting
// - home assistant switches:
//   - lightning switch
//   - feeding button
//   - UV filter switch
//   - heater switch
//   - cooler fan switch
//   - sump, "drain" and "water reposition" pumps switches
//   - enables/disables timers and feeding switches
//   - start partial water change (PWC) routine button 
//   - turn off / restart / "manual cleaning" / save configurations buttons
// - weather station (standalone) (optional - see configuration flags)
// - displays information on LCD 16 x 2 (optional - see configuration flags)
// - push buttons: (optional - see configuration flags) 
//  - lightning turn on/off button
//  - partial water change (PWC) routine button
//  - manual cleaning button
//  - turn off button
//  - restart button
// - protects sump pump of running out of water
// - local time synchronization with home assistant (optional - see configuration flags)
//
// Materials:
// - 1 arduino mega 2560 pro (mini) - https://produto.mercadolivre.com.br/MLB-2012119523-arduino-mega-pro-mini-lacrado-_JM
// - 1 DS18B20 temperature sensor (waterproof) - https://produto.mercadolivre.com.br/MLB-1659212606-sensor-de-temperatura-ds18b20-prova-dagua-arduino-_JM
// - 1 DHT11 temperature and humidity sensor- https://produto.mercadolivre.com.br/MLB-688214170-sensor-de-umidade-e-temperatura-dht11-com-pci-pic-arduino-_JM
// - 1 BMP180 barometer - https://produto.mercadolivre.com.br/MLB-1335729819-barmetro-bmp180-sensor-de-presso-e-temperatura-arduino-_JM
// - 1 pH sensor PH4502C - https://produto.mercadolivre.com.br/MLB-1894057619-modulo-sensor-de-ph-ph4502c-com-eletrodo-sonda-bnc-arduino-_JM
// - 1 relay module with 8 channels (5 V) - https://produto.mercadolivre.com.br/MLB-1758954385-modulo-rele-rele-5v-8-canais-para-arduino-pic-raspberry-pi- _JM
// - 2 float water level sensors and 2 x 10k olhm resistors (pull-down) - https://produto.mercadolivre.com.br/MLB-1540418150-sensor-de-nivel-de-agua-boia-para-arduino-esp8266-esp32-_JM
// - 1 stepper motor with driver (optinal stepper motor feeder)
// - 1 power source 5v 1A (any voltage between 6 V and 9 V)
// - 1 trimpot 10k
// - 6 tactile push buttom keys and 6 x 1k resistors - https://produto.mercadolivre.com.br/MLB-1858468268-kit-10x-chave-tactil-push-button-6x6x5mm-arduino-eletrnica-_JM
// - 6 female recessed sockets - https://produto.mercadolivre.com.br/MLB-1844503844-6-tomada-embutir-fmea-preta-3-pinos-10a-painel-aparelho-_JM
// - 1 led and resistor 10k olhm (optional: indicates "power on")
// - 1 power source 12v, 1 fan 12v (cooler), 1 water pump 12v (reposition pump)
// - plastic hoses (connect bumps)
// - flexible cab (22 agw)
// - 1 box (reused, wooden)
// - 1 large plastic water container (reused, optional as "water reposition container")
// 
// remark: assuming that sump tank, sump pump, sump water buoy, etc are already in place...
//
// Circuit Wiring Instruction (step by step):
// - see readme: https://github.com/fortalbrz/aquarioino#readme
// - see https://www.circuito.io/static/reply/index.html?solutionId=65010bbd91d445002e8974a5&solutionPath=storage.circuito.io
//  
// Flashing the code
//   - the Arduino Mega Pro Mini may use the USB/serial IC CH340G, so it's necessary to install the Windows driver: 
//       - CH340G driver: http://bit.ly/44WdzVF (windows 11 compatible)
//       - driver installation instructions (pt-BR): http://bit.ly/3ZqIqc0
//   - Download Arduino IDE (ver 2.0): https://www.arduino.cc/en/software
//   - uses a micro USB cable to connect to the Arduino and select the "Arduino Mega or Mega 2560" board in the IDE ("Tools" -> "Board").
//   - in the library manager, select and install:
//       - "OneWire" by Jim Studt, Tom Pollard, Robin James, etc
//       - "LiquidCrystal" by Arduino, Adafuit
//       - "DallasTemperature" by Milles Burtton, etc
//       - "Adafruit BMP085 Library" by Adafruit
//       - "DHT sensor library" by Adafruit
//       - "RTClib" by Adafruit
//       - "home-assistant-integration" by David Chyrzynsky
//       - "EthernetENC" by Juraj Andrassy (ENC28J60 module) or "Ethernet" by Arduino (W5100/W5500 modules)
//
// Assembly 
//   The water levels sensors are used for:
//   - protects the sump pump (preventing it from running without water)
//   - automation of water replenishment due evaporation losses
//   - automation of the partial water change (PWC) routine
//   The water levels sensors are optional, in the sense that their use can be disabled using the configuration flags. 
//   However, the features above will be suppressed. The sensors are expected to be mounted as *closed* for full water level and *opened* for low water level. 
//
//   The figure bellow, shows the main solution components with focus on water pumps and water level sensors:
//
//                                [water input]
//   |                       |     |                                                |     ------------------------|   |
//   | -- [water level 1]    |     |      |                                         |     |                           |
//   |                       |     |      |         |                               |     |          water            |
//   |        [fish]         |     |      |         |                               |     |        reposition         |
//   |                       |     |      | filters | -- [water level 2]            |     |        reservatory        |
//   |                       |     |      |   ...   |                               |     |                           |
//   | [drain pump]=>waste   |     |      |         |        [sump pump]=> aquarium |     | ["water reposition" pump] |=> aquarium
//   -------------------------     --------------------------------------------------     -----------------------------    
//       T A N K / Aquarium                            S U M P                                adds water to aquarium
//
//  [water level 1] - "drain pump" water level sensor: detects that the PWC has removed enough water (stops the drain pump)
//  [water level 2] - "sump pump" water level sensor: protects the sump pump and activates the "water reposition" pump
//  [sump pump]     - pushes water from sump back to aquarium (as usual)
//  [drain pump]    - (cheap/low flow pump) removes dirt water from aquarium into waste/sink 
//                    (used on first step of the automated partial water change / PWC routine)
//  ["water reposition" pump] - (cheap/low flow pump) pushes water from an external water container
//                              (with conditioned water) into aquarium (compensates evaporation losses
//                              and second step of automated partial water change / PWC routine)
//
//
// - "drain" pump and "drain" water level sensor are mounted at aquarium/fisk tank as show (with the "drain" water level sensor at the level where the PWC should stop draining)
// - "sump" pump and "sump" water level sensor are mounted at sump tank as show (with the "sump" water level sensors at minimum level for sump pump safety)
// - "water reposition" pump is mounted a external water container ("water reposition tank)
//
// The "sump" water level sensor and "water reposition" pump work together in the automation of water replenishment due evaporation losses (optional, see config flags). 
// Evaporation lowers the sump level: whenever it drops below the sensor, the water reposition pump pushes more water into the fisk tank,
// that overflows into the sump.
// This feature is optional and can be disabled using the configuration flags. 
// In that case, "water reposition container", "water reposition pump" and the water level sensor can be dismissed. 
// Notice that the flow performance demand over the "water reposition pump" is very low, and a really cheap / low flow pump (~ 3w) is strongly recommended.  
//
// As expected, the "sump" pump pushed water from sump back into fisk tank. The "sump" water sensor level 
// turn of the sump pump case water level is to low (preventing it from running without water).
//
// More over, "sump" pump, "sump" water level sensor, "drain" pump and "drain" water level sensor 
// work together in the automation of the partial water change (PWC) routine (optional, see config flags). 
// Using a ingenious teamwork, the solution perform 2 main steps:
//   - step 1: removes dirt water from aquarium / fisk tank into waste/sink
//   - step 2: pushes water from the external water container (with conditioned water) into aquarium / fisk tank, until the original water level.
//
// This feature is also optional and can be disabled using the configuration flags. 
// In that case, "water reposition container", "water reposition pump", "drain" pump and "drain" water level sensor can be dismissed. 
// Notice that the flow performance demand over the "drain pump" is also very low (a slower PWC is better for the fishes), and a really cheap / low flow pump (~ 3w) is also strongly recommended.  
//
// Furthermore, the code was designed to use a minimum amount of water level sensors. However, you can improve the setup adding independent water level sensors for maximum aquarium level and PWC stop level.
// You can also include a water level sensor at external water container ("water reposition tank") in order to alarm and/or protect the "water reposition" pump.
//
// Feeder
//
// Using feeder feature (ENABLE_FEEDING true) requires an fish food container that can dispense it to the fisk tank. There are two possible options:
//
// - integrates an external feeder (e.g., Boyu feeder) (FEEDING_AS_PUSH_BUTTON true)
// - making a feeder from scratch using a stepper motor (FEEDING_AS_PUSH_BUTTON false)
//
// Integrating external feeder
//
// This configuration (FEEDING_AS_PUSH_BUTTON true) assumes to control an external feeder (e.g., Boyu - that I already have!), 
// and requires disassembly it and a little wiring. Connects (parallel) the "feed" push button of your feeder (both terminals) 
// to the "normally open" pins of your relay pins (RELAY_FEEDER_PIN). 
// Therefore, the relay can simulate a user button press (and the feeder push button still working independently, just as before...).
//
// Stepper motor feeder
//
// This configuration (FEEDING_AS_PUSH_BUTTON false) assumes making a feeder from scratch using a stepper motor (and driver).  
// On that step, the stepper motor will the specified number of turns in order to feed the fishes.
// The simpler way of do the "mechanical" parts of the feeder is to fix and small plastic bottle on stepper motor axis.
// Make one hole (transversal) in the bottle in order to pass the food as the bottle rotates, like:
//   - https://www.instructables.com/Simplest-Automatic-Fish-Feeder/
//   - https://www.instructables.com/Arduino-Fish-Feeder/
// Alternatively, you can use any kind of drill or wire do drive the food:
//   - https://hackaday.com/2014/10/14/diy-auto-fish-feeder-feeds-fish-automatically/) 
//   - https://flourishingplants.com/how-to-make-an-automatic-fish-feeder-with-simple-materials/)
//
// Remark: if the feeding routine is disabled at all (ENABLE_FEEDING false), the relay pin (RELAY_FEEDER_PIN) is free 
// to be used as an extra relay for any application.
//
//------------------------------------------------------------------------------------------------------------------
//
// 2023 - 2026 - Jorge Albuquerque (jorgealbuquerque@gmail.com)
//
#include <Wire.h>
#include <SPI.h>
#include <OneWire.h>
#include <LiquidCrystal.h>
#include <DallasTemperature.h>
#include <Adafruit_BMP085.h>
#include <DHT.h>
#include <EEPROM.h>
#include <RTClib.h>
//
// Configuration flags (enables or disables features in order to "skip" unwanted hardware)
//
#define USE_LCD_DISPLAY true                       // enables/disables LCD display (disable it to not use the LCD display)
#define USE_HOME_ASSISTANT true                    // enables/disables home assistant integration (disable it to not use the LAN ethernet module or the wi-fi module)
#define USE_WIFI_MODULE false                      // false for LAN (RJ45 cable and ethernet module), true for Wi-fi (ESP32 with "aquarioino_wifi.ino": two relays use other pins, see docs)
#define USE_ETHERNET_ENC28J60 true                 // true for the ENC28J60 ethernet module ("EthernetENC" library), false for W5100/W5500 modules ("Ethernet" library)
#define USE_WATER_PH_SENSOR true                   // enables/disables water pH sensor (disable it to not use the Ph4502c sensor)
#define USE_WATER_TEMPERATURE_SENSOR true          // enables/disables water temperature sensor (disable it to not use the DS18B20 temperature sensor)
#define USE_AIR_TEMPERATURE_SENSOR true            // enables/disables air temperature and humidity sensor (disable it to not use the DHT11 sensor)
#define USE_AIR_PRESSURE_SENSOR true               // enables/disables air pressure sensor (disable it to not use the BMP085 sensor)
#define USE_WATER_LEVEL_SENSORS true               // enables/disables water level sensors (disable it to not use the water level sensors)
#define USE_RTC_CLOCK true                         // enables/disables clock (disable it to not use the RTC module): timers require the clock!
#define USE_RELAYS true                            // enables/disables relays (disable it to not use the relay module)
#define USE_PUSH_BUTTONS true                      // enables/disables push buttons (disable it to not use the push buttons)
#define USE_STANDALONE_TIMERS true                 // enables/disables timers
#define USE_EEPROM true                            // enables/disables EEPROM (keeps timers and alarm bounds after a power loss)
#define ENABLE_LIGHTS_TIMER true                   // enables/disables lights timers
#define ENABLE_UV_FILTER_TIMER true                // enables/disables UV filter timers
#define ENABLE_FEEDING true                        // true for uses "feeding" relay as feeder, false for uses it as regular extra relay
#define ENABLE_FEEDING_TIMER true                  // enables/disables feeding timers
#define FEEDING_AS_PUSH_BUTTON true                // true for feeding using a external feeder push button or false for use a step motor as feeder (see docs)
#define ENABLE_SENSOR_ALARMS true                  // enables/disables alarm messages (pump, heater and water level protections are always on)
#define ENABLE_WEATHER_STATION true                // enables/disables standalone weather station (requires air pressure sensor BMP085)
#define MAX_NUMBER_OF_TIMERS 50                    // maximum number of programmable timers (default: 50, maximum: 200)
#define FEEDER_STEPPER_MOTOR_PULSER_PER_TURN 200   // number of pulses per turn on stepper motor feeder
#define STEPPER_MOTOR_DELAY 700                    // time delay (in microseconds) between the motor steps (use it for change the rotation speed)
#define FEEDER_TURNS 1                             // default number of feeder turns (complete cycles)
#define FEEDER_TURNS_MAX 10                        // maximum number of feeder turns
#define FEEDER_PUSH_TIME 300                       // how long the external feeder button is kept "pressed" (in miliseconds)
#define LAMBDA_EWMA 0.96                           // exponential weighted mean average lambda
//
// water safety (all times in miliseconds)
//
// [IMPORTANT] these limits are what stops a flood when a water level sensor fails: measure how long your pumps
// really need and set the limits just above it!
//
#define WATER_SENSOR_LOW_LEVEL_TIME 1000UL         // the sensor must report "low" for this long to be trusted (avoids false positives)
#define WATER_SENSOR_HIGH_LEVEL_TIME 20000UL       // the sensor must report "ok" for this long to be trusted (also is the "water refill" margin)
#define WATER_REPOSITION_MAX_TIME 300000UL         // maximum continuous run of the water reposition pump on evaporation refill (default: 5 min)
#define WATER_REPOSITION_DAILY_MAX_TIME 600000UL   // maximum run of the water reposition pump on 24 hours, PWC not included (default: 10 min)
#define PWC_DRAIN_MAX_TIME 1200000UL               // maximum continuous run of the drain pump (default: 20 min)
#define PWC_SUMP_MAX_TIME 300000UL                 // PWC: maximum time to empty the sump into the aquarium (default: 5 min)
#define PWC_REFILL_MAX_TIME 1800000UL              // PWC: maximum time to refill with fresh water (default: 30 min)
#define TEMPERATURE_HYSTERESIS 0.3                 // cooler stops (and heater is released) this much below the maximum temperature (C)
//
// pH sensor (PH4502C) calibration: see docs!
//
#define PH_NEUTRAL_VOLTAGE 2.50                    // voltage measured at a pH 7.0 buffer solution
#define PH_VOLTAGE_PER_UNIT 0.18                   // voltage drop for each pH unit
//
#define ALTITUDE_METERS 0                          // your altitude (in meters): required for sea level pressure

//
// MQTT configuration
//
// remark: LAN only, the wi-fi module has its own MQTT settings ("aquarioino_wifi.ino")
#define MQTT_BROKER_ADDRESS "192.168.68.93"        // MQTT broker server ip
#define MQTT_BROKER_PORT 1883                      // MQTT broker port
#define MQTT_USERNAME  "mqtt-user"                 // can be omitted if not needed
#define MQTT_PASSWORD  "mqtt-pass"                 // can be omitted if not needed
#define MQTT_DISCOVERY_TOPIC "homeassistant"       // MQTT discovery topic prefix 
#define MQTT_STATES_TOPIC "aquarioino/state"       // MQTT state topic prefix 
#define MQTT_COMMAND_TOPIC "aquarioino/cmd"        // MQTT topic for custom text commands
#define MQTT_TIME_SYNC_TOPIC "ha/datetime"         // [optional] home assistant MQTT topic that broadcast current date/time (see the docs)
#define MQTT_AVAILABILITY_TIME 60000UL             // time to send MQTT availability (default: 1 min)
//
// tasks periods (in miliseconds)
//
#define CONTROL_TIME 100UL                         // water levels, PWC, safety and relays
#define CLOCK_TIME 1000UL                          // real time clock and timers
#define SENSORS_TIME 5000UL                        // temperature, pH, humidity and pressure
#define DISPLAY_PAGE_TIME 5000UL                   // LCD page rotation
#define PRESSURE_HISTORY_TIME 1800000UL            // weather station samples (default: 30 min)
#define NETWORK_RETRY_TIME 30000UL                 // retry time for ethernet / MQTT connection
#define NETWORK_DHCP_TIMEOUT 5000UL                // maximum time waiting for an ip address
#define NETWORK_CONNECT_TIMEOUT 2000               // maximum time waiting for the MQTT broker
#define BUTTON_DEBOUNCE_TIME 50UL                  // push button debounce
#define LOOP_FROZEN_TIME 30000U                    // pumps and heater are turned off if the main loop freezes for this long (maximum: 65000)
#define CLOCK_MAX_FAILURES 10                      // consecutive clock reading failures (one each second) to suspend the timers
#define LINK_BAUD_RATE 38400                       // serial link with the wi-fi module (the same of "aquarioino_wifi.ino")
#define LINK_REFRESH_TIME 10000UL                  // time to send all values again to the wi-fi module
#define LINK_STARTUP_TIME 6000UL                   // commands of the wi-fi module are ignored after a restart (do not reduce it: a command sent before the restart is repeated for up to 5 s)
#define LINK_COMMAND_MEMORY_TIME 10000UL           // a command repeated by the wi-fi module during this time is not executed again
#define DHCP_REBIND_FAILED 3                       // "Ethernet.maintain" result (do not change)
//
// debug & testing flags
//
#define DEBUG_MODE false                           // enable/disables serial debugging messages
// testing routines: enable flags to test hardware / wiring 
#define DEBUG_LCD_ROUTINE false                    // test routine for LCD display (shows test message)
#define DEBUG_RTC_ROUTINE false                    // test routine for RTC (shows curent time)
#define DEBUG_RELAY_ROUTINE false                  // test routine for Relay (activate relay channels in sequence)
#define DEBUG_PUSH_BUTTONS_ROUTINE false           // test routine for push buttons
#define DEBUG_WATER_LEVEL_SENSORS_ROUTINE false    // test routine for water level sensors
#define DEBUG_WATER_REPOSITION_PUMP_ROUTINE false  // test routine for repostion pump
#define DEBUG_COOLER_FAN_ROUTINE false             // test routine for cooler fan
//
//
// pins definitions (Arduino Mega 2560 pro mini)
//
// reserved: 20/21 (I2C: clock and barometer), 50 to 53 (SPI: ethernet, LAN only) and 18/19 (Serial1: ESP32, Wi-fi only)
//
// LCD
#define LCD_PIN_RS 12                              // LCD pin 4   
#define LCD_PIN_ENABLED 11                         // LCD pin 6   
#define LCD_PIN_D4 5                               // LCD pin 11
#define LCD_PIN_D5 4                               // LCD pin 12
#define LCD_PIN_D6 3                               // LCD pin 13
#define LCD_PIN_D7 2                               // LCD pin 14
// relays
#define RELAY_SIZE 8                               // do not change: 8 channels relay recommended!
#define RELAY_HEATER_PIN 22                        // relay heater (normally open, common on 110vac) - [IMPORTANT] it was 20 up to version 2.0: conflicts with I2C!
#if (USE_WIFI_MODULE == true)
  // [IMPORTANT] pins 18 (TX1) and 19 (RX1) are connected to the ESP32: these relays should be moved!
  #define RELAY_LIGHTS_PIN 33                      // relay lightening (normally open, common on 110vac)
  #define RELAY_FILTER_UV_PIN 34                   // relay filter UV (normally open, common on 110vac)
#else
  #define RELAY_LIGHTS_PIN 19                      // relay lightening (normally open, common on 110vac)
  #define RELAY_FILTER_UV_PIN 18                   // relay filter UV (normally open, common on 110vac)
#endif
#define RELAY_SUMP_PUMP_PIN 17                     // relay sump pump (normally open, common on 110vac)
#define RELAY_DRAIN_PUMP_PIN 16                    // relay drain pump (normally open, common on 110vac)
#define RELAY_WATER_REPOSITION_PUMP_PIN 13         // relay water reposition pump (normally open, common on 110vac) - remark: shared with the builtin led
#define RELAY_COOLER_FAN_PIN 14                    // relay cooler fan (normally open, common on 5v/12vdc)
#define RELAY_FEEDER_PIN 15                        // relay feeder (normally open, common on short circuit at my old boyu feeder "feed button")
// water level sensors: HIGH = water ok (sensor closed to 5v), LOW = low water (sensor opened, 10k pull-down resistor to Gnd)
#define DRAIN_WATER_LOW_LEVEL_SENSOR_PIN 23        // this water level sensor should be located where the PWC must stop draining (see diagram above)
#define SUMP_WATER_LOW_LEVEL_SENSOR_PIN 24         // this water level sensor should be located at minimum level of the sump pump (see diagram above)
// LAN ethernet module
#define ETHERNETMODULE_PIN_CS 10                   // Ethernet ENC28J60 (CS)
// sensors
#define WATER_TEMPERATURE_SENSOR_DS18B20_PIN 7     // sensor DS18B20 (digital, 1-wire)
#define AIR_TEMPERATURE_SENSOR_DHT11_PIN 8         // sensor DHT11   (digital)
#define WATER_PH_SENSOR_PH450C_PIN A6              // sensor Ph4502c (analog)
// buttons and leds
#define PUSH_BUTTON_TURN_OFF_PIN 25
#define PUSH_BUTTON_RESTART_PIN 26
#define PUSH_BUTTON_LIGHTS_PIN 27
#define PUSH_BUTTON_PWC_ROUTINE_PIN 28
#define PUSH_BUTTON_MANUAL_CLEANING_PIN 39
#define PUSH_BUTTON_FEEDING_PIN 30 
// steper motor
#define STEPPER_MOTOR_STEP_PIN 31
#define STEPPER_MOTOR_DIRECTION_PIN 32
//
// LCD text messages (MAX 16 characters) - [pt-BR]
//
#define TEXT_CLOCK_NOT_FOUND F("Clock not found!")
#define TEXT_GOOD_MORNING F("Bom dia!")
#define TEXT_GOOD_AFTERNOON F("Boa tarde!")
#define TEXT_GOOD_NIGHT F("Boa noite!")
#define TEXT_AIR_TEMPERATURE F("Temp Ar: ")
#define TEXT_AIR_HUMIDITY F("Umid Ar: ")
#define TEXT_AIR_PRESSURE F("P Atm: ")
#define TEXT_ALTITUDE F("Altitude: ")
#define TEXT_WATER_TEMPERATURE F("T agua: ")
#define TEXT_WATER_PH F("pH agua: ")
#define TEXT_MIN F("Min: ")
#define TEXT_MAX F("Max: ")
#define TEXT_AVG F("Med: ")
#define TEXT_LIGHTS F("Luz: ")
#define TEXT_ON F("ON")
#define TEXT_OFF F("OFF")
#define TEXT_TIMER F("TIMER")
#define TEXT_FEED F("Feed: ")
#define TEXT_ALARM_PWC_FAILED F("Falha na TPA!")
#define TEXT_ALARM_PUMP_TIMEOUT F("Bomba bloqueada!")
#define TEXT_ALARM_LOW_WATER_LEVEL F("Nivel agua baixo")
#define TEXT_ALARM_TEMPERATURE_SENSOR F("Falha sensor T!")
#define TEXT_ALARM_HIGH_TEMPERATURE F("T alta: ")
#define TEXT_ALARM_LOW_TEMPERATURE F("T baixa: ")
#define TEXT_ALARM_HIGH_PH F("Ph alto: ")
#define TEXT_ALARM_LOW_PH F("Ph baixo: ")
#define TEXT_PWC_STARTING F("T P A")
#define TEXT_DRAINING_WATER F("Drenando agua...")
#define TEXT_CHECKING F("Verificando...")
#define TEXT_REPLACING_WATER F("Repondo agua...")
#define TEXT_MANUAL_CLEANING F("Limpeza manual")
#define TEXT_TURN_STARTING F("Iniciando...")
#define TEXT_TURN_OFF F("Desligado")
#define TEXT_LOCAL_FORECAST F("Forecast local:")
#define TEXT_WEATHER_NO_FORECAST F("Sem previsao")
#define TEXT_WEATHER_GOOD F("Tempo BOM")
#define TEXT_WEATHER_DRY F("Tempo seco")
#define TEXT_WEATHER_NO_CHANGES F("Sem alteracao")
#define TEXT_WEATHER_LIGHT_RAIN F("Chuva fraca")
#define TEXT_WEATHER_RAINING F("Chuva forte")
#define TEXT_WEATHER_HEAVY_RAIN F("Chuva torrencial")
#define TEXT_WEATHER_TUNDERSTORM F("TEMPESTADE")
// relay names (MQTT commands)
#define TEXT_RELAY_LIGHTS F("light")
#define TEXT_RELAY_HEATER F("heater")
#define TEXT_RELAY_FILTER F("filter")
#define TEXT_RELAY_COOLER F("cooler")
#define TEXT_RELAY_SUMP_PUMP F("sump")
#define TEXT_RELAY_REPOSITION_PUMP F("repo")
#define TEXT_RELAY_DRAIN_PUMP F("drain")
#define TEXT_RELAY_FEED F("feed")
//
// EEPROM
//
#define EEPROM_START_ADDRESS 0
#define EEPROM_FLAGS_ADDRESS 1
#define EEPROM_FLAG_TIMERS_ENABLED_BIT 0
#define EEPROM_FLAG_FEEDER_TIMERS_ENABLED_BIT 1
#define EEPROM_ALARM_BOUNDS_ADDRESS 2
#define EEPROM_FEEDER_TURNS_ADDRESS (EEPROM_ALARM_BOUNDS_ADDRESS + 4 * sizeof(float))
#define EEPROM_BLOCKED_PUMPS_ADDRESS (EEPROM_FEEDER_TURNS_ADDRESS + 1)
#define EEPROM_TIMERS_ADDRESS (EEPROM_BLOCKED_PUMPS_ADDRESS + 1)
#define EEPROM_START_CHECK 0x26                    // change it whenever the EEPROM layout changes
//
// default alarm bounds and timers (used until something is saved on EEPROM)
//
#define DEFAULT_ALARM_BOUND_TEMP_MAX 29.1
#define DEFAULT_ALARM_BOUND_TEMP_MIN 26.0
#define DEFAULT_ALARM_BOUND_PH_MAX 8.9
#define DEFAULT_ALARM_BOUND_PH_MIN 7.5
// accepted range for the alarm bounds
#define TEMP_MIN 10
#define TEMP_MAX 32
#define PH_MIN 3
#define PH_MAX 12
// timers start/end hours
#define DEFAULT_TIMER_LIGHT_ON 6
#define DEFAULT_TIMER_LIGHT_OFF 23
#define DEFAULT_TIMER_UV_ON 8
#define DEFAULT_TIMER_UV_OFF 15
#define DEFAULT_TIMER_FEED_1 7
#define DEFAULT_TIMER_FEED_2 12
#define DEFAULT_TIMER_FEED_3 18

#if (USE_HOME_ASSISTANT == true && USE_WIFI_MODULE == false)
  #if (USE_ETHERNET_ENC28J60 == true)
    #include <EthernetENC.h>
  #else
    #include <Ethernet.h>
  #endif
  #include <ArduinoHA.h>
#endif

//--------------------------------------------------------------------------------------------------
//
// types
//
//--------------------------------------------------------------------------------------------------

// relays (same order of RELAY_PINS)
enum RelayIndex : byte {
  RELAY_LIGHTS, RELAY_HEATER, RELAY_FILTER_UV, RELAY_COOLER, RELAY_SUMP, RELAY_REPOSITION, RELAY_DRAIN, RELAY_FEEDER
};
constexpr byte RELAY_PINS[RELAY_SIZE] = {RELAY_LIGHTS_PIN, RELAY_HEATER_PIN, RELAY_FILTER_UV_PIN, RELAY_COOLER_FAN_PIN,
  RELAY_SUMP_PUMP_PIN, RELAY_WATER_REPOSITION_PUMP_PIN, RELAY_DRAIN_PUMP_PIN, RELAY_FEEDER_PIN};

// aquarium operation mode
enum Mode : byte { MODE_RUNNING, MODE_PWC, MODE_MANUAL_CLEANING, MODE_TURNED_OFF };

// partial water change (PWC) steps
enum PwcStep : byte { PWC_DRAIN, PWC_EMPTY_SUMP, PWC_REFILL };

// user command over a relay: it is kept until the automation (timer, thermostat, etc) changes its own mind
enum Override : byte { OVERRIDE_NONE, OVERRIDE_ON, OVERRIDE_OFF };

// LCD pages
enum Page : byte {
  PAGE_DATETIME, PAGE_WATER_TEMPERATURE_MIN, PAGE_WATER_TEMPERATURE_MAX, PAGE_WATER_TEMPERATURE_AVG, PAGE_WATER_PH,
  PAGE_AIR_TEMPERATURE, PAGE_AIR_PRESSURE, PAGE_WEATHER_FORECAST, PAGE_FLAGS, PAGE_SIZE
};

// alarms (in priority order)
enum Alarm : byte {
  ALARM_NONE, ALARM_PWC_FAILED, ALARM_PUMP_TIMEOUT, ALARM_LOW_WATER_LEVEL, ALARM_TEMPERATURE_SENSOR,
  ALARM_HIGH_TEMPERATURE, ALARM_LOW_TEMPERATURE, ALARM_LOW_PH, ALARM_HIGH_PH
};

enum Weather : byte {
  WEATHER_NO_FORECAST, WEATHER_GOOD, WEATHER_DRY, WEATHER_NO_CHANGES, WEATHER_LIGHT_RAIN, WEATHER_RAINING,
  WEATHER_HEAVY_RAIN, WEATHER_THUNDERSTORM
};

struct timer {
  bool enabled;
  bool active;                 // false: free position
  byte relayIndex;             // relay index: [0, RELAY_SIZE - 1]
  byte turnOnHour;             // hh [0 - 23]
  byte turnOnMinute;           // mm [0 - 59]
  byte turnOffHour;            // hh [0 - 23]
  byte turnOffMinute;          // mm [0 - 59]
};

struct measure {
  float value;
  float average;
  float max;
  float min;
  bool measured;               // false: never measured
  bool valid;                  // false: never measured or sensor failure
  byte failures;               // consecutive reading failures
};

// periodic task (cooperative multitasking): never use "delay" on the main loop!
struct Task {
  unsigned long period;
  unsigned long last;
  bool started;
  bool due() {
    const unsigned long now = millis();
    if (started && now - last < period)
      return false;
    started = true;
    last = now;
    return true;
  }
};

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

// water level sensor (debounced)
struct WaterLevel {
  byte pin;
  bool low;                    // confirmed state
  bool pending;                // sensor disagrees with the confirmed state...
  unsigned long since;         // ...since this time
};

struct Button {
  byte pin;
  bool pressed;                // confirmed state
  bool pending;
  unsigned long since;
};

// LCD line: truncates at 16 characters
class TextLine : public Print {
  public:
    char text[17];
    byte length;
    void clear() { length = 0; text[0] = '\0'; }
    size_t write(uint8_t c) override {
      if (length >= 16)
        return 0;
      text[length++] = (char)c;
      text[length] = '\0';
      return 1;
    }
    using Print::write;
};

// values that can be changed by home assistant
enum Setting : byte { SETTING_TEMP_MAX, SETTING_TEMP_MIN, SETTING_PH_MAX, SETTING_PH_MIN, SETTING_FEEDER_TURNS };

//
// wiring checks
//
constexpr bool isRelayPin(byte pin, byte index = 0) {
  return index < RELAY_SIZE && (RELAY_PINS[index] == pin || isRelayPin(pin, index + 1));
}
#if (USE_RELAYS == true && (USE_RTC_CLOCK == true || USE_AIR_PRESSURE_SENSOR == true))
  static_assert(!isRelayPin(20) && !isRelayPin(21), "pins 20 and 21 are the I2C bus (clock and barometer): move the relay to another pin!");
#endif
#if (USE_RELAYS == true && USE_WIFI_MODULE == true)
  static_assert(!isRelayPin(18) && !isRelayPin(19), "pins 18 and 19 are the serial port of the wi-fi module: move the relay to another pin!");
#elif (USE_RELAYS == true && USE_HOME_ASSISTANT == true)
  static_assert(!isRelayPin(50) && !isRelayPin(51) && !isRelayPin(52) && !isRelayPin(53) && !isRelayPin(ETHERNETMODULE_PIN_CS),
    "pins 50 to 53 are the SPI bus (ethernet module): move the relay to another pin!");
#endif
static_assert(MAX_NUMBER_OF_TIMERS >= 5 && MAX_NUMBER_OF_TIMERS <= 200, "MAX_NUMBER_OF_TIMERS should be in range 5 to 200");

//--------------------------------------------------------------------------------------------------
//
// prototypes
//
//--------------------------------------------------------------------------------------------------
bool isTimeInWindow(unsigned int now, unsigned int on, unsigned int off);
bool isValidTimer(const timer& t);
void updateMeasure(measure& state, float value, float lowest, float highest);
void updateWaterLevel(WaterLevel& level);
bool isPressed(Button& button);
void setOverride(byte relay, bool state);
void clearOverrides();
void releasePump(byte relay);
void setMode(Mode mode);
void restart();
void startPwc();
void updatePwc();
void finishPwc(bool success);
void feed();
void runFeeder();
void runTimers();
void controlRelays();
void automaticStates(bool* wanted);
void applySafetyRules(bool* wanted);
void writeRelay(byte relay, bool state);
void updateThermostat();
Alarm getAlarm();
Weather getForecast();
Weather forecastFromTrend(float change, float humidity);
void updatePressureHistory();
void setupClock();
void readClock();
void readSensors();
void readWaterTemperature();
void readButtons();
void updateDisplay();
void showPage();
void loadConfigurations();
void saveConfigurations();
void saveBlockedPumps();
void loadBlockedPumps();
void setupHeartbeat();
void checkHeartbeat();
void recoverFromFreeze();
void loadDefaultConfigurations();
void loadDefaultTimers();
bool loadTimers();
void saveTimers();
void cleanTimers();
bool setTimerEnabled(unsigned int index, bool enabled);
bool deleteTimer(unsigned int index);
bool addTimer(byte relay, unsigned int hourOn, unsigned int minuteOn, unsigned int hourOff, unsigned int minuteOff);
bool updateTimer(unsigned int index, unsigned int hourOn, unsigned int minuteOn, unsigned int hourOff, unsigned int minuteOff);
const __FlashStringHelper* relayName(byte relay);
byte relayByName(const char* name);
const __FlashStringHelper* weatherName(Weather weather);
bool testComponents();
#if (USE_HOME_ASSISTANT == true)
  void setupHomeAssistant();
  void handleNetwork();
  void sendStatesMessage();
  #if (USE_WIFI_MODULE == false)
    void publishStates();
    void onConnected();
    void onMessage(const char* topic, const uint8_t* payload, uint16_t length);
    void onLightStateCommand(bool state, HALight* sender);
    void onSwitchCommand(bool state, HASwitch* sender);
    void onButtonCommand(HAButton* sender);
    void onNumberChange(HANumeric value, HANumber* sender);
  #endif
  bool synchronizeTime(const char* message);
  bool changeSetting(Setting setting, float value);
  bool executeMqttCommand(char* command);
#endif

//--------------------------------------------------------------------------------------------------
//
// globals
//
//--------------------------------------------------------------------------------------------------
#if (USE_LCD_DISPLAY == true)
  // LCD Display (16 x 2)
  LiquidCrystal _lcd(LCD_PIN_RS, LCD_PIN_ENABLED, LCD_PIN_D4, LCD_PIN_D5, LCD_PIN_D6, LCD_PIN_D7);
#endif
#if (USE_RTC_CLOCK == true)
  // real time clock (I2C)
  RTC_DS3231 _clock;
#endif
#if (USE_WATER_TEMPERATURE_SENSOR == true)
  // water temperature (DS18B20)
  OneWire oneWire(WATER_TEMPERATURE_SENSOR_DS18B20_PIN);
  DallasTemperature _sensorWaterTemperature(&oneWire);
#endif
#if (USE_AIR_TEMPERATURE_SENSOR == true)
  // air temperature and humidity (DHT11)
  DHT _sensorAirTemperature(AIR_TEMPERATURE_SENSOR_DHT11_PIN, DHT11);
#endif
#if (USE_AIR_PRESSURE_SENSOR == true)
  // air pressure (BMP180, I2C)
  Adafruit_BMP085 _sensorAirPressure;
  bool _hasPressureSensor = false;
#endif

// operation
Mode _mode = MODE_RUNNING;
PwcStep _pwcStep = PWC_DRAIN;
unsigned long _pwcStepStart = 0;
bool _pwcFailed = false;                                // last PWC was aborted by a safety limit
// relays
bool _relayOn[RELAY_SIZE];                              // current state
bool _automaticOn[RELAY_SIZE];                          // state wanted by the automation
Override _overrides[RELAY_SIZE];                        // user commands
unsigned long _relayOnSince[RELAY_SIZE];
bool _pumpBlocked[RELAY_SIZE];                          // pump exceeded its maximum time: blocked until "restart" (even after a power loss)
DailyUse _refillUse;                                    // evaporation refill
volatile bool _loopAlive = true;                        // main loop is running (see "checkHeartbeat")
volatile bool _loopFrozen = false;                      // main loop was frozen: pumps and heater were turned off
bool _tooHot = false;
// water levels
WaterLevel _drainLevel = {DRAIN_WATER_LOW_LEVEL_SENSOR_PIN, false, false, 0};
WaterLevel _sumpLevel = {SUMP_WATER_LOW_LEVEL_SENSOR_PIN, false, false, 0};
// measured values
measure _waterTemperature;                              // water temperature (C)
measure _waterPh;                                       // water pH
measure _airTemperature;                                // air temperature (C)
measure _airHumidity;                                   // air humidity (%)
measure _airPressure;                                   // atmosferic pressure (hPa)
measure _airAltitude;                                   // altitude (m)
measure _airSealevelPressure;                           // sea level pressure (hPa)
// weather station: average pressure of the last 3 hours
#define PRESSURE_HISTORY_SIZE 7
float _pressureHistory[PRESSURE_HISTORY_SIZE];
byte _pressureHistoryCount = 0;
byte _pressureHistoryNext = 0;
// clock & timers
DateTime _now;
bool _clockFound = false;                               // clock module was found on startup
bool _clockValid = false;                               // current time is known
byte _clockFailures = 0;                                // consecutive reading failures
timer _timers[MAX_NUMBER_OF_TIMERS];
bool _timersEnabled = USE_STANDALONE_TIMERS;
bool _feedingTimersEnabled = ENABLE_FEEDING_TIMER;
byte _hasTimer = 0x00;                                  // relays with an enabled timer (one bit for each relay)
byte _timerOn = 0x00;                                   // relays that a timer wants turned on (one bit for each relay)
uint32_t _lastFeedMinute = 0;                           // feeds just once for each feeding timer
// feeder
byte _feederTurns = FEEDER_TURNS;
byte _feederPendingTurns = 0;
// alarm bounds
float _temperatureMax = DEFAULT_ALARM_BOUND_TEMP_MAX;
float _temperatureMin = DEFAULT_ALARM_BOUND_TEMP_MIN;
float _phMax = DEFAULT_ALARM_BOUND_PH_MAX;
float _phMin = DEFAULT_ALARM_BOUND_PH_MIN;
// display
byte _page = PAGE_DATETIME;
bool _displayChanged = false;
TextLine _line1;
TextLine _line2;
// tasks
Task _controlTask = {CONTROL_TIME, 0, false};
Task _clockTask = {CLOCK_TIME, 0, false};
Task _sensorsTask = {SENSORS_TIME, 0, false};
Task _displayTask = {DISPLAY_PAGE_TIME, 0, false};
Task _pressureTask = {PRESSURE_HISTORY_TIME, 0, false};
bool _waterTemperatureRequested = false;
unsigned long _waterTemperatureRequestTime = 0;
// buttons
Button _buttonTurnOff = {PUSH_BUTTON_TURN_OFF_PIN, false, false, 0};
Button _buttonRestart = {PUSH_BUTTON_RESTART_PIN, false, false, 0};
Button _buttonLights = {PUSH_BUTTON_LIGHTS_PIN, false, false, 0};
Button _buttonPwc = {PUSH_BUTTON_PWC_ROUTINE_PIN, false, false, 0};
Button _buttonCleaning = {PUSH_BUTTON_MANUAL_CLEANING_PIN, false, false, 0};
Button _buttonFeed = {PUSH_BUTTON_FEEDING_PIN, false, false, 0};

//--------------------------------------------------------------------------------------------------
//
// main code
//
//--------------------------------------------------------------------------------------------------

void setup() {
  //
  // initialization
  //
  #if (DEBUG_MODE == true)
    Serial.begin(115200);
    Serial.println(F("starting..."));
  #endif

  #if (USE_RELAYS == true)
    for (byte i = 0; i < RELAY_SIZE; i++) {
      // relays are active LOW: sets the level BEFORE the pin mode (or all relays blink on startup)
      digitalWrite(RELAY_PINS[i], HIGH);
      pinMode(RELAY_PINS[i], OUTPUT);
    }
  #endif
  if (!isRelayPin(LED_BUILTIN))
    pinMode(LED_BUILTIN, OUTPUT);

  #if (USE_WATER_LEVEL_SENSORS == true)
    pinMode(DRAIN_WATER_LOW_LEVEL_SENSOR_PIN, INPUT);
    pinMode(SUMP_WATER_LOW_LEVEL_SENSOR_PIN, INPUT);
  #endif

  #if (USE_PUSH_BUTTONS == true)
    pinMode(PUSH_BUTTON_TURN_OFF_PIN, INPUT_PULLUP);
    pinMode(PUSH_BUTTON_RESTART_PIN, INPUT_PULLUP);
    pinMode(PUSH_BUTTON_LIGHTS_PIN, INPUT_PULLUP);
    pinMode(PUSH_BUTTON_PWC_ROUTINE_PIN, INPUT_PULLUP);
    pinMode(PUSH_BUTTON_MANUAL_CLEANING_PIN, INPUT_PULLUP);
    pinMode(PUSH_BUTTON_FEEDING_PIN, INPUT_PULLUP);
  #endif

  #if (ENABLE_FEEDING == true && FEEDING_AS_PUSH_BUTTON == false)
    pinMode(STEPPER_MOTOR_STEP_PIN, OUTPUT);
    pinMode(STEPPER_MOTOR_DIRECTION_PIN, OUTPUT);
  #endif

  #if (USE_LCD_DISPLAY == true)
    _lcd.begin(16, 2);
    _lcd.print(TEXT_TURN_STARTING);
  #endif

  #if (USE_RTC_CLOCK == true || USE_AIR_PRESSURE_SENSOR == true)
    Wire.begin();
    #if defined(WIRE_HAS_TIMEOUT)
      // a faulty I2C device should not freeze the pumps control
      Wire.setWireTimeout(25000, true);
    #endif
  #endif
  setupClock();

  #if (USE_WATER_TEMPERATURE_SENSOR == true)
    _sensorWaterTemperature.begin();
    // do not blocks the main loop while measuring (~ 750 ms)
    _sensorWaterTemperature.setWaitForConversion(false);
  #endif
  #if (USE_AIR_TEMPERATURE_SENSOR == true)
    _sensorAirTemperature.begin();
  #endif
  #if (USE_AIR_PRESSURE_SENSOR == true)
    _hasPressureSensor = _sensorAirPressure.begin();
    #if (DEBUG_MODE == true)
      if (!_hasPressureSensor)
        Serial.println(F("ERROR: air pressure sensor BMP180 not found!"));
    #endif
  #endif
  loadConfigurations();
  // [IMPORTANT] a power loss does not release a blocked pump: the water level sensor may still be broken
  loadBlockedPumps();
  #if (USE_HOME_ASSISTANT == true)
    setupHomeAssistant();
  #endif
  _automaticOn[RELAY_LIGHTS] = true;
  setupHeartbeat();
}

void loop() {
  //
  // main loop: each task runs on its own period and none of them waits (cooperative multitasking), so
  // buttons, water levels and safety limits are always being checked - even during a partial water change
  //
  _loopAlive = true;
  if (testComponents())
    // testing routine was executed! do not continue!!!
    return;

  if (_clockTask.due()) {
    readClock();
    runTimers();
    if (!isRelayPin(LED_BUILTIN))
      digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
  }

  if (_sensorsTask.due())
    readSensors();
  readWaterTemperature();
  if (_airPressure.valid && _pressureTask.due())
    updatePressureHistory();

  readButtons();
  runFeeder();

  if (_controlTask.due()) {
    #if (USE_WATER_LEVEL_SENSORS == true)
      updateWaterLevel(_drainLevel);
      updateWaterLevel(_sumpLevel);
    #endif
    updateThermostat();
    updatePwc();
    controlRelays();
  }

  if (_displayChanged)
    updateDisplay();
  else if (_displayTask.due()) {
    _page = (_page + 1) % PAGE_SIZE;
    updateDisplay();
  }

  #if (USE_HOME_ASSISTANT == true)
    handleNetwork();
  #endif
}

//--------------------------------------------------------------------------------------------------
//
// operation modes
//
//--------------------------------------------------------------------------------------------------

void setMode(Mode mode) {
  //
  // changes the operation mode (user commands over the relays are discarded)
  //
  clearOverrides();
  _displayChanged = true;
  if (_mode == mode)
    return;
  _mode = mode;

  #if (DEBUG_MODE == true)
    Serial.print(F("mode: "));
    Serial.println(mode);
  #endif
}

void restart() {
  //
  // back to normal operation: acknowledges all failures
  //
  for (byte i = 0; i < RELAY_SIZE; i++)
    if (_pumpBlocked[i])
      releasePump(i);
  _pwcFailed = false;
  _automaticOn[RELAY_LIGHTS] = true;
  _page = PAGE_DATETIME;
  setMode(MODE_RUNNING);
}

void startPwc() {
  //
  // starts the automated partial water change (PWC)
  //
  #if (USE_RELAYS == true && USE_WATER_LEVEL_SENSORS == true)
    if (_mode == MODE_PWC)
      return;
    // the levels are only confirmed some time after a power on: also reads the sensors right now
    const bool drainLow = _drainLevel.low || digitalRead(DRAIN_WATER_LOW_LEVEL_SENSOR_PIN) == LOW;
    const bool sumpLow = _sumpLevel.low || digitalRead(SUMP_WATER_LOW_LEVEL_SENSOR_PIN) == LOW;
    if (drainLow || sumpLow || _pumpBlocked[RELAY_DRAIN] || _pumpBlocked[RELAY_REPOSITION]) {
      // [IMPORTANT] a broken sensor also reports "low": the PWC would skip the drain and refill a full aquarium.
      // A blocked pump must be acknowledged before ("restart")
      _pwcFailed = true;
      _displayChanged = true;
      return;
    }
    restart();
    _pwcStep = PWC_DRAIN;
    _pwcStepStart = millis();
    setMode(MODE_PWC);
  #endif
}

void finishPwc(bool success) {
  //
  // ends the PWC: on failures, the pump that exceeded its time limit keeps blocked until "restart"
  //
  _pwcFailed = !success;
  setMode(MODE_RUNNING);
}

void updatePwc() {
  //
  // automated partial water change (PWC):
  //
  //   1) drain: removes dirt water from the aquarium until the "drain" sensor is low
  //   2) empty sump: moves the sump water to the aquarium until the "sump" sensor is low
  //   3) refill: adds fresh water to the aquarium. When it is full, it overflows into the sump and the
  //      "sump" sensor closes again: original water level restored!
  //
  if (_mode != MODE_PWC)
    return;

  if (_pumpBlocked[RELAY_DRAIN] || _pumpBlocked[RELAY_REPOSITION]) {
    finishPwc(false);
    return;
  }

  const PwcStep step = _pwcStep;
  switch (step) {
    case PWC_DRAIN:
      if (_drainLevel.low)
        _pwcStep = PWC_EMPTY_SUMP;
      break;
    case PWC_EMPTY_SUMP:
      if (_sumpLevel.low)
        _pwcStep = PWC_REFILL;
      else if (millis() - _pwcStepStart > PWC_SUMP_MAX_TIME)
        // the aquarium is already overflowing into the sump: there is nothing to refill (otherwise, the sump
        // pump or the sensor is broken)
        finishPwc(!_drainLevel.low);
      break;
    case PWC_REFILL:
      if (!_sumpLevel.low)
        finishPwc(true);
      break;
  }

  if (_pwcStep != step) {
    _pwcStepStart = millis();
    _displayChanged = true;
  }
}

//--------------------------------------------------------------------------------------------------
//
// relays
//
//--------------------------------------------------------------------------------------------------

void setOverride(byte relay, bool state) {
  //
  // user command over a relay (button or home assistant)
  //
  if (relay >= RELAY_SIZE)
    return;

  #if (ENABLE_FEEDING == true)
    if (relay == RELAY_FEEDER) {
      // "feeder" relay works different on ENABLE_FEEDING mode
      if (state)
        feed();
      return;
    }
  #endif

  if (_mode != MODE_RUNNING && relay != RELAY_LIGHTS)
    // PWC, manual cleaning or turned off: only the lights can be changed
    return;

  if (state && _pumpBlocked[relay]) {
    // user is aware: gives one more chance for a blocked pump
    releasePump(relay);
  }
  _overrides[relay] = (state ? OVERRIDE_ON : OVERRIDE_OFF);
}

void releasePump(byte relay) {
  //
  // releases a blocked pump, that also gets a new daily limit
  //
  _pumpBlocked[relay] = false;
  if (relay == RELAY_REPOSITION)
    _refillUse.set(0);
  saveBlockedPumps();
}

void clearOverrides() {
  for (byte i = 0; i < RELAY_SIZE; i++)
    _overrides[i] = OVERRIDE_NONE;
}

void controlRelays() {
  //
  // relays states: automation < user < safety rules
  //
  bool wanted[RELAY_SIZE];
  if (_loopFrozen)
    recoverFromFreeze();
  _refillUse.update(_relayOn[RELAY_REPOSITION] && _mode != MODE_PWC);
  automaticStates(wanted);

  for (byte i = 0; i < RELAY_SIZE; i++) {
    if (wanted[i] != _automaticOn[i]) {
      // the automation has changed its mind: user command is over
      _automaticOn[i] = wanted[i];
      _overrides[i] = OVERRIDE_NONE;
    }
    if (_overrides[i] != OVERRIDE_NONE)
      wanted[i] = (_overrides[i] == OVERRIDE_ON);
  }

  applySafetyRules(wanted);

  for (byte i = 0; i < RELAY_SIZE; i++)
    writeRelay(i, wanted[i]);
}

void automaticStates(bool* wanted) {
  //
  // relays states according to timers, thermostat, water levels and PWC
  //
  for (byte i = 0; i < RELAY_SIZE; i++)
    wanted[i] = false;

  if (_mode != MODE_RUNNING) {
    // everything is off, but the lights
    wanted[RELAY_LIGHTS] = true;
    if (_mode == MODE_PWC) {
      wanted[RELAY_DRAIN] = (_pwcStep == PWC_DRAIN);
      wanted[RELAY_SUMP] = (_pwcStep == PWC_EMPTY_SUMP);
      wanted[RELAY_REPOSITION] = (_pwcStep == PWC_REFILL);
    }
    return;
  }

  // default: just what the timers say
  for (byte i = 0; i < RELAY_SIZE; i++)
    wanted[i] = bitRead(_timerOn, i);

  // without timers: lights keep as they are and sump pump is always on
  if (!bitRead(_hasTimer, RELAY_LIGHTS))
    wanted[RELAY_LIGHTS] = _automaticOn[RELAY_LIGHTS];
  if (!bitRead(_hasTimer, RELAY_SUMP))
    wanted[RELAY_SUMP] = true;
  // heater is on unless it is too hot (a timer restricts its working hours)
  wanted[RELAY_HEATER] = !_tooHot && (wanted[RELAY_HEATER] || !bitRead(_hasTimer, RELAY_HEATER));
  wanted[RELAY_COOLER] |= _tooHot;
  // compensates evaporation losses
  wanted[RELAY_REPOSITION] |= _sumpLevel.low;
}

void applySafetyRules(bool* wanted) {
  //
  // these rules are never overridden, neither by timers nor by the user!
  //
  #if (USE_WATER_TEMPERATURE_SENSOR == true)
    if (_tooHot || !_waterTemperature.valid)
      // sensor failure: do not cook the fishes!
      wanted[RELAY_HEATER] = false;
  #endif

  if (_sumpLevel.low) {
    // sump pump (and heater) should not run without water
    wanted[RELAY_SUMP] = false;
    wanted[RELAY_HEATER] = false;
  }
  if (_drainLevel.low) {
    wanted[RELAY_DRAIN] = false;
    // the user command is done: do not drain again after the refill
    _overrides[RELAY_DRAIN] = OVERRIDE_NONE;
  }

  // pumps that may flood the house: limited by time
  const byte pumps[] = {RELAY_REPOSITION, RELAY_DRAIN};
  for (byte i = 0; i < 2; i++) {
    const byte pump = pumps[i];
    unsigned long limit = PWC_DRAIN_MAX_TIME;
    if (pump == RELAY_REPOSITION)
      limit = (_mode == MODE_PWC ? PWC_REFILL_MAX_TIME : WATER_REPOSITION_MAX_TIME);

    const bool timeout = (_relayOn[pump] && millis() - _relayOnSince[pump] > limit);
    // an oscillating sensor (or a leak) never reaches the limit above
    const bool dailyTimeout = (pump == RELAY_REPOSITION && _mode != MODE_PWC && _refillUse.total() >= WATER_REPOSITION_DAILY_MAX_TIME);
    if (wanted[pump] && (timeout || dailyTimeout)) {
      _pumpBlocked[pump] = true;
      saveBlockedPumps();
      _overrides[pump] = OVERRIDE_NONE;
      _displayChanged = true;
    }
    if (_pumpBlocked[pump])
      wanted[pump] = false;
  }
}

//
// main loop heartbeat
//
// The ethernet library waits forever if the module fails in the middle of a transmission, and nothing else would
// turn off a pump. This check runs on a timer interruption (each ~1 ms), so it works even with a frozen main loop
//
void setupHeartbeat() {
  #if defined(__AVR__) && (USE_RELAYS == true)
    // shares the timer 0 with "millis": only enables one more interruption
    TIMSK0 |= _BV(OCIE0B);
  #endif
}

#if defined(__AVR__) && (USE_RELAYS == true)
  ISR(TIMER0_COMPB_vect) {
    checkHeartbeat();
  }
#endif

void checkHeartbeat() {
  static unsigned int stalledTime = 0;
  if (_loopAlive) {
    _loopAlive = false;
    stalledTime = 0;
    return;
  }
  if (stalledTime < LOOP_FROZEN_TIME) {
    stalledTime++;
    return;
  }
  if (_loopFrozen)
    return;
  _loopFrozen = true;
  #if (USE_RELAYS == true)
    digitalWrite(RELAY_PINS[RELAY_DRAIN], HIGH);
    digitalWrite(RELAY_PINS[RELAY_REPOSITION], HIGH);
    digitalWrite(RELAY_PINS[RELAY_HEATER], HIGH);
  #endif
}

void recoverFromFreeze() {
  //
  // main loop is back: the pumps that were running keep blocked until "restart"
  //
  const byte pumps[] = {RELAY_REPOSITION, RELAY_DRAIN};
  for (byte i = 0; i < 2; i++) {
    if (_relayOn[pumps[i]])
      _pumpBlocked[pumps[i]] = true;
    _relayOn[pumps[i]] = false;
  }
  _relayOn[RELAY_HEATER] = false;
  saveBlockedPumps();
  _loopFrozen = false;
  _displayChanged = true;
}

void writeRelay(byte relay, bool state) {
  //
  // [IMPORTANT] relays are active LOW!
  //
  #if (USE_RELAYS == true)
    if (_relayOn[relay] == state)
      return;
    _relayOn[relay] = state;
    if (state)
      _relayOnSince[relay] = millis();
    digitalWrite(RELAY_PINS[relay], (state ? LOW : HIGH));

    #if (DEBUG_MODE == true)
      Serial.print(F(" - relay "));
      Serial.print(relayName(relay));
      Serial.println(state ? F(": on") : F(": off"));
    #endif
  #endif
}

const __FlashStringHelper* relayName(byte relay) {
  switch (relay) {
    case RELAY_LIGHTS: return TEXT_RELAY_LIGHTS;
    case RELAY_HEATER: return TEXT_RELAY_HEATER;
    case RELAY_FILTER_UV: return TEXT_RELAY_FILTER;
    case RELAY_COOLER: return TEXT_RELAY_COOLER;
    case RELAY_SUMP: return TEXT_RELAY_SUMP_PUMP;
    case RELAY_REPOSITION: return TEXT_RELAY_REPOSITION_PUMP;
    case RELAY_DRAIN: return TEXT_RELAY_DRAIN_PUMP;
    default: return TEXT_RELAY_FEED;
  }
}

byte relayByName(const char* name) {
  //
  // returns RELAY_SIZE if not found
  //
  byte relay = 0;
  while (relay < RELAY_SIZE && strcmp_P(name, reinterpret_cast<const char*>(relayName(relay))) != 0)
    relay++;
  return relay;
}

void updateThermostat() {
  //
  // the cooler turns on (and the heater turns off) above the maximum temperature
  //
  if (!_waterTemperature.valid)
    _tooHot = false;
  else if (_waterTemperature.value > _temperatureMax)
    _tooHot = true;
  else if (_waterTemperature.value < _temperatureMax - TEMPERATURE_HYSTERESIS)
    _tooHot = false;
}

//--------------------------------------------------------------------------------------------------
//
// feeding
//
//--------------------------------------------------------------------------------------------------

void feed() {
  //
  // feeds the fishes: see "runFeeder"
  //
  #if (ENABLE_FEEDING == true)
    if (_feederPendingTurns == 0)
      _feederPendingTurns = (FEEDING_AS_PUSH_BUTTON ? 1 : _feederTurns);
  #endif
}

void runFeeder() {
  //
  // executes one feeder turn for each main loop
  //
  #if (ENABLE_FEEDING == true)
    if (_feederPendingTurns == 0)
      return;
    _feederPendingTurns--;

    #if (FEEDING_AS_PUSH_BUTTON == true)
      //
      // external feeder: the relay simulates an user pressing the "feed" button. This short wait is
      // intentional: the feeder expects a well defined pulse
      //
      #if (USE_RELAYS == true)
        digitalWrite(RELAY_FEEDER_PIN, LOW);
        delay(FEEDER_PUSH_TIME);
        digitalWrite(RELAY_FEEDER_PIN, HIGH);
      #endif
    #else
      // stepper motor feeder
      digitalWrite(STEPPER_MOTOR_DIRECTION_PIN, HIGH);
      for (unsigned int i = 0; i < FEEDER_STEPPER_MOTOR_PULSER_PER_TURN; i++) {
        // by changing this time delay between the steps we can change the rotation speed
        digitalWrite(STEPPER_MOTOR_STEP_PIN, HIGH);
        delayMicroseconds(STEPPER_MOTOR_DELAY);
        digitalWrite(STEPPER_MOTOR_STEP_PIN, LOW);
        delayMicroseconds(STEPPER_MOTOR_DELAY);
      }
    #endif
  #endif
}

//--------------------------------------------------------------------------------------------------
//
// sensors & buttons
//
//--------------------------------------------------------------------------------------------------

void updateMeasure(measure& state, float value, float lowest, float highest) {
  //
  // stores a new measured value. Values out of the range [lowest, highest] are reading failures: they are
  // ignored, but 3 failures in a row invalidates the measure
  //
  if (isnan(value) || value < lowest || value > highest) {
    if (state.failures < 3 && ++state.failures == 3)
      state.valid = false;
    return;
  }
  state.failures = 0;

  if (!state.measured) {
    // first value
    state.measured = true;
    state.average = value;
    state.max = value;
    state.min = value;
  }
  state.valid = true;
  state.value = value;
  // exponential weighted mean avarage (EWMA)
  state.average = (1 - LAMBDA_EWMA) * value + LAMBDA_EWMA * state.average;
  if (value > state.max)
    state.max = value;
  if (value < state.min)
    state.min = value;
}

void updateWaterLevel(WaterLevel& level) {
  //
  // reads a water level sensor (opened / LOW = low water level): a new state should be stable for some time
  //
  const bool low = (digitalRead(level.pin) == LOW);
  if (low == level.low) {
    level.pending = false;
    return;
  }
  if (!level.pending) {
    level.pending = true;
    level.since = millis();
    return;
  }
  if (millis() - level.since >= (low ? WATER_SENSOR_LOW_LEVEL_TIME : WATER_SENSOR_HIGH_LEVEL_TIME)) {
    level.low = low;
    level.pending = false;
    _displayChanged = true;
  }
}

void readSensors() {
  //
  // reads all sensors, except water levels
  //
  #if (USE_WATER_PH_SENSOR == true)
    // average of 16 readings: pH probes are noisy
    unsigned int total = 0;
    for (byte i = 0; i < 16; i++)
      total += analogRead(WATER_PH_SENSOR_PH450C_PIN);
    const float voltage = total * 5.0 / (16 * 1024.0);
    updateMeasure(_waterPh, 7.0 + (PH_NEUTRAL_VOLTAGE - voltage) / PH_VOLTAGE_PER_UNIT, 0, 14);
  #endif

  #if (USE_WATER_TEMPERATURE_SENSOR == true)
    if (!_waterTemperatureRequested) {
      // starts to measure: see "readWaterTemperature"
      _sensorWaterTemperature.requestTemperatures();
      _waterTemperatureRequested = true;
      _waterTemperatureRequestTime = millis();
    }
  #endif

  #if (USE_AIR_TEMPERATURE_SENSOR == true)
    updateMeasure(_airTemperature, _sensorAirTemperature.readTemperature(), -40, 80);
    updateMeasure(_airHumidity, _sensorAirTemperature.readHumidity(), 0, 100);
  #endif

  #if (USE_AIR_PRESSURE_SENSOR == true)
    if (_hasPressureSensor) {
      const float pressure = _sensorAirPressure.readPressure() / 100.0;
      updateMeasure(_airPressure, pressure, 300, 1100);
      if (_airPressure.failures == 0) {
        // international barometric formula
        updateMeasure(_airAltitude, 44330.0 * (1.0 - pow(pressure / 1013.25, 0.1903)), -500, 9000);
        updateMeasure(_airSealevelPressure, pressure / pow(1.0 - ALTITUDE_METERS / 44330.0, 5.255), 300, 1200);
      }
    }
  #endif
}

void readWaterTemperature() {
  //
  // gets the water temperature after the end of the conversion
  //
  #if (USE_WATER_TEMPERATURE_SENSOR == true)
    if (_waterTemperatureRequested && millis() - _waterTemperatureRequestTime >= 800) {
      _waterTemperatureRequested = false;
      // also discards the DS18B20 error codes: -127 (disconnected) and 85 (power on)
      updateMeasure(_waterTemperature, _sensorWaterTemperature.getTempCByIndex(0), 0, 60);
    }
  #endif
}

bool isPressed(Button& button) {
  //
  // returns true just once for each press (with debounce)
  //
  const bool pressed = (digitalRead(button.pin) == LOW);
  if (pressed == button.pressed) {
    button.pending = false;
    return false;
  }
  if (!button.pending) {
    button.pending = true;
    button.since = millis();
    return false;
  }
  if (millis() - button.since < BUTTON_DEBOUNCE_TIME)
    return false;
  button.pressed = pressed;
  button.pending = false;
  return pressed;
}

void readButtons() {
  //
  // reads push buttons
  //
  // remark: these pins do not support interruptions on Mega 2560 (only 2, 3, 18 to 21 and the pin change
  // ones), but the main loop never waits: buttons are checked all the time
  //
  #if (USE_PUSH_BUTTONS == true)
    if (isPressed(_buttonTurnOff))
      setMode(MODE_TURNED_OFF);
    if (isPressed(_buttonRestart))
      restart();
    if (isPressed(_buttonLights))
      setOverride(RELAY_LIGHTS, !_relayOn[RELAY_LIGHTS]);
    if (isPressed(_buttonPwc))
      startPwc();
    if (isPressed(_buttonCleaning))
      setMode(MODE_MANUAL_CLEANING);
    if (isPressed(_buttonFeed))
      feed();
  #endif
}

//--------------------------------------------------------------------------------------------------
//
// alarms
//
//--------------------------------------------------------------------------------------------------

Alarm getAlarm() {
  //
  // gets the most important alarm
  //
  #if (ENABLE_SENSOR_ALARMS == true)
    if (_pwcFailed)
      return ALARM_PWC_FAILED;
    if (_pumpBlocked[RELAY_REPOSITION] || _pumpBlocked[RELAY_DRAIN])
      return ALARM_PUMP_TIMEOUT;
    if (_sumpLevel.low && _mode == MODE_RUNNING)
      return ALARM_LOW_WATER_LEVEL;
    #if (USE_WATER_TEMPERATURE_SENSOR == true)
      if (!_waterTemperature.valid) {
        // it is not a failure while waiting for the first measure
        if (_waterTemperature.failures > 0)
          return ALARM_TEMPERATURE_SENSOR;
      }
      else if (_waterTemperature.value > _temperatureMax)
        return ALARM_HIGH_TEMPERATURE;
      else if (_waterTemperature.value < _temperatureMin)
        return ALARM_LOW_TEMPERATURE;
    #endif
    if (_waterPh.valid && _waterPh.average < _phMin)
      return ALARM_LOW_PH;
    if (_waterPh.valid && _waterPh.average > _phMax)
      return ALARM_HIGH_PH;
  #endif
  return ALARM_NONE;
}

//--------------------------------------------------------------------------------------------------
//
// weather station
//
//--------------------------------------------------------------------------------------------------

void updatePressureHistory() {
  _pressureHistory[_pressureHistoryNext] = _airPressure.average;
  _pressureHistoryNext = (_pressureHistoryNext + 1) % PRESSURE_HISTORY_SIZE;
  if (_pressureHistoryCount < PRESSURE_HISTORY_SIZE)
    _pressureHistoryCount++;
}

Weather getForecast() {
  //
  // standalone weather forecast: requires 3 hours of measurements
  //
  #if (ENABLE_WEATHER_STATION == true && USE_AIR_PRESSURE_SENSOR == true)
    if (_airPressure.valid && _pressureHistoryCount == PRESSURE_HISTORY_SIZE)
      // when the history is full, next position is the oldest one
      return forecastFromTrend(_airPressure.average - _pressureHistory[_pressureHistoryNext],
        _airHumidity.valid ? _airHumidity.average : NAN);
  #endif
  return WEATHER_NO_FORECAST;
}

Weather forecastFromTrend(float change, float humidity) {
  //
  // weather forecast by barometric tendency: pressure change (hPa) over the last 3 hours
  // ranges: "slowly" (up to 1.5), "moderate" (up to 3.5), "quickly" (up to 6.0) and "very rapidly"
  //
  if (change < -6.0)
    return WEATHER_THUNDERSTORM;
  if (change < -3.5)
    return WEATHER_HEAVY_RAIN;
  if (change < -2.5)
    return WEATHER_RAINING;
  if (change < -1.5)
    return WEATHER_LIGHT_RAIN;
  if (humidity < 30)
    return WEATHER_DRY;
  if (change > 1.5)
    return WEATHER_GOOD;
  return WEATHER_NO_CHANGES;
}

const __FlashStringHelper* weatherName(Weather weather) {
  switch (weather) {
    case WEATHER_GOOD: return TEXT_WEATHER_GOOD;
    case WEATHER_DRY: return TEXT_WEATHER_DRY;
    case WEATHER_NO_CHANGES: return TEXT_WEATHER_NO_CHANGES;
    case WEATHER_LIGHT_RAIN: return TEXT_WEATHER_LIGHT_RAIN;
    case WEATHER_RAINING: return TEXT_WEATHER_RAINING;
    case WEATHER_HEAVY_RAIN: return TEXT_WEATHER_HEAVY_RAIN;
    case WEATHER_THUNDERSTORM: return TEXT_WEATHER_TUNDERSTORM;
    default: return TEXT_WEATHER_NO_FORECAST;
  }
}

//--------------------------------------------------------------------------------------------------
//
// display
//
//--------------------------------------------------------------------------------------------------

void updateDisplay() {
  //
  // refreshes the LCD display (and serial, on debug mode)
  //
  _displayChanged = false;
  _line1.clear();
  _line2.clear();

  switch (_mode) {
    case MODE_PWC:
      _line1.print(TEXT_PWC_STARTING);
      if (_pwcStep == PWC_DRAIN)
        _line2.print(TEXT_DRAINING_WATER);
      else if (_pwcStep == PWC_EMPTY_SUMP)
        _line2.print(TEXT_CHECKING);
      else
        _line2.print(TEXT_REPLACING_WATER);
      break;
    case MODE_MANUAL_CLEANING:
      _line1.print(TEXT_MANUAL_CLEANING);
      break;
    case MODE_TURNED_OFF:
      _line1.print(TEXT_TURN_OFF);
      break;
    default:
      showPage();
      break;
  }

  // alarms replace the 2nd line
  const Alarm alarm = getAlarm();
  if (alarm != ALARM_NONE && _mode != MODE_PWC) {
    _line2.clear();
    switch (alarm) {
      case ALARM_PWC_FAILED:
        _line2.print(TEXT_ALARM_PWC_FAILED);
        break;
      case ALARM_PUMP_TIMEOUT:
        _line2.print(TEXT_ALARM_PUMP_TIMEOUT);
        break;
      case ALARM_LOW_WATER_LEVEL:
        _line2.print(TEXT_ALARM_LOW_WATER_LEVEL);
        break;
      case ALARM_TEMPERATURE_SENSOR:
        _line2.print(TEXT_ALARM_TEMPERATURE_SENSOR);
        break;
      case ALARM_HIGH_TEMPERATURE:
      case ALARM_LOW_TEMPERATURE:
        _line2.print(alarm == ALARM_HIGH_TEMPERATURE ? TEXT_ALARM_HIGH_TEMPERATURE : TEXT_ALARM_LOW_TEMPERATURE);
        _line2.print(_waterTemperature.value);
        _line2.print('C');
        break;
      default:
        _line2.print(alarm == ALARM_LOW_PH ? TEXT_ALARM_LOW_PH : TEXT_ALARM_HIGH_PH);
        _line2.print(_waterPh.average);
        break;
    }
  }

  #if (DEBUG_MODE == true)
    Serial.print('[');
    Serial.print(_line1.text);
    Serial.print(F("] ["));
    Serial.print(_line2.text);
    Serial.println(']');
  #endif

  // fills with spaces: does not need to clear the display (no blinking)
  while (_line1.length < 16)
    _line1.print(' ');
  while (_line2.length < 16)
    _line2.print(' ');
  #if (USE_LCD_DISPLAY == true)
    _lcd.setCursor(0, 0);
    _lcd.print(_line1.text);
    _lcd.setCursor(0, 1);
    _lcd.print(_line2.text);
  #endif
}

void showPage() {
  //
  // rotating messages
  //
  switch (_page) {
    case PAGE_WATER_TEMPERATURE_MIN:
    case PAGE_WATER_TEMPERATURE_MAX:
    case PAGE_WATER_TEMPERATURE_AVG:
      _line1.print(TEXT_WATER_TEMPERATURE);
      _line1.print(_waterTemperature.value);
      _line1.print('C');
      if (_page == PAGE_WATER_TEMPERATURE_MIN) {
        _line2.print(TEXT_MIN);
        _line2.print(_waterTemperature.min);
      } else if (_page == PAGE_WATER_TEMPERATURE_MAX) {
        _line2.print(TEXT_MAX);
        _line2.print(_waterTemperature.max);
      } else {
        _line2.print(TEXT_AVG);
        _line2.print(_waterTemperature.average);
      }
      _line2.print('C');
      break;

    case PAGE_WATER_PH:
      _line1.print(TEXT_WATER_PH);
      _line1.print(_waterPh.value);
      _line2.print(TEXT_AVG);
      _line2.print(_waterPh.average);
      break;

    case PAGE_AIR_TEMPERATURE:
      _line1.print(TEXT_AIR_TEMPERATURE);
      _line1.print(_airTemperature.value, 1);
      _line1.print('C');
      _line2.print(TEXT_AIR_HUMIDITY);
      _line2.print(_airHumidity.value, 1);
      _line2.print('%');
      break;

    case PAGE_AIR_PRESSURE:
      _line1.print(TEXT_AIR_PRESSURE);
      _line1.print(_airPressure.value, 0);
      _line1.print(F(" hPa"));
      _line2.print(TEXT_ALTITUDE);
      _line2.print(_airAltitude.average, 0);
      _line2.print('m');
      break;

    case PAGE_WEATHER_FORECAST:
      _line1.print(TEXT_LOCAL_FORECAST);
      _line2.print(weatherName(getForecast()));
      break;

    case PAGE_FLAGS:
      _line1.print(TEXT_LIGHTS);
      if (_overrides[RELAY_LIGHTS] == OVERRIDE_NONE)
        _line1.print(TEXT_TIMER);
      else
        _line1.print(_overrides[RELAY_LIGHTS] == OVERRIDE_ON ? TEXT_ON : TEXT_OFF);
      _line2.print(TEXT_FEED);
      _line2.print(_timersEnabled && _feedingTimersEnabled ? TEXT_TIMER : TEXT_OFF);
      break;

    default:
      if (!_clockValid) {
        _line1.print(TEXT_CLOCK_NOT_FOUND);
        break;
      }
      char text[17];
      snprintf_P(text, sizeof(text), PSTR("%02u/%02u/%04u %02u:%02u"), (unsigned int)_now.day(), (unsigned int)_now.month(),
        (unsigned int)_now.year(), (unsigned int)_now.hour(), (unsigned int)_now.minute());
      _line1.print(text);
      if (_now.hour() >= 6 && _now.hour() < 12)
        _line2.print(TEXT_GOOD_MORNING);
      else if (_now.hour() >= 12 && _now.hour() < 18)
        _line2.print(TEXT_GOOD_AFTERNOON);
      else
        _line2.print(TEXT_GOOD_NIGHT);
      break;
  }
}

//--------------------------------------------------------------------------------------------------
//
// clock & timers
//
//--------------------------------------------------------------------------------------------------

void setupClock() {
  //
  // initialize real time clock (RTC). Without it the timers are suspended, but everything else keeps working
  //
  #if (USE_RTC_CLOCK == true)
    if (!_clock.begin()) {
      #if (DEBUG_MODE == true)
        Serial.println(F("ERROR: clock RTC DS3231 not found!"));
      #endif
      return;
    }
    if (_clock.lostPower() || DEBUG_RTC_ROUTINE)
      // sets sketch compilation date and time (until next home assistant synchronization)
      _clock.adjust(DateTime(F(__DATE__), F(__TIME__)));
    _clockFound = true;
    readClock();
  #endif
}

void readClock() {
  #if (USE_RTC_CLOCK == true)
    if (!_clockFound)
      return;
    const DateTime now = _clock.now();
    if (now.isValid()) {
      _now = now;
      _clockValid = true;
      _clockFailures = 0;
    }
    else if (_clockFailures < CLOCK_MAX_FAILURES)
      // keeps last value until next reading
      _clockFailures++;
    else
      // timers are suspended until the clock is back
      _clockValid = false;
  #endif
}

bool isTimeInWindow(unsigned int now, unsigned int on, unsigned int off) {
  //
  // checks if "now" is inside of the window [on, off) - all values in minutes of the day
  //
  //   - same day window, e.g., 07:00 to 10:00
  //   - next day window, e.g., 20:00 to 05:00
  //
  if (on < off)
    return now >= on && now < off;
  return now >= on || now < off;
}

bool isValidTimer(const timer& t) {
  //
  // feeding timers ignores the turn off time
  //
  if (!t.active || t.relayIndex >= RELAY_SIZE)
    return false;
  return (ENABLE_FEEDING && t.relayIndex == RELAY_FEEDER) || t.turnOnHour != t.turnOffHour || t.turnOnMinute != t.turnOffMinute;
}

void runTimers() {
  //
  // checks which relays should be on. A relay with several timers is on if ANY of them is on
  //
  _hasTimer = 0x00;
  _timerOn = 0x00;
  if (!_timersEnabled || !_clockValid)
    return;

  const unsigned int now = _now.hour() * 60U + _now.minute();
  for (unsigned int i = 0; i < MAX_NUMBER_OF_TIMERS; i++) {
    const timer& t = _timers[i];
    if (!t.enabled || !isValidTimer(t))
      continue;
    if (t.relayIndex == RELAY_LIGHTS && !ENABLE_LIGHTS_TIMER)
      continue;
    if (t.relayIndex == RELAY_FILTER_UV && !ENABLE_UV_FILTER_TIMER)
      continue;

    const unsigned int on = t.turnOnHour * 60U + t.turnOnMinute;
    if (ENABLE_FEEDING && t.relayIndex == RELAY_FEEDER) {
      const uint32_t minute = _now.unixtime() / 60;
      if (ENABLE_FEEDING_TIMER && _feedingTimersEnabled && _mode == MODE_RUNNING && now == on && minute != _lastFeedMinute) {
        _lastFeedMinute = minute;
        feed();
      }
      continue;
    }

    bitSet(_hasTimer, t.relayIndex);
    if (isTimeInWindow(now, on, t.turnOffHour * 60U + t.turnOffMinute))
      bitSet(_timerOn, t.relayIndex);
  }
}

void cleanTimers() {
  memset(_timers, 0, sizeof(_timers));
}

bool setTimerEnabled(unsigned int index, bool enabled) {
  if (index >= MAX_NUMBER_OF_TIMERS || !_timers[index].active)
    return false;
  _timers[index].enabled = enabled;
  saveTimers();
  return true;
}

bool deleteTimer(unsigned int index) {
  //
  // frees the timer position: ids of the others timers do not change
  //
  if (index >= MAX_NUMBER_OF_TIMERS || !_timers[index].active)
    return false;
  _timers[index].active = false;
  _timers[index].enabled = false;
  saveTimers();
  return true;
}

bool addTimer(byte relay, unsigned int hourOn, unsigned int minuteOn, unsigned int hourOff, unsigned int minuteOff) {
  //
  // adds a new timer on first free position
  //
  if (hourOn > 23 || hourOff > 23 || minuteOn > 59 || minuteOff > 59)
    return false;
  const timer t = {true, true, relay, (byte)hourOn, (byte)minuteOn, (byte)hourOff, (byte)minuteOff};
  if (!isValidTimer(t))
    return false;

  for (unsigned int i = 0; i < MAX_NUMBER_OF_TIMERS; i++) {
    if (!_timers[i].active) {
      _timers[i] = t;
      saveTimers();
      return true;
    }
  }
  // no free space
  return false;
}

bool updateTimer(unsigned int index, unsigned int hourOn, unsigned int minuteOn, unsigned int hourOff, unsigned int minuteOff) {
  if (index >= MAX_NUMBER_OF_TIMERS || hourOn > 23 || hourOff > 23 || minuteOn > 59 || minuteOff > 59)
    return false;
  // relay does not change
  timer t = _timers[index];
  t.enabled = true;
  t.turnOnHour = hourOn;
  t.turnOnMinute = minuteOn;
  t.turnOffHour = hourOff;
  t.turnOffMinute = minuteOff;
  if (!isValidTimer(t))
    return false;
  _timers[index] = t;
  saveTimers();
  return true;
}

//--------------------------------------------------------------------------------------------------
//
// configurations (EEPROM)
//
//--------------------------------------------------------------------------------------------------

void loadConfigurations() {
  //
  // loads configurations from EEPROM (or default values)
  //
  loadDefaultConfigurations();

  #if (USE_EEPROM == true)
    if (EEPROM.read(EEPROM_START_ADDRESS) != EEPROM_START_CHECK) {
      // first execution
      saveConfigurations();
      return;
    }

    const byte flags = EEPROM.read(EEPROM_FLAGS_ADDRESS);
    _timersEnabled = USE_STANDALONE_TIMERS && bitRead(flags, EEPROM_FLAG_TIMERS_ENABLED_BIT);
    _feedingTimersEnabled = bitRead(flags, EEPROM_FLAG_FEEDER_TIMERS_ENABLED_BIT);

    float bounds[4];
    EEPROM.get(EEPROM_ALARM_BOUNDS_ADDRESS, bounds);
    if (bounds[0] > bounds[1] && bounds[2] > bounds[3] && bounds[0] <= TEMP_MAX && bounds[1] >= TEMP_MIN && bounds[2] <= PH_MAX && bounds[3] >= PH_MIN) {
      // otherwise, corrupted data (also NaN): keeps the default values
      _temperatureMax = bounds[0];
      _temperatureMin = bounds[1];
      _phMax = bounds[2];
      _phMin = bounds[3];
    }

    const byte turns = EEPROM.read(EEPROM_FEEDER_TURNS_ADDRESS);
    if (turns >= 1 && turns <= FEEDER_TURNS_MAX)
      _feederTurns = turns;

    if (!loadTimers())
      loadDefaultTimers();
  #endif
}

void saveConfigurations() {
  //
  // saves configurations on EEPROM (only changed bytes are written)
  //
  #if (USE_EEPROM == true)
    byte flags = 0x00;
    bitWrite(flags, EEPROM_FLAG_TIMERS_ENABLED_BIT, _timersEnabled);
    bitWrite(flags, EEPROM_FLAG_FEEDER_TIMERS_ENABLED_BIT, _feedingTimersEnabled);
    EEPROM.update(EEPROM_FLAGS_ADDRESS, flags);

    const float bounds[4] = {_temperatureMax, _temperatureMin, _phMax, _phMin};
    EEPROM.put(EEPROM_ALARM_BOUNDS_ADDRESS, bounds);
    EEPROM.update(EEPROM_FEEDER_TURNS_ADDRESS, _feederTurns);
    saveBlockedPumps();
    saveTimers();
    // must be the last one: a power loss while saving should not validate garbage
    EEPROM.update(EEPROM_START_ADDRESS, EEPROM_START_CHECK);
  #endif
}

void saveBlockedPumps() {
  //
  // one bit for each relay (only writes on changes)
  //
  #if (USE_EEPROM == true)
    byte blocked = 0x00;
    for (byte i = 0; i < RELAY_SIZE; i++)
      bitWrite(blocked, i, _pumpBlocked[i]);
    EEPROM.update(EEPROM_BLOCKED_PUMPS_ADDRESS, blocked);
  #endif
}

void loadBlockedPumps() {
  #if (USE_EEPROM == true)
    const byte blocked = EEPROM.read(EEPROM_BLOCKED_PUMPS_ADDRESS);
    for (byte i = 0; i < RELAY_SIZE; i++)
      _pumpBlocked[i] = bitRead(blocked, i);
  #endif
}

bool loadTimers() {
  //
  // loads timers from EEPROM, returns false for corrupted data
  //
  #if (USE_EEPROM == true)
    unsigned int address = EEPROM_TIMERS_ADDRESS;
    const byte size = EEPROM.read(address++);
    if (size > MAX_NUMBER_OF_TIMERS)
      return false;

    cleanTimers();
    for (byte i = 0; i < size; i++) {
      // relay "bit 7" is the "enabled" state
      const byte relay = EEPROM.read(address++);
      timer& t = _timers[i];
      t.enabled = bitRead(relay, 7);
      t.relayIndex = relay & 0x7F;
      t.turnOnHour = EEPROM.read(address++);
      t.turnOnMinute = EEPROM.read(address++);
      t.turnOffHour = EEPROM.read(address++);
      t.turnOffMinute = EEPROM.read(address++);
      // free positions are saved with an invalid relay
      t.active = (t.relayIndex < RELAY_SIZE && t.turnOnHour < 24 && t.turnOffHour < 24 && t.turnOnMinute < 60 && t.turnOffMinute < 60);
    }
  #endif
  return true;
}

void saveTimers() {
  //
  // saves timers on EEPROM. Free positions are also saved, in order to keep the timers ids after a restart
  //
  #if (USE_EEPROM == true)
    byte size = 0;
    for (unsigned int i = 0; i < MAX_NUMBER_OF_TIMERS; i++)
      if (_timers[i].active)
        size = i + 1;

    unsigned int address = EEPROM_TIMERS_ADDRESS;
    EEPROM.update(address++, size);
    for (byte i = 0; i < size; i++) {
      const timer& t = _timers[i];
      byte relay = (t.active ? t.relayIndex : 0x7F);
      bitWrite(relay, 7, t.enabled);
      EEPROM.update(address++, relay);
      EEPROM.update(address++, t.turnOnHour);
      EEPROM.update(address++, t.turnOnMinute);
      EEPROM.update(address++, t.turnOffHour);
      EEPROM.update(address++, t.turnOffMinute);
    }
  #endif
}

void loadDefaultConfigurations() {
  _timersEnabled = USE_STANDALONE_TIMERS;
  _feedingTimersEnabled = ENABLE_FEEDING_TIMER;
  _temperatureMax = DEFAULT_ALARM_BOUND_TEMP_MAX;
  _temperatureMin = DEFAULT_ALARM_BOUND_TEMP_MIN;
  _phMax = DEFAULT_ALARM_BOUND_PH_MAX;
  _phMin = DEFAULT_ALARM_BOUND_PH_MIN;
  _feederTurns = FEEDER_TURNS;
  loadDefaultTimers();
}

void loadDefaultTimers() {
  cleanTimers();
  _timers[0] = {true, true, RELAY_LIGHTS, DEFAULT_TIMER_LIGHT_ON, 0, DEFAULT_TIMER_LIGHT_OFF, 0};
  _timers[1] = {true, true, RELAY_FILTER_UV, DEFAULT_TIMER_UV_ON, 0, DEFAULT_TIMER_UV_OFF, 0};
  #if (ENABLE_FEEDING == true)
    _timers[2] = {true, true, RELAY_FEEDER, DEFAULT_TIMER_FEED_1, 0, 0, 0};
    _timers[3] = {true, true, RELAY_FEEDER, DEFAULT_TIMER_FEED_2, 0, 0, 0};
    _timers[4] = {true, true, RELAY_FEEDER, DEFAULT_TIMER_FEED_3, 0, 0, 0};
  #endif
}

//--------------------------------------------------------------------------------------------------
//
// home assistant
//
//--------------------------------------------------------------------------------------------------
#if (USE_HOME_ASSISTANT == true)

  #if (USE_WIFI_MODULE == false)
  //
  // LAN: entities and MQTT connection
  //
  #define NUMBER_STEP 0.1
  #define MQTT_ENTITIES 32                         // maximum number of home assistant entities (30 in use)

  byte _mac[] = {0xF0, 0x24, 0xAF, 0xE6, 0x32, 0xA4};
  EthernetClient client;
  HADevice device(_mac, sizeof(_mac));
  HAMqtt mqtt(client, device, MQTT_ENTITIES);
  bool _networkReady = false;
  Task _networkTask = {NETWORK_RETRY_TIME, 0, false};
  Task _availabilityTask = {MQTT_AVAILABILITY_TIME, 0, false};
  Task _publishTask = {CLOCK_TIME, 0, false};
  bool _publishTexts = true;                       // text sensors must be (re)published after each connection
  char _command[64] = "";                          // last command received on MQTT_COMMAND_TOPIC (waiting for execution)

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

  void setupSensor(HASensor& entity, const char* name, const char* deviceClass, const char* unit) {
    entity.setName(name);
    if (deviceClass)
      entity.setDeviceClass(deviceClass);
    if (unit)
      entity.setUnitOfMeasurement(unit);
  }

  void setupHomeAssistant() {
    //
    // MQTT initialization
    //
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
    device.setAvailability(true);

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
  }

  bool connectNetwork() {
    //
    // starts the ethernet module and gets an ip address (DHCP)
    //
    Ethernet.init(ETHERNETMODULE_PIN_CS);
    #if (USE_ETHERNET_ENC28J60 == true)
      if (Ethernet.hardwareStatus() == EthernetNoHardware)
        // [IMPORTANT] the library waits forever for a missing ENC28J60 module!
        return false;
    #endif
    if (Ethernet.begin(_mac, NETWORK_DHCP_TIMEOUT, NETWORK_CONNECT_TIMEOUT) == 0)
      return false;

    client.setConnectionTimeout(NETWORK_CONNECT_TIMEOUT);
    mqtt.begin(MQTT_BROKER_ADDRESS, MQTT_BROKER_PORT, MQTT_USERNAME, MQTT_PASSWORD);
    #if (DEBUG_MODE == true)
      Serial.print(F("ethernet connected: "));
      Serial.println(Ethernet.localIP());
    #endif
    return true;
  }

  void handleNetwork() {
    //
    // keeps ethernet and MQTT connections alive
    //
    // connecting is the only slow operation (up to some seconds): it is delayed while a pump that may flood
    // the house is running
    //
    const bool canWait = !_relayOn[RELAY_DRAIN] && !_relayOn[RELAY_REPOSITION];

    if (!_networkReady) {
      if (!canWait || !_networkTask.due())
        return;
      _networkReady = connectNetwork();
      if (!_networkReady)
        return;
      // connects to the broker right now
      _networkTask.started = false;
    }

    // renewing the ip address also may take some seconds
    if (canWait && Ethernet.maintain() == DHCP_REBIND_FAILED) {
      // DHCP server is off: starts again later, instead of trying (and waiting) on every loop
      _networkReady = false;
      _networkTask.started = true;
      _networkTask.last = millis();
      return;
    }
    if (!mqtt.isConnected() && (!canWait || !_networkTask.due()))
      return;
    mqtt.loop();

    if (_command[0] != '\0') {
      // commands are executed here (and not on MQTT callback): publishing inside of the callback overwrites
      // the message that is being processed
      const bool success = executeMqttCommand(_command);
      #if (DEBUG_MODE == true)
        Serial.print(F("mqtt command: "));
        Serial.println(success ? F("ok") : F("invalid"));
      #else
        (void)success;
      #endif
      _command[0] = '\0';
    }

    if (mqtt.isConnected() && _publishTask.due()) {
      if (_availabilityTask.due())
        device.setAvailability(true);
      publishStates();
    }
  }

  void onConnected() {
    //
    // connection to MQTT broker is established
    //
    mqtt.subscribe(MQTT_COMMAND_TOPIC);
    mqtt.subscribe(MQTT_TIME_SYNC_TOPIC);
    _publishTexts = true;
  }

  void onMessage(const char* topic, const uint8_t* payload, uint16_t length) {
    //
    // device receives an MQTT message (remark: payload is not a null-terminated string)
    //
    const bool isCommand = (strcmp(topic, MQTT_COMMAND_TOPIC) == 0);
    if (!isCommand && strcmp(topic, MQTT_TIME_SYNC_TOPIC) != 0)
      return;

    char message[sizeof(_command)];
    if (length >= sizeof(message))
      return;
    memcpy(message, payload, length);
    message[length] = '\0';

    if (isCommand)
      strcpy(_command, message);
    else
      synchronizeTime(message);
  }

  void onLightStateCommand(bool state, HALight* sender) {
    (void)sender;
    setOverride(RELAY_LIGHTS, state);
  }

  void onSwitchCommand(bool state, HASwitch* sender) {
    //
    // MQTT switches handler: new states are reported by "publishStates"
    //
    if (sender == &chkFilterSwitch)
      setOverride(RELAY_FILTER_UV, state);
    else if (sender == &chkHeaterSwitch)
      setOverride(RELAY_HEATER, state);
    else if (sender == &chkCoolerSwitch)
      setOverride(RELAY_COOLER, state);
    else if (sender == &chkSumpSwitch)
      setOverride(RELAY_SUMP, state);
    else if (sender == &chkDrainSwitch)
      setOverride(RELAY_DRAIN, state);
    else if (sender == &chkRepositionSwitch)
      setOverride(RELAY_REPOSITION, state);
    else if (sender == &chkTimersSwitch) {
      _timersEnabled = USE_STANDALONE_TIMERS && state;
      saveConfigurations();
    }
    else if (sender == &chkFeederTimersSwitch) {
      _feedingTimersEnabled = state;
      saveConfigurations();
    }
  }

  void onButtonCommand(HAButton* sender) {
    if (sender == &btnTurnOff)
      setMode(MODE_TURNED_OFF);
    else if (sender == &btnRestart)
      restart();
    else if (sender == &btnManualCleaning)
      setMode(MODE_MANUAL_CLEANING);
    else if (sender == &btnStartPWC)
      startPwc();
    else if (sender == &btnFeed)
      feed();
    else if (sender == &btnSave)
      saveConfigurations();
  }

  void onNumberChange(HANumeric value, HANumber* sender) {
    //
    // MQTT numeric reference values handler (use "save" button to keep it after a restart)
    //
    if (!value.isSet())
      return;
    if (sender == &lblTemperatureMax)
      changeSetting(SETTING_TEMP_MAX, value.toFloat());
    else if (sender == &lblTemperatureMin)
      changeSetting(SETTING_TEMP_MIN, value.toFloat());
    else if (sender == &lblPhMax)
      changeSetting(SETTING_PH_MAX, value.toFloat());
    else if (sender == &lblPhMin)
      changeSetting(SETTING_PH_MIN, value.toFloat());
    else if (sender == &lblFeederTurns)
      changeSetting(SETTING_FEEDER_TURNS, value.toFloat());
  }

  #endif

  const char* stateText() {
    switch (_mode) {
      case MODE_PWC: return "pwc";
      case MODE_MANUAL_CLEANING: return "manual";
      case MODE_TURNED_OFF: return "off";
      default: return "running";
    }
  }

  const char* alarmText(Alarm alarm) {
    switch (alarm) {
      case ALARM_PWC_FAILED: return "pwc failed";
      case ALARM_PUMP_TIMEOUT: return "pump timeout";
      case ALARM_LOW_WATER_LEVEL: return "low water level";
      case ALARM_TEMPERATURE_SENSOR: return "temperature sensor failure";
      case ALARM_HIGH_TEMPERATURE: return "high temperature";
      case ALARM_LOW_TEMPERATURE: return "low temperature";
      case ALARM_LOW_PH: return "low pH";
      case ALARM_HIGH_PH: return "high pH";
      default: return "ok";
    }
  }

  const char* forecastText(Weather weather) {
    switch (weather) {
      case WEATHER_GOOD: return "good";
      case WEATHER_DRY: return "dry";
      case WEATHER_NO_CHANGES: return "no changes";
      case WEATHER_LIGHT_RAIN: return "light rain";
      case WEATHER_RAINING: return "rain";
      case WEATHER_HEAVY_RAIN: return "heavy rain";
      case WEATHER_THUNDERSTORM: return "thunderstorm";
      default: return "unknown";
    }
  }

  #if (USE_WIFI_MODULE == false)
  void publishStates() {
    //
    // publishes the entities states (the library skips the ones that did not change)
    //
    if (_waterTemperature.valid)
      sensorWaterTemp.setValue(_waterTemperature.average);
    if (_waterPh.valid)
      sensorWaterPh.setValue(_waterPh.average);
    if (_airTemperature.valid)
      sensorAirTemp.setValue(_airTemperature.average);
    if (_airHumidity.valid)
      sensorAirHumidity.setValue(_airHumidity.average);
    if (_airPressure.valid)
      sensorAirPressure.setValue(_airPressure.average);
    sensorDrainLevel.setState(_drainLevel.low);
    sensorSumpLevel.setState(_sumpLevel.low);

    chkLightSwitch.setState(_relayOn[RELAY_LIGHTS]);
    chkFilterSwitch.setState(_relayOn[RELAY_FILTER_UV]);
    chkHeaterSwitch.setState(_relayOn[RELAY_HEATER]);
    chkCoolerSwitch.setState(_relayOn[RELAY_COOLER]);
    chkSumpSwitch.setState(_relayOn[RELAY_SUMP]);
    chkDrainSwitch.setState(_relayOn[RELAY_DRAIN]);
    chkRepositionSwitch.setState(_relayOn[RELAY_REPOSITION]);
    chkTimersSwitch.setState(_timersEnabled);
    chkFeederTimersSwitch.setState(_feedingTimersEnabled);

    lblTemperatureMax.setState(_temperatureMax);
    lblTemperatureMin.setState(_temperatureMin);
    lblPhMax.setState(_phMax);
    lblPhMin.setState(_phMin);
    lblFeederTurns.setState(_feederTurns);

    // text sensors: the library always publishes it, so checks changes here
    static Mode lastMode = MODE_RUNNING;
    static Alarm lastAlarm = ALARM_NONE;
    static Weather lastForecast = WEATHER_NO_FORECAST;
    const Alarm alarm = getAlarm();
    const Weather forecast = getForecast();
    if (_publishTexts || lastMode != _mode)
      sensorState.setValue(stateText());
    if (_publishTexts || lastAlarm != alarm)
      sensorAlarm.setValue(alarmText(alarm));
    if (_publishTexts || lastForecast != forecast)
      sensorWeatherForecast.setValue(forecastText(forecast));
    lastMode = _mode;
    lastAlarm = alarm;
    lastForecast = forecast;
    _publishTexts = false;
  }
  #endif

  //
  // states (json)
  //
  // The message may be larger than the available memory: it is written twice, first in order to get the size and
  // then directly to the MQTT client or to the wi-fi module (nothing is stored)
  //
  class CountingPrint : public Print {
    public:
      uint16_t size = 0;
      size_t write(uint8_t) override {
        size++;
        return 1;
      }
  };

  #if (USE_WIFI_MODULE == false)
  class MqttPrint : public Print {
    public:
      size_t write(uint8_t c) override {
        _buffer[_length++] = c;
        if (_length == sizeof(_buffer))
          send();
        return 1;
      }
      void send() {
        if (_length > 0)
          mqtt.writePayload(_buffer, _length);
        _length = 0;
      }
    private:
      uint8_t _buffer[64];
      byte _length = 0;
  };
  #endif

  const __FlashStringHelper* onOff(bool value) {
    return (value ? F("on") : F("off"));
  }

  void writeNumber(Print& out, const __FlashStringHelper* name, const __FlashStringHelper* suffix, float value, bool valid) {
    out.print('"');
    out.print(name);
    out.print(suffix);
    out.print(F("\": "));
    if (valid)
      out.print(value, 1);
    else
      out.print(F("null"));
    out.print(F(", "));
  }

  void writeMeasure(Print& out, const __FlashStringHelper* name, const measure& m) {
    writeNumber(out, name, F(""), m.value, m.valid);
    writeNumber(out, name, F("_max"), m.max, m.measured);
    writeNumber(out, name, F("_min"), m.min, m.measured);
    writeNumber(out, name, F("_avg"), m.average, m.measured);
  }

  void writeStates(Print& out) {
    out.print(F("{\"state\": \""));
    out.print(stateText());
    out.print(F("\", \"alarm\": \""));
    out.print(alarmText(getAlarm()));
    out.print(F("\", \"timers_enabled\": \""));
    out.print(onOff(_timersEnabled));
    out.print(F("\", \"feeding_timers_enabled\": \""));
    out.print(onOff(_feedingTimersEnabled));
    out.print(F("\", \"feeder_turns\": "));
    out.print(_feederTurns);
    out.print(F(", "));

    writeMeasure(out, F("temp"), _waterTemperature);
    writeMeasure(out, F("ph"), _waterPh);
    writeMeasure(out, F("air_temp"), _airTemperature);
    writeMeasure(out, F("humidity"), _airHumidity);
    writeMeasure(out, F("pressure"), _airPressure);
    writeMeasure(out, F("altitude"), _airAltitude);
    writeMeasure(out, F("sealevel_pressure"), _airSealevelPressure);

    out.print(F("\"relays\": {"));
    for (byte i = 0; i < RELAY_SIZE; i++) {
      if (i > 0)
        out.print(F(", "));
      out.print('"');
      out.print(relayName(i));
      out.print(F("\": \""));
      out.print(onOff(_relayOn[i]));
      out.print('"');
    }

    out.print(F("}, \"timers\": {"));
    bool first = true;
    for (unsigned int i = 0; i < MAX_NUMBER_OF_TIMERS; i++) {
      const timer& t = _timers[i];
      if (!t.active)
        continue;
      char text[40];
      if (!first)
        out.print(F(", "));
      first = false;
      snprintf_P(text, sizeof(text), PSTR("\"timer_%02u\": {\"id\": %u, "), i, i);
      out.print(text);
      out.print(F("\"enabled\": \""));
      out.print(onOff(t.enabled));
      out.print(F("\", \"relay\": \""));
      out.print(relayName(t.relayIndex));
      snprintf_P(text, sizeof(text), PSTR("\", \"turn on\": \"%02u:%02u:00\", "), t.turnOnHour, t.turnOnMinute);
      out.print(text);
      snprintf_P(text, sizeof(text), PSTR("\"turn off\": \"%02u:%02u:00\"}"), t.turnOffHour, t.turnOffMinute);
      out.print(text);
    }
    out.print(F("}}"));
  }

  #if (USE_WIFI_MODULE == false)
  void sendStatesMessage() {
    //
    // pubishes states on MQTT topic
    //
    CountingPrint counter;
    writeStates(counter);
    if (!mqtt.beginPublish(MQTT_STATES_TOPIC, counter.size))
      return;
    MqttPrint out;
    writeStates(out);
    out.send();
    mqtt.endPublish();
  }
  #endif

  bool synchronizeTime(const char* message) {
    //
    // synchronizes RTC data & time with home assistant
    //
    // message format: "dd MM yyyy hh mm ss"
    //
    #if (USE_RTC_CLOCK == true)
      unsigned int day, month, year, hour, minute, second;
      if (!_clockFound || sscanf_P(message, PSTR("%u %u %u %u %u %u"), &day, &month, &year, &hour, &minute, &second) != 6)
        return false;
      if (year < 2024 || year > 2099)
        return false;
      const DateTime time(year, month, day, hour, minute, second);
      if (!time.isValid())
        return false;

      readClock();
      const long difference = (long)(time.unixtime() - _now.unixtime());
      if (difference > 5 || difference < -5) {
        _clock.adjust(time);
        readClock();
      }
      return true;
    #else
      return false;
    #endif
  }

  bool changeSetting(Setting setting, float value) {
    //
    // changes an alarm bound or the feeder turns (send "save" to keep it after a restart), returns false for
    // refused values
    //
    const bool validTemperature = (value >= TEMP_MIN && value <= TEMP_MAX);
    const bool validPh = (value >= PH_MIN && value <= PH_MAX);
    if (setting == SETTING_TEMP_MAX && validTemperature && value > _temperatureMin)
      _temperatureMax = value;
    else if (setting == SETTING_TEMP_MIN && validTemperature && value < _temperatureMax)
      _temperatureMin = value;
    else if (setting == SETTING_PH_MAX && validPh && value > _phMin)
      _phMax = value;
    else if (setting == SETTING_PH_MIN && validPh && value < _phMax)
      _phMin = value;
    else if (setting == SETTING_FEEDER_TURNS && value >= 1 && value <= FEEDER_TURNS_MAX)
      _feederTurns = (byte)value;
    else
      return false;
    return true;
  }

  bool executeMqttCommand(char* command) {
    //
    // executes a text command (case insensitive), returns false for invalid commands
    //
    // MQTT topic: aquarioino/cmd (see docs)
    //
    strlwr(command);

    // simple commands
    if (strcmp_P(command, PSTR("restart")) == 0) {
      restart();
      return true;
    }
    if (strcmp_P(command, PSTR("off")) == 0) {
      setMode(MODE_TURNED_OFF);
      return true;
    }
    if (strcmp_P(command, PSTR("pwc")) == 0) {
      startPwc();
      return true;
    }
    if (strcmp_P(command, PSTR("manual")) == 0) {
      setMode(MODE_MANUAL_CLEANING);
      return true;
    }
    if (strcmp_P(command, PSTR("feed")) == 0) {
      feed();
      return true;
    }
    if (strcmp_P(command, PSTR("save")) == 0) {
      saveConfigurations();
      return true;
    }
    if (strcmp_P(command, PSTR("states")) == 0) {
      sendStatesMessage();
      return true;
    }
    const bool relaysOn = (strcmp_P(command, PSTR("relays on")) == 0);
    if (relaysOn || strcmp_P(command, PSTR("relays off")) == 0) {
      for (byte i = 0; i < RELAY_SIZE; i++)
        if (!ENABLE_FEEDING || i != RELAY_FEEDER)
          setOverride(i, relaysOn);
      return true;
    }
    const bool enableTimers = (strcmp_P(command, PSTR("enable timers")) == 0);
    if (enableTimers || strcmp_P(command, PSTR("disable timers")) == 0) {
      _timersEnabled = USE_STANDALONE_TIMERS && enableTimers;
      saveConfigurations();
      return true;
    }
    const bool enableFeeder = (strcmp_P(command, PSTR("enable feeder")) == 0);
    if (enableFeeder || strcmp_P(command, PSTR("disable feeder")) == 0) {
      _feedingTimersEnabled = enableFeeder;
      saveConfigurations();
      return true;
    }
    if (strcmp_P(command, PSTR("delete all timers")) == 0) {
      cleanTimers();
      _timersEnabled = false;
      saveConfigurations();
      return true;
    }
    if (strcmp_P(command, PSTR("default timers")) == 0) {
      loadDefaultTimers();
      _timersEnabled = USE_STANDALONE_TIMERS;
      saveConfigurations();
      return true;
    }

    // commands with parameters: "[command]: [parameters]"
    char* parameters = strstr_P(command, PSTR(": "));
    if (parameters == NULL)
      return false;
    *parameters = '\0';
    parameters += 2;

    const bool turnOn = (strcmp_P(command, PSTR("turn on")) == 0);
    if (turnOn || strcmp_P(command, PSTR("turn off")) == 0) {
      // turn on: [relay]
      const byte relay = relayByName(parameters);
      setOverride(relay, turnOn);
      return relay < RELAY_SIZE;
    }

    if (strcmp_P(command, PSTR("time")) == 0)
      // time: [dd] [MM] [yyyy] [hh] [mm] [ss]
      return synchronizeTime(parameters);

    if (strncmp_P(command, PSTR("set "), 4) == 0) {
      // set [name]: [value]
      char* end;
      const float value = strtod(parameters, &end);
      if (end == parameters || *end != '\0')
        return false;
      const char* name = command + 4;
      if (strcmp_P(name, PSTR("temp max")) == 0)
        return changeSetting(SETTING_TEMP_MAX, value);
      if (strcmp_P(name, PSTR("temp min")) == 0)
        return changeSetting(SETTING_TEMP_MIN, value);
      if (strcmp_P(name, PSTR("ph max")) == 0)
        return changeSetting(SETTING_PH_MAX, value);
      if (strcmp_P(name, PSTR("ph min")) == 0)
        return changeSetting(SETTING_PH_MIN, value);
      if (strcmp_P(name, PSTR("feeder turns")) == 0)
        return changeSetting(SETTING_FEEDER_TURNS, value);
      return false;
    }

    unsigned int id, hourOn, minuteOn, hourOff, minuteOff;
    if (strcmp_P(command, PSTR("add timer")) == 0) {
      // add timer: [hh] [mm] [hh] [mm] [relay]
      char name[8];
      if (sscanf_P(parameters, PSTR("%u %u %u %u %7s"), &hourOn, &minuteOn, &hourOff, &minuteOff, name) != 5)
        return false;
      return addTimer(relayByName(name), hourOn, minuteOn, hourOff, minuteOff);
    }
    if (strcmp_P(command, PSTR("update timer")) == 0) {
      // update timer: [id] [hh] [mm] [hh] [mm]
      if (sscanf_P(parameters, PSTR("%u %u %u %u %u"), &id, &hourOn, &minuteOn, &hourOff, &minuteOff) != 5)
        return false;
      return updateTimer(id, hourOn, minuteOn, hourOff, minuteOff);
    }

    // [enable/disable/delete] timer: [id]
    if (sscanf_P(parameters, PSTR("%u"), &id) != 1)
      return false;
    if (strcmp_P(command, PSTR("enable timer")) == 0)
      return setTimerEnabled(id, true);
    if (strcmp_P(command, PSTR("disable timer")) == 0)
      return setTimerEnabled(id, false);
    if (strcmp_P(command, PSTR("delete timer")) == 0)
      return deleteTimer(id);
    return false;
  }

  #if (USE_WIFI_MODULE == true)
    //
    // wi-fi module (ESP32, see "aquarioino_wifi.ino" and the docs)
    //
    // text lines: "[content]*[checksum]\n"
    //  - sent: "v [name] [value]" (value or state), "a [id] [ok/invalid]" (answer to a command) and
    //    "b [size]", "j [piece]"..., "e" (states json)
    //  - received: "c [id] [command]"
    //
    // [IMPORTANT] never waits for the module: the aquarium should keep working without it
    //
    #define LINK_LINE_SIZE 64                      // maximum line size (the same of the serial port buffers)
    #define LINK_CHECKSUM_SIZE 4                   // "*", two hexadecimal digits and "\n"
    #define LINK_JSON_PIECE_SIZE 50
    #define LINK_VALUES 24                         // see "writeLinkValue"
    #define LINK_ALL_VALUES ((1UL << LINK_VALUES) - 1)

    char _linkLine[LINK_LINE_SIZE];                // line that is being received
    byte _linkLineLength = 0;
    bool _linkDiscardLine = false;                 // line is too long
    bool _linkStarted = false;                     // commands are accepted (see "LINK_STARTUP_TIME")
    unsigned long _linkStartTime = 0;
    uint16_t _linkLastCommand = 0;                 // last command executed (hash)...
    int _linkLastCommandId = -1;
    unsigned long _linkLastCommandTime = 0;        // ...when...
    bool _linkLastCommandSuccess = false;          // ...and its result
    bool _linkHasLastCommand = false;
    int _linkAnswerId = -1;                        // command waiting for the answer (-1: none)
    bool _linkStatesRequested = false;             // json should be sent
    byte _linkNextValue = 0;
    uint32_t _linkPendingValues = LINK_ALL_VALUES; // values that must be sent even if they did not change (one bit for each value)
    uint16_t _linkSentValues[LINK_VALUES];         // last values sent (hash)
    Task _linkRefreshTask = {LINK_REFRESH_TIME, 0, false};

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

    uint16_t linkHash(const char* text) {
      uint16_t hash = 0;
      while (*text)
        hash = hash * 31 + (uint8_t)*text++;
      return hash;
    }

    class LinkLine : public Print {
      public:
        char text[LINK_LINE_SIZE];
        byte length;
        LinkLine() { clear(); }
        void clear() { length = 0; text[0] = '\0'; }
        size_t write(uint8_t c) override {
          if (length >= LINK_LINE_SIZE - 1 - LINK_CHECKSUM_SIZE)
            return 0;
          text[length++] = (char)c;
          text[length] = '\0';
          return 1;
        }
        using Print::write;
        void send() {
          // waits if the line does not fit on the serial buffer: see "trySend"
          snprintf_P(text + length, LINK_CHECKSUM_SIZE + 1, PSTR("*%02X\n"), crc8(text));
          Serial1.write(text, length + LINK_CHECKSUM_SIZE);
          clear();
        }
        bool trySend() {
          if (Serial1.availableForWrite() < length + LINK_CHECKSUM_SIZE)
            return false;
          send();
          return true;
        }
    };

    class LinkJsonPrint : public Print {
      public:
        size_t write(uint8_t c) override {
          if (_line.length == 0)
            _line.print(F("j "));
          _line.write(c);
          if (_line.length >= LINK_JSON_PIECE_SIZE + 2)
            _line.send();
          return 1;
        }
        void finish() {
          if (_line.length > 0)
            _line.send();
        }
      private:
        LinkLine _line;
    };

    void setupHomeAssistant() {
      Serial1.begin(LINK_BAUD_RATE);
      _linkStarted = false;
      _linkStartTime = millis();
    }

    void writeLinkMeasure(Print& out, const __FlashStringHelper* name, const measure& m, byte digits) {
      out.print(name);
      if (m.valid)
        out.print(m.average, digits);
      else
        out.print('-');
    }

    void writeLinkState(Print& out, const __FlashStringHelper* name, bool state) {
      out.print(name);
      out.print(onOff(state));
    }

    void writeLinkNumber(Print& out, const __FlashStringHelper* name, float value) {
      out.print(name);
      out.print(value, 1);
    }

    void writeLinkValue(Print& out, byte index) {
      //
      // the names are also used by "aquarioino_wifi.ino"
      //
      out.print(F("v "));
      switch (index) {
        case 0: out.print(F("state ")); out.print(stateText()); break;
        case 1: out.print(F("alarm ")); out.print(alarmText(getAlarm())); break;
        case 2: out.print(F("forecast ")); out.print(forecastText(getForecast())); break;
        case 3: writeLinkMeasure(out, F("temp "), _waterTemperature, 1); break;
        case 4: writeLinkMeasure(out, F("ph "), _waterPh, 1); break;
        case 5: writeLinkMeasure(out, F("air_temp "), _airTemperature, 1); break;
        case 6: writeLinkMeasure(out, F("humidity "), _airHumidity, 0); break;
        case 7: writeLinkMeasure(out, F("pressure "), _airPressure, 0); break;
        case 8: writeLinkState(out, F("drain_low "), _drainLevel.low); break;
        case 9: writeLinkState(out, F("sump_low "), _sumpLevel.low); break;
        case 10: writeLinkState(out, F("light "), _relayOn[RELAY_LIGHTS]); break;
        case 11: writeLinkState(out, F("filter "), _relayOn[RELAY_FILTER_UV]); break;
        case 12: writeLinkState(out, F("heater "), _relayOn[RELAY_HEATER]); break;
        case 13: writeLinkState(out, F("cooler "), _relayOn[RELAY_COOLER]); break;
        case 14: writeLinkState(out, F("sump "), _relayOn[RELAY_SUMP]); break;
        case 15: writeLinkState(out, F("repo "), _relayOn[RELAY_REPOSITION]); break;
        case 16: writeLinkState(out, F("drain "), _relayOn[RELAY_DRAIN]); break;
        case 17: writeLinkState(out, F("timers "), _timersEnabled); break;
        case 18: writeLinkState(out, F("feeder "), _feedingTimersEnabled); break;
        case 19: writeLinkNumber(out, F("temp_max "), _temperatureMax); break;
        case 20: writeLinkNumber(out, F("temp_min "), _temperatureMin); break;
        case 21: writeLinkNumber(out, F("ph_max "), _phMax); break;
        case 22: writeLinkNumber(out, F("ph_min "), _phMin); break;
        default: out.print(F("turns ")); out.print(_feederTurns); break;
      }
    }

    void sendLinkValue() {
      //
      // checks the next value: it is sent if it changed (and all of them are sent from time to time)
      //
      if (_linkRefreshTask.due())
        _linkPendingValues = LINK_ALL_VALUES;

      LinkLine line;
      writeLinkValue(line, _linkNextValue);
      const uint16_t hash = linkHash(line.text);
      if (bitRead(_linkPendingValues, _linkNextValue) || hash != _linkSentValues[_linkNextValue]) {
        if (!line.trySend())
          // buffer is full: tries again on the next loop
          return;
        _linkSentValues[_linkNextValue] = hash;
        bitClear(_linkPendingValues, _linkNextValue);
      }
      _linkNextValue = (_linkNextValue + 1) % LINK_VALUES;
    }

    void sendStatesMessage() {
      // sent later, after the answer of the command
      _linkStatesRequested = true;
    }

    void sendLinkStates() {
      //
      // sends the states json: it is the only message that takes some time (~ 0.4 s with the default timers)
      //
      CountingPrint counter;
      writeStates(counter);
      LinkLine line;
      line.print(F("b "));
      line.print(counter.size);
      line.send();
      LinkJsonPrint out;
      writeStates(out);
      out.finish();
      line.print('e');
      line.send();
    }

    void executeLinkLine() {
      //
      // executes a received line: "c [id] [command]*[checksum]"
      //
      char* end = _linkLine + _linkLineLength - (LINK_CHECKSUM_SIZE - 1);
      if (end <= _linkLine || *end != '*')
        return;
      *end = '\0';
      char checksum[3];
      snprintf_P(checksum, sizeof(checksum), PSTR("%02X"), crc8(_linkLine));
      if (strcmp(checksum, end + 1) != 0 || _linkLine[0] != 'c' || _linkLine[1] != ' ' || !isdigit(_linkLine[2]))
        return;

      char* command;
      const long id = strtol(_linkLine + 2, &command, 10);
      if (*command != ' ' || id > 255)
        return;
      command++;

      if (!_linkStarted)
        // [IMPORTANT] maybe it was already executed before a restart: a pump should not be turned on again
        return;

      // the module repeats a command if the answer was lost: it should not be executed again ("feed", for example)
      const uint16_t hash = linkHash(_linkLine);
      const bool repeated = _linkHasLastCommand && id == _linkLastCommandId && hash == _linkLastCommand && millis() - _linkLastCommandTime < LINK_COMMAND_MEMORY_TIME;
      if (!repeated) {
        _linkLastCommand = hash;
        _linkLastCommandId = (int)id;
        _linkLastCommandTime = millis();
        _linkHasLastCommand = true;
        _linkLastCommandSuccess = executeMqttCommand(command);
        #if (DEBUG_MODE == true)
          Serial.print(F("wi-fi module command: "));
          Serial.println(_linkLastCommandSuccess ? F("ok") : F("invalid"));
        #endif
      }
      _linkAnswerId = (int)id;
    }

    void receiveLink() {
      //
      // reads the available bytes (up to the end of a line)
      //
      while (Serial1.available() > 0) {
        const char c = (char)Serial1.read();
        if (c == '\n') {
          _linkLine[_linkLineLength] = '\0';
          if (!_linkDiscardLine)
            executeLinkLine();
          _linkLineLength = 0;
          _linkDiscardLine = false;
          return;
        }
        if (_linkLineLength < LINK_LINE_SIZE - 1)
          _linkLine[_linkLineLength++] = c;
        else
          _linkDiscardLine = true;
      }
    }

    void handleNetwork() {
      //
      // exchanges messages with the wi-fi module (sends just one message on each main loop)
      //
      if (!_linkStarted && millis() - _linkStartTime >= LINK_STARTUP_TIME)
        _linkStarted = true;
      receiveLink();

      // the json takes some time: it waits for the pumps that may flood the house
      const bool canWait = !_relayOn[RELAY_DRAIN] && !_relayOn[RELAY_REPOSITION];
      if (_linkAnswerId >= 0) {
        LinkLine line;
        line.print(F("a "));
        line.print(_linkAnswerId);
        line.print(_linkLastCommandSuccess ? F(" ok") : F(" invalid"));
        if (line.trySend())
          _linkAnswerId = -1;
      }
      else if (_linkStatesRequested && canWait) {
        _linkStatesRequested = false;
        sendLinkStates();
      }
      else
        sendLinkValue();
    }
  #endif

#endif

//--------------------------------------------------------------------------------------------------
//
// debug & testing routines
//
//--------------------------------------------------------------------------------------------------
void showTest(const __FlashStringHelper* line1, const __FlashStringHelper* line2) {
  //
  // shows a testing message at LCD and serial
  //
  #if (DEBUG_MODE == true)
    Serial.print(line1);
    Serial.print(F(": "));
    Serial.println(line2);
  #endif
  #if (USE_LCD_DISPLAY == true)
    _lcd.clear();
    _lcd.print(line1);
    _lcd.setCursor(0, 1);
    _lcd.print(line2);
  #endif
}

bool testComponents() {
  //
  // execute debug routines (if required)
  //
  // returns true if a testing routine was executed, false otherwise
  //
  #if (DEBUG_LCD_ROUTINE == true)
    //
    // LCD testing routine: shows message
    //
    showTest(F("LCD Testing"), F("0123456789ABCDEF"));
    delay(5000);
    return true;

  #elif (DEBUG_RTC_ROUTINE == true)
    //
    // RTC testing routine: shows date and time
    //
    readClock();
    _page = PAGE_DATETIME;
    updateDisplay();
    delay(1000);
    return true;

  #elif (DEBUG_RELAY_ROUTINE == true && USE_RELAYS == true)
    //
    // relay testing routine: turns on each channel in sequence (disconnect the pumps first!)
    //
    for (byte i = 0; i < RELAY_SIZE; i++) {
      showTest(F("Relay Testing"), relayName(i));
      digitalWrite(RELAY_PINS[i], LOW);
      delay(1000);
      digitalWrite(RELAY_PINS[i], HIGH);
      delay(100);
    }
    return true;

  #elif (DEBUG_PUSH_BUTTONS_ROUTINE == true && USE_PUSH_BUTTONS == true)
    //
    // push buttons testing routine
    //
    if (digitalRead(PUSH_BUTTON_TURN_OFF_PIN) == LOW)
      showTest(F("button test"), F("btn 1 - OFF"));
    else if (digitalRead(PUSH_BUTTON_RESTART_PIN) == LOW)
      showTest(F("button test"), F("btn 2 - RST"));
    else if (digitalRead(PUSH_BUTTON_LIGHTS_PIN) == LOW)
      showTest(F("button test"), F("btn 3 - Light"));
    else if (digitalRead(PUSH_BUTTON_PWC_ROUTINE_PIN) == LOW)
      showTest(F("button test"), F("btn 4 - PWC"));
    else if (digitalRead(PUSH_BUTTON_MANUAL_CLEANING_PIN) == LOW)
      showTest(F("button test"), F("btn 5 - Manual"));
    else if (digitalRead(PUSH_BUTTON_FEEDING_PIN) == LOW)
      showTest(F("button test"), F("btn 6 - Feed"));
    else
      showTest(F("button test"), F("press a button"));
    delay(200);
    return true;

  #elif (DEBUG_WATER_LEVEL_SENSORS_ROUTINE == true && USE_WATER_LEVEL_SENSORS == true)
    //
    // water level sensors testing routine
    //
    showTest(F("Sump level"), digitalRead(SUMP_WATER_LOW_LEVEL_SENSOR_PIN) == LOW ? F("low") : F("ok"));
    delay(1000);
    showTest(F("Drain level"), digitalRead(DRAIN_WATER_LOW_LEVEL_SENSOR_PIN) == LOW ? F("low") : F("ok"));
    delay(1000);
    return true;

  #elif (DEBUG_WATER_REPOSITION_PUMP_ROUTINE == true && USE_RELAYS == true)
    //
    // reposition pump testing routine: turn on/off
    //
    showTest(F("pump test"), F("pump on"));
    digitalWrite(RELAY_WATER_REPOSITION_PUMP_PIN, LOW);
    delay(2000);
    showTest(F("pump test"), F("pump off"));
    digitalWrite(RELAY_WATER_REPOSITION_PUMP_PIN, HIGH);
    delay(8000);
    return true;

  #elif (DEBUG_COOLER_FAN_ROUTINE == true && USE_RELAYS == true)
    //
    // cooler fan testing routine: turn on/off
    //
    showTest(F("cooler test"), F("cooler on"));
    digitalWrite(RELAY_COOLER_FAN_PIN, LOW);
    delay(5000);
    showTest(F("cooler test"), F("cooler off"));
    digitalWrite(RELAY_COOLER_FAN_PIN, HIGH);
    delay(10000);
    return true;

  #else
    // no test executed
    return false;
  #endif
}
