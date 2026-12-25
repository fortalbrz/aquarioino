//------------------------------------------------------------------------------------------------------------------
//
//
// wellspring.INO - water fountain with Home Assistant and NodeMCU
//   - Optimized for NodeMCU 1.0 (ESP-12E Module)
//
//------------------------------------------------------------------------------------------------------------------
// source code: https://github.com/fortalbrz/aquarioino/tree/main/wellspring
//
// Overview:
//
// Home Assistant is free and open-source software used for home automation (https://www.home-assistant.io). It serves as an integration platform and smart home hub,
// allowing users to control smart home devices. This project objective is to control and integrate a small water fountain with Home Assistant using the MQTT protocol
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
//                                                          [wellspring.ino]  
//
// Features:
// - fully integrated with Home Assistant (MQTT)
// - two relays: water pump and led lights
// - push buttons: 
//    - water pump on/off button
//    - led lights turn on/off button
// - home assistant switches:
//    - water pump on/off switch
//    - led lights turn on/off switch
// - buzzer for error notifications (and play star wars tunes!)
//
// Materials:
//   - 1x NodeMCU (ESP 8266-12e) [25 BRL](https://produto.mercadolivre.com.br/MLB-1211973212-modulo-wifi-esp8266-nodemcu-esp-12e-_JM)
//   - 1x relay module 5v 2-channels [12 BRL](https://produto.mercadolivre.com.br/MLB-1758894951-modulo-rele-rele-5v-4-canais-para-arduino-pic-raspberry-pi-_JM)
//   - 1x active buzzer 5v [2.30 BRL](https://www.a2robotics.com.br/buzzer-ativo-5v)
//   - 2x NPN BC548 transistor [1.20  BRL](https://produto.mercadolivre.com.br/MLB-1712833525-transistor-bc548-npn-para-projetos-10-pecas-_JM )
//   - 2x tactile push button [0.20 BRL](https://www.a2robotics.com.br/chave-tactil-6x6x5mm-4-terminais)
//   - 2x resistor 1k ohms (1/8w) 
//   - 20x led and resistor 480 ohms (1/8w) 
//   - 1x power supply 5vdc (1A) [14 BRL](https://produto.mercadolivre.com.br/MLB-3445635491-fonte-alimentaco-5v-1a-bivolt-roteador-wireles-modem-d-link-_JM)
//   - 1x on/off switch 
//   - 1x led and resistor 10k ohms (optional, indicates "power on")
//   - 1x electrolytic capacitor 100 uF (optional)
//   - 1x aquarium pump (3w, 200L/h)
//   - 1x small buddha statue
//   - 1x ceramic Plate (base) 
//   - 4x small clay Pots
//   - 1x white stones (1kg) 
//   - flexible cab (22 agw)
//   - silicone Glue (50g)
//   - "durepox" epoxy resin (100g) 
//
// Circuit Wiring Instruction:
//  - power supply connections:
//    - NodeMCU (GND) -> power supply 5vdc (negative/Gnd)
//    - NodeMCU (Vin) -> power supply 5vdc (positive/Vcc)  
// - relay module (2-channels - sets "NUMBER_OF_RELAYS" as "1" for use a single relay module)):
//    - Relay 2 ch (VCC) -> power supply 5vdc (positive/Vcc)
//    - Relay 2 ch (GND) -> power supply 5vdc (negative/Gnd)
//    - Relay 2 ch (In 1) [water pump] -> NodeMCU (D4)
//    - Relay 2 ch (In 2) [extra outlet] -> NodeMCU (D5)  
// - push buttons (optional - set "USE_PUSH_BUTTONS" as false to ignore):
//    - NodeMCU "D1" -> resistor 1k ohms "A" terminal 1 
//    - resistor 1k ohms "A" terminal 2 -> NodeMCU (3.3V)
//    - NodeMCU "D2" -> resistor 1k ohms "B" terminal 1
//    - resistor 1k ohms "B" terminal 2 -> NodeMCU (3.3V)
//    - NodeMCU "D1" -> tactile push button "water pump on/off" terminal 1 (NC)
//    - tactile push button "water pump on/off" terminal 2 (NC) -> -5 V power source (GND)
//    - NodeMCU "D2" -> tactile push button "light on/off" terminal 1 (NC)
//    - tactile push button "light on/off" terminal 2 (NC) -> -5 V power source (GND)
// - leds (up to 20 leds):
//    - NodeMCU "D3" -> resistor 1k ohms terminal 1
//    - resistor 1k ohms terminal 2 -> BC548 transistor "A" base (pin 2 - leg at middle)
//    - BC548 transistor "A" emitter (pin 3 - right leg) -> -5 V power source (GND)
//    - BC548 transistor "A" collector (pin 1 - left leg) -> 480 ohms resistor "led" terminal 1 (connects 20 up to leds in parallel at this point)
//    - 480 ohms resistor "led" terminal 1 -> Led terminal 2 (negative/bevel) (connects up to 20 leds in parallel)
//    - Led terminal 1 (positive) -> +5 V power source (Vcc) (connects 20 up to leds in parallel at this point)    
// - buzzer: (optional - set "PLAY_TUNES" as false to ignore)
//    - NodeMCU "D6" -> resistor 1k ohms terminal 1
//    - resistor 1k ohms terminal 2 -> BC548 transistor "B" base (pin 2 - leg at middle)
//    - BC548 transistor "B" collector (pin 1 - left leg) -> buzzer 5v negative terminal (-)
//    - buzzer 5v positive terminal (+) -> +5 V power source (Vcc)
//    - BC548 transistor "B" emitter (pin 3 - right leg) -> -5 V power source (GND)
// - power on indicator led (optional)
//    - Led terminal 1 (positive) -> +5 V power source (VCC) (optional, "power on led")
//    - Led terminal 2 (negative/bevel) -> resistor 10k ohms "D" terminal 1 (optional, "power on led")
//    - resistor 10k ohms "D" terminal 2 -> -5 V power source (GND) (optional, "power on led")
// - filter capacitor (optional)
//    - capacitor 100uF (positive) -> +5 V power source (VCC) (optional)
//    - capacitor 100uF (negative/"minus sign") -> resistor 10k ohms "D" terminal 2 (optional)
//
//   Snubber Filter:
//
//   The suppressor filter (aka "snubber"), is a device that serves to limit voltage spikes. On this project
//   is recommend the snubber filter in parallel with the water pump (eletric motor) outlets.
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
//   - DEBUG_MODE: enables/disables serial monitor debugging messages
//   - PLAY_TUNES: enables play music themes
//
//  MQTT topics:
//    - wellspring/available: sensors availability ["online"/"offline"]
//    - wellspring/cmd: pushes commands to NodeMCU [home assistant -> wellspring]:
//         "pump on/off": turns on/off the water pump (i.e. relay #1)
//         "light on/off": turns on/off the led lights
//         "relay2 on/off": turns on/off the extra outlet (i.e. relay #2)
//         "beep": plays a beep sound [for any notification]
//         "play [sw/dv/tetris/mario/got/gf/brahms/cannon]": plays an tune by name [for any notification] (none for random)
//         "refresh": update MQTT state [debug only]
//    - wellspring/status: retrieves NodeMCU states as json [wellspring -> home assistant]
//         {
//            "light": "on",                // "buddha" led lights state (led lights): [on/off]
//            "pump": "on",                 // relay #1 state (water pump): [on/off]
//            "relay2": "on",               // relay #2 state (extra): [on/off]
//            "rssi": -68,                  // wifi signal power 
//            "ip": "192.168.0.58",         // ip address
//            "mac": "E3:3A:21:34:FE:21",   // mac address
//         } 
//------------------------------------------------------------------------------------------------------------------
//
// Jorge Albuquerque (2024) - https://linkedin.com/in/jorgealbuquerque
// https://www.jorgealbuquerque.com
//
#define DEBUG_MODE false                             // enables/disables serial debugging messages
#define PLAY_TUNES true                             // enables play music
#define USE_PUSH_BUTTONS true                       // enables push buttons
#define NUMBER_OF_RELAYS 2                          // nummber of relay channes: 1 or 2 (default: 2)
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
#define MQTT_COMMAND_TOPIC "wellspring/cmd"             // MQTT topic for commands
#define MQTT_STATUS_TOPIC "wellspring/status"           // MQTT topic for states
#define MQTT_AVAILABILITY_TOPIC "wellspring/available"  // MQTT topic for availability notification (home assistant "unavailable" state)
#define MQTT_DEVICE_ID "wellspring_12fmo43iowerwe2"     // MQTT session identifier
// others
#define MQTT_STATUS_UPDATE_TIME 300000                  // maximum time to send the MQTT state update, in miliseconds (default: 5 min)
#define MQTT_AVAILABILITY_TIME 60000                    // elapsed time to send MQTT availability, in miliseconds (default: 1 min)
#define BUTTON_PRESSING_TIME 300                        // time to avoid double push button press, in miliseconds
#define SERIAL_BAUDRATE 9600                            // serial monitor baud rate (only for debuging)
#define MQTT_RETRY_TIME 15000                           // elapsed time between MQTT connection attempts, in miliseconds
#define MQTT_CONNECT_TIMEOUT 2000                       // maximum time waiting for the MQTT broker, in miliseconds
//
// pins definitions (ModeMCU)
//
#define PUSH_BUTTON_WATER_PUMP_PIN D1                   // D1: pull-up (high) - tactile push button "water pump"
#define PUSH_BUTTON_BUDDHA_LIGHT_PIN D2                 // D2: pull-up (high) - tactile push button "buddha lights"
#define RELAY_BUDDHA_LIGHT_PIN D3                       // D3: pull-up (high) (remark: boot fails on low) - "buddha" led lights (npn transistor)
#define RELAY_WATER_PUMP_PIN D4                         // D4: pull-up (high) - relay #1: water pump [connected to build-in LED]
#define RELAY_EXTRA_PIN D5                              // D5: pull-up (high) - relay #2: general purpose (normally open)
#define BUZZER_PIN D6                                   // D6: pull-up (high) (remark: boot fails on low) - buzzer
//
// protocol commands
//
#define MQTT_COMMAND_BUDDHA_LIGHT_ON "light on"
#define MQTT_COMMAND_BUDDHA_LIGHT_OFF "light off"
#define MQTT_COMMAND_WATER_PUMP_ON "pump on"
#define MQTT_COMMAND_WATER_PUMP_OFF "pump off"
#define MQTT_COMMAND_RELAY2_ON "relay2 on"
#define MQTT_COMMAND_RELAY2_OFF "relay2 off"
#define MQTT_COMMAND_DEBUG_REFRESH "refresh"
#define MQTT_COMMAND_DEBUG_BEEP "beep"
#define MQTT_COMMAND_DEBUG_PLAY "play"
#define MQTT_COMMAND_DEBUG_PLAY_STAR_WARS "play sw"
#define MQTT_COMMAND_DEBUG_PLAY_DARTH_VADER "play dv"
#define MQTT_COMMAND_DEBUG_PLAY_TETRIS "play tetris"
#define MQTT_COMMAND_DEBUG_PLAY_MARIO "play mario"
#define MQTT_COMMAND_DEBUG_PLAY_GOT "play got"
#define MQTT_COMMAND_DEBUG_PLAY_GODFATHER "play gf"
#define MQTT_COMMAND_DEBUG_PLAY_BRAHMS_LULLABY "play brahms"
#define MQTT_COMMAND_DEBUG_PLAY_PACHELBEL_CANNON_IN_D "play cannon"


//------------------------------------------------------------------------------------------------------------------

// librarys (see doc above)
#include <ESP8266WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>


WiFiClient espClient;
PubSubClient MQTT(espClient);
//
// internal states (globals)
//
bool _lightOn = false;
bool _pumpOn = false;
bool _relay2On = false;
bool _statesChanged = true;    // there are changes to publish
volatile bool _lightButtonPressed = false;
volatile bool _pumpButtonPressed = false;
unsigned long _lastConnectionTime = 0;
unsigned long _lastAvailabilityTime = 0;
unsigned long _lastStatusUpdateTime = 0;
// buzzer
unsigned int _beepSteps = 0;
unsigned long _beepTime = 0;
unsigned long _buzzerNextTime = 0;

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

  // Wiegenlied (Brahms' Lullaby)
  const int16_t melody_brahms[] PROGMEM = {
    NOTE_G4, 4, NOTE_G4, 4, //1
    NOTE_AS4, -4, NOTE_G4, 8, NOTE_G4, 4,
    NOTE_AS4, 4, REST, 4, NOTE_G4, 8, NOTE_AS4, 8,
    NOTE_DS5, 4, NOTE_D5, -4, NOTE_C5, 8,
    NOTE_C5, 4, NOTE_AS4, 4, NOTE_F4, 8, NOTE_G4, 8,
    NOTE_GS4, 4, NOTE_F4, 4, NOTE_F4, 8, NOTE_G4, 8,
    NOTE_GS4, 4, REST, 4, NOTE_F4, 8, NOTE_GS4, 8,
    NOTE_D5, 8, NOTE_C5, 8, NOTE_AS4, 4, NOTE_D5, 4,

    NOTE_DS5, 4, REST, 4, NOTE_DS4, 8, NOTE_DS4, 8, //8
    NOTE_DS5, 2, NOTE_C5, 8, NOTE_GS4, 8,
    NOTE_AS4, 2, NOTE_G4, 8, NOTE_DS4, 8,
    NOTE_GS4, 4, NOTE_AS4, 4, NOTE_C5, 4,
    NOTE_AS4, 2, NOTE_DS4, 8, NOTE_DS4, 8,
    NOTE_DS5, 2, NOTE_C5, 8, NOTE_GS4, 8,
    NOTE_AS4, 2, NOTE_G4, 8, NOTE_DS4, 8,
    NOTE_AS4, 4, NOTE_G4, 4, NOTE_DS4, 4,
    NOTE_DS4, 2
  };

  // Pachelbel's Canon
  const int16_t melody_cannon_in_D[] PROGMEM = {
    NOTE_FS4,2, NOTE_E4,2, NOTE_D4,2, NOTE_CS4,2,
    NOTE_B3,2, NOTE_A3,2, NOTE_B3,2, NOTE_CS4,2,
    NOTE_FS4,2, NOTE_E4,2, NOTE_D4,2, NOTE_CS4,2,
    NOTE_B3,2, NOTE_A3,2, NOTE_B3,2, NOTE_CS4,2,
    NOTE_D4,2, NOTE_CS4,2, NOTE_B3,2, NOTE_A3,2,
    NOTE_G3,2, NOTE_FS3,2, NOTE_G3,2, NOTE_A3,2,

    NOTE_D4,4, NOTE_FS4,8, NOTE_G4,8, NOTE_A4,4, NOTE_FS4,8, NOTE_G4,8, 
    NOTE_A4,4, NOTE_B3,8, NOTE_CS4,8, NOTE_D4,8, NOTE_E4,8, NOTE_FS4,8, NOTE_G4,8, 
    NOTE_FS4,4, NOTE_D4,8, NOTE_E4,8, NOTE_FS4,4, NOTE_FS3,8, NOTE_G3,8,
    NOTE_A3,8, NOTE_G3,8, NOTE_FS3,8, NOTE_G3,8, NOTE_A3,2,
    NOTE_G3,4, NOTE_B3,8, NOTE_A3,8, NOTE_G3,4, NOTE_FS3,8, NOTE_E3,8, 
    NOTE_FS3,4, NOTE_D3,8, NOTE_E3,8, NOTE_FS3,8, NOTE_G3,8, NOTE_A3,8, NOTE_B3,8,

    NOTE_G3,4, NOTE_B3,8, NOTE_A3,8, NOTE_B3,4, NOTE_CS4,8, NOTE_D4,8,
    NOTE_A3,8, NOTE_B3,8, NOTE_CS4,8, NOTE_D4,8, NOTE_E4,8, NOTE_FS4,8, NOTE_G4,8, NOTE_A4,2,
    NOTE_A4,4, NOTE_FS4,8, NOTE_G4,8, NOTE_A4,4,
    NOTE_FS4,8, NOTE_G4,8, NOTE_A4,8, NOTE_A3,8, NOTE_B3,8, NOTE_CS4,8,
    NOTE_D4,8, NOTE_E4,8, NOTE_FS4,8, NOTE_G4,8, NOTE_FS4,4, NOTE_D4,8, NOTE_E4,8,
    NOTE_FS4,8, NOTE_CS4,8, NOTE_A3,8, NOTE_A3,8,

    NOTE_CS4,4, NOTE_B3,4, NOTE_D4,8, NOTE_CS4,8, NOTE_B3,4,
    NOTE_A3,8, NOTE_G3,8, NOTE_A3,4, NOTE_D3,8, NOTE_E3,8, NOTE_FS3,8, NOTE_G3,8,
    NOTE_A3,8, NOTE_B3,4, NOTE_G3,4, NOTE_B3,8, NOTE_A3,8, NOTE_B3,4,
    NOTE_CS4,8, NOTE_D4,8, NOTE_A3,8, NOTE_B3,8, NOTE_CS4,8, NOTE_D4,8, NOTE_E4,8,
    NOTE_FS4,8, NOTE_G4,8, NOTE_A4,2  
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
    MELODY(melody_brahms, 76),
    MELODY(melody_cannon_in_D, 100)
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
void onPumpPushButton();
void onLightPushButton();
void handleButtons();
void setRelay(byte relayPin, bool state);
void onMessage(char* topic, byte* payload, unsigned int length);
void handleNetwork();
void connectMQTT();
void publishStates();
void beep(uint8_t n, unsigned long time);
void playTune(unsigned int song);
void stopTune();
void updateBuzzer();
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
  #if (DEBUG_MODE == true)
    Serial.begin(SERIAL_BAUDRATE);
    Serial.println();
    Serial.println(F("-- Debug Mode --"));
  #endif

  // digital ouputs: sets the level before the pin mode (or the relays blink on startup)
  digitalWrite(RELAY_BUDDHA_LIGHT_PIN, LOW);
  pinMode(RELAY_BUDDHA_LIGHT_PIN, OUTPUT);
  // relays (active LOW)
  digitalWrite(RELAY_WATER_PUMP_PIN, HIGH);
  pinMode(RELAY_WATER_PUMP_PIN, OUTPUT);
  #if (NUMBER_OF_RELAYS > 1)
    digitalWrite(RELAY_EXTRA_PIN, HIGH);
    pinMode(RELAY_EXTRA_PIN, OUTPUT);
  #endif

  // buzzer
  digitalWrite(BUZZER_PIN, LOW);
  pinMode(BUZZER_PIN, OUTPUT);

  #if (USE_PUSH_BUTTONS == true)
    // push buttons
    pinMode(PUSH_BUTTON_BUDDHA_LIGHT_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PUSH_BUTTON_BUDDHA_LIGHT_PIN), onLightPushButton, FALLING);
    pinMode(PUSH_BUTTON_WATER_PUMP_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PUSH_BUTTON_WATER_PUMP_PIN), onPumpPushButton, FALLING);
  #endif

  // starting beep
  beep(3, 100);

  // Wi-fi connection (in background)
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  // MQTT broker setup
  espClient.setTimeout(MQTT_CONNECT_TIMEOUT);
  MQTT.setServer(MQTT_BROKER_ADDRESS, MQTT_BROKER_PORT);
  MQTT.setSocketTimeout(MQTT_CONNECT_TIMEOUT / 1000);
  MQTT.setBufferSize(512);
  MQTT.setCallback(onMessage);

  // default: water pump on
  #if (DEBUG_MODE == false)
    setRelay(RELAY_WATER_PUMP_PIN, true);
  #endif
}


void loop() {
  //
  // main loop: nothing here waits, so buttons keep working without network
  //
  handleButtons();
  updateBuzzer();
  handleNetwork();
  // let the Wi-fi stack work
  delay(1);
}

//--------------------------------------------------------------------------------------------------
//
// push buttons
//
//--------------------------------------------------------------------------------------------------

// interruptions: just take a note, "handleButtons" does the job
IRAM_ATTR void onLightPushButton() {
  _lightButtonPressed = true;
}

IRAM_ATTR void onPumpPushButton() {
  _pumpButtonPressed = true;
}

void handleButtons() {
  //
  // executes the push buttons actions (ignores the button bounces)
  //
  static unsigned long lastLightTime = 0;
  static unsigned long lastPumpTime = 0;

  if (_lightButtonPressed) {
    _lightButtonPressed = false;
    if (millis() - lastLightTime > BUTTON_PRESSING_TIME)
      setRelay(RELAY_BUDDHA_LIGHT_PIN, !_lightOn);
    lastLightTime = millis();
  }
  else if (digitalRead(PUSH_BUTTON_BUDDHA_LIGHT_PIN) == LOW)
    // still pressed: the contact also bounces when it is released
    lastLightTime = millis();

  if (_pumpButtonPressed) {
    _pumpButtonPressed = false;
    if (millis() - lastPumpTime > BUTTON_PRESSING_TIME)
      setRelay(RELAY_WATER_PUMP_PIN, !_pumpOn);
    lastPumpTime = millis();
  }
  else if (digitalRead(PUSH_BUTTON_WATER_PUMP_PIN) == LOW)
    // still pressed: the contact also bounces when it is released
    lastPumpTime = millis();
}

//--------------------------------------------------------------------------------------------------

void setRelay(byte relayPin, bool state) {
  //
  // sets the relay states (on/off)
  //
  // parameters:
  //     relayPin       relay pin number
  //     state          true for turn on, false for turn off
  //
  switch (relayPin) {
    case RELAY_BUDDHA_LIGHT_PIN:
      // led light is not a relay: it activates a npn transistor (active HIGH)
      _lightOn = state;
      digitalWrite(relayPin, (state ? HIGH : LOW));
      break;
    case RELAY_WATER_PUMP_PIN:
      // relays are active LOW
      _pumpOn = state;
      digitalWrite(relayPin, (state ? LOW : HIGH));
      break;
    case RELAY_EXTRA_PIN:
      #if (NUMBER_OF_RELAYS > 1)
        _relay2On = state;
        digitalWrite(relayPin, (state ? LOW : HIGH));
      #endif
      break;
  }
  _statesChanged = true;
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

  //
  // decode Home Assistant command (MQTT)
  //
  if (strcmp(msg, MQTT_COMMAND_BUDDHA_LIGHT_ON) == 0) {
    setRelay(RELAY_BUDDHA_LIGHT_PIN, true);

  } else if (strcmp(msg, MQTT_COMMAND_BUDDHA_LIGHT_OFF) == 0) {
    setRelay(RELAY_BUDDHA_LIGHT_PIN, false);

  } else if (strcmp(msg, MQTT_COMMAND_WATER_PUMP_ON) == 0) {
    setRelay(RELAY_WATER_PUMP_PIN, true);

  } else if (strcmp(msg, MQTT_COMMAND_WATER_PUMP_OFF) == 0) {
    setRelay(RELAY_WATER_PUMP_PIN, false);

  } else if (strcmp(msg, MQTT_COMMAND_RELAY2_ON) == 0) {
    setRelay(RELAY_EXTRA_PIN, true);

  } else if (strcmp(msg, MQTT_COMMAND_RELAY2_OFF) == 0) {
    setRelay(RELAY_EXTRA_PIN, false);

  } else if (strcmp(msg, MQTT_COMMAND_DEBUG_BEEP) == 0) {
    beep(3, 100);

  } else if (strcmp(msg, MQTT_COMMAND_DEBUG_PLAY) == 0) {
    // plays random tune
    playTune(random(0, 8));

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

  } else if (strcmp(msg, MQTT_COMMAND_DEBUG_PLAY_BRAHMS_LULLABY) == 0) {
    playTune(6);

  } else if (strcmp(msg, MQTT_COMMAND_DEBUG_PLAY_PACHELBEL_CANNON_IN_D) == 0) {
    playTune(7);
  }
  // remark: "refresh" just needs to publish the states
}


void publishStates() {
  //
  // MQTT publish states update
  //
  JsonDocument json;
  json["light"] = toStr(_lightOn);
  json["pump"] = toStr(_pumpOn);
  json["relay2"] = toStr(_relay2On);
  json["rssi"] = WiFi.RSSI();
  json["ip"] = WiFi.localIP().toString();
  json["mac"] = WiFi.macAddress();

  char message[256];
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
  // It never waits for the network: buttons should keep working without internet!
  // (Wi-fi reconnection is automatic: see "setup")
  //
  if (WiFi.status() != WL_CONNECTED)
    return;

  if (!MQTT.connected()) {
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
  }
}

const char* toStr(bool value) {
  //
  // Encodes a boolean value as "on"/"off" string
  //
  return (value ? "on" : "off");
}

