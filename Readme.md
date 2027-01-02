

# Aquarium.ino 

![logo](img/logo_animated.gif)

## Arduino Aquarium Automation (with Home Assistant) 

**(with Arduino Mega 2560 Pro Mini)**

  - Making off video: version 2.0 ([version 1.0](https://youtu.be/3CjU-o5LTEI))
  - Overview video: version 2.0 ([version 1.0](https://youtu.be/8RszBkeuUlk))

 Tested on Arduino Mega 2560 pro mini (with IC CH340G)
 - 70 digital I/O, 16 analog inputs, 14 PWM, 4 UART


**source code**: https://github.com/fortalbrz/aquarioino ([backlog](https://github.com/users/fortalbrz/projects/1))

### Related Projects:

  - [Betta.ino](https://github.com/fortalbrz/aquarioino/tree/main/bettaino): light version of *aquarium.ino* (uses only a NodeMCU and a 4-channels relay module)
  - [Wellspring.ino](https://github.com/fortalbrz/aquarioino/tree/main/wellspring): small "Buddha" water fountain (with a aquarium water pump and led lights)


### Upgrading from version 2.0

  1. **Move the heater relay wire (*In* pin) from pin 20 to pin 22 before flashing.** Pin 20 is the I2C data line (*SDA*) used by the clock and by the barometer: the heater relay was switching at each reading.
  2. Install the "EthernetENC" library (see [flashing the code](#flashing-the-code)).
  3. [Measure how long your pumps need](#measuring-your-pumps) and adjust the time limits.
  4. [Calibrate](#ph-calibration) the pH sensor.
  5. The feeder now really follows its default timers (07:00, 12:00 and 18:00): change them if needed.
  6. Saved configurations (EEPROM) of older versions are ignored: timers and alarm bounds start with the default values.
  7. *Betta.ino* and *wellspring.ino* only: update *mqtt.yaml* and clear the old retained command ([betta.ino](bettaino/README.md#clearing-old-retained-commands), [wellspring.ino](wellspring/README.md#clearing-old-retained-commands)).

### Change log

   - version 2.1: safety and reliability
     - **[IMPORTANT] heater relay moved from pin 20 to pin 22**: see [upgrading](#upgrading-from-version-20)
     - non-blocking main loop: buttons, water levels and MQTT are always being checked (even during a PWC)
     - [safety limits](#safety) for pumps and heater (also after a power loss or with a frozen main loop)
     - ENC28J60 ethernet module really works (uses the "EthernetENC" library)
     - pH sensor readings (it was a fixed value)
     - new home assistant entities: water levels, alarm, weather forecast and pumps switches
     - timers and alarm bounds are saved on EEPROM
     - timers over midnight (e.g., 20:00 to 05:00)
     - [Wi-fi](#lan-or-wi-fi) as an alternative to the RJ45 cable (ESP32 module)
     - [voice commands](#voice-commands-google-home) guide (Google Home)
     - automated tests
   - version 2.0: IoT 
     - home assistant integration (MQTT)
     - 200 programmable timers
     - refactored code for enabling/disabling most of the features (adaptation for use needs)
     - stepper motor feeder
   - version 1.0: standalone controller 
     - water temperature control (cooler/heater)
     - pH measurements
     - relays timers (lightning, UV filter)
     - automated partial water change (PWC) routine     
     - automated water replenishment (due evaporation losses)
     - feeding control (timers)
     - water levels, water temperature and pH alarms
     - weather station (air temperature, humidity and pressure sensors, local / standalone forecasting)
     - LCD display
     

## Features:
- fully integrated with home assistant (MQTT) or standalone functionality (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)
- automation of the partial water change (PWC) routine (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)
- automation of water replenishment, due evaporation losses (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)
- lightning and UV filter turn on/off timers (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)
- water temperature control (heating/cooler fan) (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)
- pH measurement (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)
- up to 200 standalone timers, fully remotely programmable with MQTT: (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)
  - lightning, UV filter, heater, cooler, pumps (i.e., all relays) turn on/off timers  
  - feeding timers
- alarms: (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)
  - temperature (max/min)
  - pH (max/min)
  - water levels (aquarium low water level, sump pump low water level)
- home assistant sensors: (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)
  - water temperature
  - water pH
  - water levels (aquarium and sump)
  - air temperature
  - air humidity
  - air pressure
  - weather station forecasting
- home assistant switches: (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)
  - lightning switch
  - feeding button
  - UV filter switch
  - heater switch
  - cooler fan switch
  - sump,  "drain" and "water reposition" pumps switches
  - enables/disables timers and feeding switches
  - start partial water change (PWC) routine button 
  - turn off / restart / "manual cleaning" / save configurations buttons
- weather station (standalone weather forecasting) (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*, requires the barometer sensor)
- displays information on LCD 16 x 2 (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)
- push buttons: (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)
  - lightning turn on/off button
  - partial water change (PWC) routine button
  - manual cleaning button 
  - turn off button
  - restart  button
- protects sump pump of running out of water
- local time synchronization with home assistant: home assistant as "time server" (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)


 ## Materials
 
 - [1 arduino mega 2560 pro (mini)](https://produto.mercadolivre.com.br/MLB-2012119523-arduino-mega-pro-mini-lacrado-_JM)
 - [1 temperature sensor DS18B20](https://produto.mercadolivre.com.br/MLB-1659212606-sensor-de-temperatura-ds18b20-prova-dagua-arduino-_JM) (waterproof) and 1 resistor 4.7k olhms (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)
 - [1 temperature and humidity sensor DHT11](https://produto.mercadolivre.com.br/MLB-688214170-sensor-de-umidade-e-temperatura-dht11-com-pci-pic-arduino-_JM) and 1 resistor 10k olhms (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)
 - [1 barometer sensor BMP180](https://produto.mercadolivre.com.br/MLB-1335729819-barmetro-bmp180-sensor-de-presso-e-temperatura-arduino-_JM) (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)
 - [1 pH sensor PH4502C](https://produto.mercadolivre.com.br/MLB-1894057619-modulo-sensor-de-ph-ph4502c-com-eletrodo-sonda-bnc-arduino-_JM) (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)
 - [1 relay module with 8 channels (5v)](https://produto.mercadolivre.com.br/MLB-1758954385-modulo-rele-rele-5v-8-canais-para-arduino-pic-raspberry-pi-_JM) (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)
 - [2 float water level sensors](https://produto.mercadolivre.com.br/MLB-1540418150-sensor-de-nivel-de-agua-boia-para-arduino-esp8266-esp32-_JM) and 2 x resistors 10k olhm (pull-down)  (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)
 - [1 cooler fan 12v](https://produto.mercadolivre.com.br/MLB-777458962-micro-ventilador-80x80x25-gc-fan-cooler-12v-015a-80mm-_JM) (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)
 - [2 immersible flow water pump](https://produto.mercadolivre.com.br/MLB-2205913740-motor-bomba-submersa-para-aquario-fontes-agua-bivolt-_JM) (cheap / low flow pump of around 3w - *optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)
 - [1 external water pump 12v](https://produto.mercadolivre.com.br/MLB-2138007025-mini-bomba-6v-a-12v-agua-ar-vacuo-aquario-rs-385-_JM) (*water / air / vacuum*, i.e. "water reposition" pump - *optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)
 - 1 real time clock module RTC DS3231 (*optional, but required by timers*)
 - 1 ethernet module ENC28J60 (or W5100 / W5500) **or** 1 ESP32 board (ESP32-WROOM-32) with 3 resistors (2 x 1k and 1 x 2k olhm) and a 5v USB phone charger (*optional, required by home assistant integration: see [LAN or Wi-fi](#lan-or-wi-fi)*)
 - [1 LCD 16 x 2 display module](https://produto.mercadolivre.com.br/MLB-2679096309-display-lcd-16x2-1602-fundo-verde-_JM) and 1 trimpot 10k olhm (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*) 
 - [6 tactile push button keys](https://produto.mercadolivre.com.br/MLB-1858468268-kit-10x-chave-tactil-push-button-6x6x5mm-arduino-eletrnica-_JM) and 6 x resistors 1k olhm (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)
 - [6 female recessed sockets](https://produto.mercadolivre.com.br/MLB-1844503844-6-tomada-embutir-fmea-preta-3-pinos-10a-painel-aparelho-_JM) (*optional: pretty relay outputs on wooden case...*) 
 - [1 stepper motor with driver](https://produto.mercadolivre.com.br/MLB-2205913740-motor-bomba-submersa-para-aquario-fontes-agua-bivolt-_JM) (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*)
 - 1 led and resistor 10k olhm (*optional: indicates* **power on**) 
 - 1 power source 8v 1A (any voltage between 6 V and 9 V: arduino power source, i.e., Vin)
 - 1 power source 12v 1A (optional: cooler and water pump independent 12v power source)
 - flexible cab (agw22)
 - 1 box (reused, wooden - as you wish...)
 - plastic hoses (connect bumps)
 - 1 large plastic water container (reused, *optional as water reposition container*)

**remark**: assuming that sump tank, sump pump, sump water buoy, etc are already in place...

## Flashing the code

   - the *Arduino Mega Pro Mini* uses the USB/serial IC *CH340G*, so it's necessary to install the Windows driver: 
       - [CH340G driver](https://bit.ly/44WdzVF) (windows 11 compatible)
       - driver installation instructions ([pt-BR](https://bit.ly/3ZqIqc0))
   - Download [Arduino IDE](https://www.arduino.cc/en/software) (2.0) 
   - uses a micro USB cable to connect to the Arduino and select the "Arduino Mega or Mega 2560" board in the IDE ("*Tools*" -> "*Board*").
   - in the library manager, select and install:
       - "OneWire" by Jim Studt, Tom Pollard, Robin James, etc
       - "LiquidCrystal" by Arduino, Adafuit
       - "DallasTemperature" by Milles Burtton, etc
       - "Adafruit BMP085 Library" by Adafruit
       - "DHT sensor library" by Adafruit
       - "RTClib" by Adafruit
       - "home-assistant-integration" by David Chyrzynsky
       - "EthernetENC" by Juraj Andrassy (for ENC28J60 modules) or "Ethernet" by Arduino (for W5100 / W5500 modules - also sets the flag USE_ETHERNET_ENC28J60 as false)
   - changes the [configuration flags](#configuration-flags) at the beginning of the sketch ([aquarioino.ino](https://github.com/fortalbrz/aquarioino/blob/main/aquarioino/aquarioino.ino)) and upload it

   Tested versions (compilation): OneWire 2.3.8, LiquidCrystal 1.0.7, DallasTemperature 4.1.0, Adafruit BMP085 1.2.4, DHT 1.4.7, RTClib 2.1.4, home-assistant-integration 2.1.0, EthernetENC 2.0.5 and Ethernet 2.0.2.


 
## LAN or Wi-fi

There are two ways to connect the aquarium to home assistant, with the same device, entities and MQTT topics (automations do not change):

|                 | LAN (default)                            | Wi-fi                                                                                   |
|-----------------|------------------------------------------|-----------------------------------------------------------------------------------------|
| USE_WIFI_MODULE | false                                    | true                                                                                    |
| hardware        | RJ45 cable and ethernet module           | ESP32 board                                                                             |
| sketches        | [aquarioino.ino](https://github.com/fortalbrz/aquarioino/blob/main/aquarioino/aquarioino.ino) | *aquarioino.ino* (Mega) and [aquarioino_wifi.ino](https://github.com/fortalbrz/aquarioino/blob/main/aquarioino_wifi/aquarioino_wifi.ino) (ESP32) |
| MQTT settings   | *aquarioino.ino*                         | *aquarioino_wifi.ino*                                                                   |
| lights relay    | pin 19                                   | pin **33**                                                                              |
| UV filter relay | pin 18                                   | pin **34**                                                                              |

On Wi-fi, all the aquarium control stays on the Mega: if the ESP32, the Wi-fi or the broker fails, the aquarium keeps working and the entities become "unavailable".

### Wi-fi module wiring

| Mega          | ESP32         | Remark                                                                                               |
|---------------|---------------|------------------------------------------------------------------------------------------------------|
| pin 18 (TX1)  | GPIO 16 (RX2) | **[IMPORTANT]** by a voltage divider (the ESP32 is a 3.3v board): see below                          |
| pin 19 (RX1)  | GPIO 17 (TX2) | **[IMPORTANT]** by a 1k olhm resistor in series (protects both boards if just one of them is on)     |
| Gnd           | GND           | required                                                                                             |
| no connection | USB port      | power: a 5v USB phone charger (the ESP32 needs up to 500 mA: do not use the "5V" pin of the Mega)     |

```
Mega pin 18 ----[ 1k ]----+---- ESP32 GPIO 16
                          |
                        [ 2k ]
                          |
Mega Gnd -----------------+---- ESP32 GND

Mega pin 19 ----[ 1k ]--------- ESP32 GPIO 17
```

Boards with an ESP32-WROVER use GPIO 16 and 17 for their memory: choose other pins (*LINK_RX_PIN* and *LINK_TX_PIN*).

### Changing from LAN to Wi-fi

**[IMPORTANT]** follow this order. The pins 18 and 19 change their function, so old wires with the new sketch (or the opposite) make the UV filter relay switch without control, and may damage the ESP32.

  1. Unplug the pumps, heater and lamps from the power outlets.
  2. On the Arduino IDE, install the "esp32" boards (by Espressif Systems) and the "home-assistant-integration" library, and select the board "ESP32 Dev Module".
  3. Set the network name, passwords and broker on *aquarioino_wifi.ino*, and upload it to the ESP32 (still not connected to the Mega). Unplug the ESP32 after that: two boards connected to home assistant as the same device disturb each other.
  4. Set *USE_WIFI_MODULE* to true on *aquarioino.ino*, and upload it to the Mega.
  5. Turn everything off. Move the lights relay wire from pin 19 to 33, and the UV filter relay wire from pin 18 to 34. Remove the ethernet module.
  6. Connect the ESP32 as shown above, and turn on the power.
  7. Check on home assistant if the entities are available, and test the lights and the UV filter before plugging everything back.

To go back to LAN:

  1. Unplug the pumps, heater and lamps from the power outlets.
  2. Unplug the ESP32 from its charger **and** from the Mega. Do not leave it on: both boards are the same device for home assistant, and the broker would keep disconnecting them.
  3. Upload *aquarioino.ino* with *USE_WIFI_MODULE* as false.
  4. Turn everything off, move the two relay wires back (lights to pin 19 and UV filter to pin 18) and connect the ethernet module.

### Wi-fi remarks

  - Commands are ignored during the first 6 s after a restart of the Mega, and a command that does not reach it in 5 s is discarded: check the entity state on home assistant.
  - The "states" message waits while the "drain" or "water reposition" pumps are running.
  - After a connection, the entities are "unavailable" until all values are received from the Mega (up to 10 s).

## Assembly 

### Water level sensors

The water levels sensors are used for:
 - protects the sump pump (preventing it from running without water)
 - automation of water replenishment due evaporation losses
 - automation of the partial water change (PWC) routine

The water levels sensors are optional, in the sense that their use can be disabled using the [configuration flags](https://github.com/fortalbrz/aquarioino#configuration-flags). 
However, the features above will be suppressed. As shown in the figure bellow, the sensors are expected to be mounted as *closed* for full water level and *opened* for low water level. 

![water sensor](https://github.com/fortalbrz/aquarioino/blob/main/img/water_level_sensor_001.jpg?raw=true)

### Pumps and sensors schema

The figure bellow, shows the main solution components with focus on water pumps and water level sensors:

![solution diagram](https://github.com/fortalbrz/aquarioino/blob/main/img/water_level_diagram.png?raw=true)

- **"drain" pump** and **"drain" water level sensor** are mounted at aquarium/fisk tank as show (with the "drain" water level sensor at the level where the PWC should stop draining, e.g., 30% below the normal level)
- **"sump" pump** and **"sump" water level sensor** are mounted at sump tank as show (with the "sump" water level sensors at minimum level for sump pump safety)
- **"water reposition" pump** is mounted a external water container ("water reposition tank)

The **"sump" water level sensor** and **"water reposition" pump** work together in the automation of water replenishment due evaporation losses (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*). 
Evaporation lowers the sump level: whenever it drops below the sensor, the water reposition pump pushes more water into the fisk tank, that overflows into the sump. The sump pump is turned off meanwhile.
This feature is optional and can be disabled using the [configuration flags](https://github.com/fortalbrz/aquarioino#configuration-flags). 
In that case, "water reposition container", "water reposition pump" and the water level sensor can be dismissed. 
Notice that the flow performance demand over the "water reposition pump" is very low, and a really cheap / low flow pump (~ 3w) is strongly recommended.  

As expected, the **"sump" pump** pushed water from sump back into fisk tank. The **"sump" water sensor level** 
turn of the sump pump case water level is to low (preventing it from running without water).

More over, **"sump" pump**, **"sump" water level sensor**, **"drain" pump** and **"drain" water level sensor** 
work together in the automation of the partial water change (PWC) routine (*optional, see [config flags](https://github.com/fortalbrz/aquarioino#configuration-flags)*). 
Using a ingenious teamwork, the solution perform 3 steps:
   - *step 1*: "drain" pump removes dirt water from aquarium / fisk tank into waste/sink, until the "drain" sensor is low
   - *step 2*: "sump" pump moves the sump water into the aquarium / fisk tank, until the "sump" sensor is low
   - *step 3*: "water reposition" pump pushes water from the external water container (with conditioned water) into aquarium / fisk tank, until it overflows into the sump and the "sump" sensor closes again

Heater, UV filter and cooler are off during the PWC. It can be aborted at any time ("turn off", "restart" or "manual cleaning").

**remark**: the water is restored up to the "sump" sensor, because there is no sensor to measure anything above it. If your sump usually works far above the sensor, complete it by hand (or mount the sensor closer to the normal level).

This feature is also optional and can be disabled using the [configuration flags](https://github.com/fortalbrz/aquarioino#configuration-flags). 
In that case, "water reposition container", "water reposition pump", "drain" pump and "drain" water level sensor can be dismissed. 
Notice that the flow performance demand over the "drain pump" is also very low (a slower PWC is better for the fishes), and a really cheap / low flow pump (~ 3w) is also strongly recommended.  

Furthermore, the code was designed to use a minimum amount of water level sensors. However, you can improve the setup adding independent water level sensors for maximum aquarium level and PWC stop level.
You can also include a water level sensor at external water container ("water reposition tank") in order to alarm and/or protect the "water reposition" pump.

### Feeder

Using feeder feature (ENABLE_FEEDING true) requires an fish food container that can dispense it to the fisk tank. There are two possible options:

- integrates an external feeder (e.g., Boyu feeder) (FEEDING_AS_PUSH_BUTTON true)
- making a feeder from scratch using a stepper motor (FEEDING_AS_PUSH_BUTTON false)

#### Integrating external feeder

This configuration (FEEDING_AS_PUSH_BUTTON true) assumes to control an external feeder (e.g., Boyu - that I already have!), 
and requires disassembly it and a little wiring. Connects (parallel) the "feed" push button of your feeder (both terminals) 
to the "normally open" pins of your relay pins (RELAY_FEEDER_PIN). 
Therefore, the relay can simulate a user button press (and the feeder push button still working independently, just as before...).

#### Stepper motor feeder

This configuration (FEEDING_AS_PUSH_BUTTON false) assumes making a feeder from scratch using a stepper motor (and driver).  
On that step, the stepper motor will the specified number of turns in order to feed the fishes.
The simpler way of do the "mechanical" parts of the feeder is to fix and small plastic bottle on stepper motor axis.
Make one hole (transversal) in the bottle in order to pass the food as the bottle rotates,  
like [this](https://www.instructables.com/Simplest-Automatic-Fish-Feeder/) or [this](https://www.instructables.com/Arduino-Fish-Feeder/). 
Alternatively, you can use any kind of [drill](https://hackaday.com/2014/10/14/diy-auto-fish-feeder-feeds-fish-automatically/) or even [wire](https://flourishingplants.com/how-to-make-an-automatic-fish-feeder-with-simple-materials/) do drive the food.

**remark**: if the feeding routine is disabled at all (ENABLE_FEEDING false), the relay pin (RELAY_FEEDER_PIN) is free to be used as an extra relay for any application.

## Safety

These rules are always on, and neither the timers nor home assistant can override them:

| failure                               | protection                                                                                                        |
|---------------------------------------|-------------------------------------------------------------------------------------------------------------------|
| sump without water                    | sump pump and heater are turned off                                                                               |
| water temperature sensor is broken    | heater is turned off (after 3 invalid readings, ~15 s)                                                            |
| water is too hot                      | heater is turned off and cooler is turned on                                                                      |
| water level sensor is broken / flood  | "drain" and "water reposition" pumps have a maximum running time. Then the pump is blocked until "restart" (or until it is turned on by hand), even after a power loss |
| water container is empty              | same as above                                                                                                     |
| main loop is frozen (e.g., ethernet module failure) | "drain" and "water reposition" pumps and the heater are turned off after 30 s by a timer interruption |
| low water level (or broken sensor) before a PWC | PWC does not start: "pwc failed" alarm until "restart" |
| clock, ethernet, MQTT or Wi-fi is off | everything else keeps working (without a clock the timers are suspended)                                          |

**[IMPORTANT]** the default time limits do not know the size of your aquarium. Measure how long each pump needs and set WATER_REPOSITION_MAX_TIME, PWC_DRAIN_MAX_TIME, PWC_SUMP_MAX_TIME and PWC_REFILL_MAX_TIME just above it: e.g., a 300 L/h pump moves 25 L in 5 minutes. For the same reason, a water container that is not larger than what your floor can tolerate is always a good idea.

**[IMPORTANT]** the "water reposition" pump also has a daily limit: WATER_REPOSITION_DAILY_MAX_TIME (default: 10 minutes on 24 hours, e.g., 50 L for a 300 L/h pump). It covers a sensor that keeps changing between "low" and "ok", or a real leak, that never reach the limit of a single run. Then the pump is blocked until "restart". The PWC is not included, and the count starts again after a power loss (a blocked pump keeps blocked). A small water container is still the best protection.

**remark**: the "water reposition" pump relay uses the pin 13, that is also the builtin led: the arduino bootloader blinks it for a moment at each power on / reset, before the sketch starts. If that is a problem, move it to any free pin (RELAY_WATER_REPOSITION_PUMP_PIN).

**remark**: the PWC refill ends when the "sump" sensor detects water again (or at its time limit). If that is below your usual water level, moves the sensor up or completes the water by hand.

### Measuring your pumps

Do it once, with someone near the tank all the time and a hand on the power plug:

  1. **evaporation refill**: takes water out of the sump until its sensor is low. The pump starts by itself: measure the time until it stops (there are 20 s of margin after the sensor is ok). Sets **WATER_REPOSITION_MAX_TIME** ~30% above it.
  2. **daily refill**: writes down how many times it runs on a normal day. Sets **WATER_REPOSITION_DAILY_MAX_TIME** as about twice the usual total, but never less than a single run.
  3. **PWC**: starts it ("pwc") and measures each step shown on the LCD: drain, empty sump and refill. Sets **PWC_DRAIN_MAX_TIME**, **PWC_SUMP_MAX_TIME** and **PWC_REFILL_MAX_TIME** ~30% above them.

If a pump is blocked before the end ("pump timeout" or "pwc failed" alarm), its limit is too short: use "restart", raise that limit and try again. All values are in miliseconds (1 minute = 60000).

### Who controls the relays?

Timers, thermostat and water levels decide the relays states. A command (push button, home assistant switch or MQTT) is kept until the next automatic change: e.g., lights turned off at 15:00 keep off until the next day, when the light timer turns on again. "restart" discards all commands.

## pH calibration

The PH4502C module gives a voltage around 2.5 V for pH 7.0, that drops for higher pH values. Every probe is different:

  1. disconnect the probe and short the BNC connector (center and border): adjusts the trimpot closer to the BNC until reading 2.5 V at the "Po" pin;
  2. puts the probe in a pH 7.0 buffer solution, waits a few minutes, and set the voltage at "Po" as **PH_NEUTRAL_VOLTAGE**;
  3. repeats with a pH 4.0 buffer solution and set **PH_VOLTAGE_PER_UNIT** as *(voltage at pH 4.0 - voltage at pH 7.0) / 3*.

## Weather forecast

The local forecast uses the "barometric tendency", i.e., how much the pressure has changed over the last 3 hours (there is no forecast until then). It is a rule of thumb: in the tropics the normal daily variation of the pressure is about as large as the smaller limits, so expects some "light rain" false alarms.


# Configuration flags

### What must be changed

Most of the flags work with their default values. Before uploading the sketch, checks at least:

```cpp
// network
#define MQTT_BROKER_ADDRESS "192.168.0.10"   // your MQTT broker ip
#define MQTT_USERNAME  "mqtt-user"           // your MQTT user
#define MQTT_PASSWORD  "mqtt-pass"           // your MQTT password
#define USE_ETHERNET_ENC28J60 true           // false for W5100 / W5500 modules
#define USE_WIFI_MODULE false                // true for Wi-fi (ESP32): see "LAN or Wi-fi" before changing it!

// water safety: measure your pumps! (in miliseconds)
#define WATER_REPOSITION_MAX_TIME 300000UL   // evaporation refill (each run)
#define WATER_REPOSITION_DAILY_MAX_TIME 600000UL // evaporation refill (24 hours)
#define PWC_DRAIN_MAX_TIME 1200000UL         // PWC: drain
#define PWC_SUMP_MAX_TIME 300000UL           // PWC: empty the sump
#define PWC_REFILL_MAX_TIME 1800000UL        // PWC: refill

// sensors
#define PH_NEUTRAL_VOLTAGE 2.50              // see "pH calibration"
#define PH_VOLTAGE_PER_UNIT 0.18             // see "pH calibration"
#define ALTITUDE_METERS 0                    // your altitude
```

On Wi-fi, the network settings (WIFI_SSID, WIFI_PASSWORD and MQTT_*) are at the beginning of *aquarioino_wifi.ino*.

**[IMPORTANT]** do not publish the sketch with your real passwords (e.g., on a GitHub fork).

### All flags

| flag / macro                         | default            | description                                                                                                                               |
|--------------------------------------|--------------------|-------------------------------------------------------------------------------------------------------------------------------------------|
| USE_LCD_DISPLAY                      | true               | enables/disables LCD display (disable it to not use the LCD display)                                                                      |
| USE_HOME_ASSISTANT                   | true               | enables/disables home assistant integration (disable it to not use the LAN ethernet module or the wi-fi module)                           |
| USE_WIFI_MODULE                      | false              | false for LAN (ethernet module), true for Wi-fi (ESP32) - see [LAN or Wi-fi](#lan-or-wi-fi)                                               |
| USE_ETHERNET_ENC28J60                | true               | LAN only: true for ENC28J60 ethernet module, false for W5100 / W5500 modules                                                              |
| USE_WATER_PH_SENSOR                  | true               | enables/disables water pH sensor (disable it to not use the Ph4502c sensor)                                                               |
| USE_WATER_TEMPERATURE_SENSOR         | true               | enables/disables water temperature sensor (disable it to not use the DS18B20 temperature sensor)                                          |
| USE_AIR_TEMPERATURE_SENSOR           | true               | enables/disables air temperature and humidity sensor (disable it to not use the DHT11 sensor)                                             |
| USE_AIR_PRESSURE_SENSOR              | true               | enables/disables air pressure sensor (disable it to not use the BMP085 sensor)                                                            |
| USE_WATER_LEVEL_SENSORS              | true               | enables/disables water level sensors (disable it to not use the water level sensors)                                                      |
| USE_RTC_CLOCK                        | true               | enables/disables clock (disable it to not use the RTC module)                                                                             |
| USE_RELAYS                           | true               | enables/disables relays (disable it to not use the relay module)                                                                          |
| USE_PUSH_BUTTONS                     | true               | enables/disables push buttons (disable it to not use the push buttons)                                                                    |
| USE_STANDALONE_TIMERS                | true               | enables/disables standalone timers (you may use home assistant calendars automation instead, as you wish...)                              |
| USE_EEPROM                           | true               | enables/disables EEPROM (saves configuration data with persistence - recommended)                                                         |
| ENABLE_FEEDING                       | true               | true for uses "feeding" relay as feeder, false for uses it as regular extra relay                                                         |
| ENABLE_FEEDING_TIMER                 | true               | enables/disables feeding timers                                                                                                           |
| ENABLE_LIGHTS_TIMER                  | true               | enables/disables lights timers                                                                                                            |
| ENABLE_UV_FILTER_TIMER               | true               | enables/disables UV filter timers                                                                                                         |
| FEEDING_AS_PUSH_BUTTON               | true               | true for feeding using a external feeder push button or false for use a stepper motor as feeder (see above), requires ENABLE_FEEDING true |
| ENABLE_SENSOR_ALARMS                 | true               | enables/disables sensor alarming                                                                                                          |
| ENABLE_WEATHER_STATION               | true               | enables/disables standalone weather station (requires air pressure sensor BMP085 to be enabled)                                           |
| MAX_NUMBER_OF_TIMERS                 | 50                 | maximum number of programmable timers  (in range: 5 to 200)                                                                               |
| MQTT_BROKER_ADDRESS                  |                    | MQTT broker server ip (e.g. mosquitto broker)                                                                                             |
| MQTT_BROKER_PORT                     | 1883               | MQTT broker port                                                                                                                          |
| MQTT_USERNAME                        |                    | MQTT username, can be omitted if not needed                                                                                               |
| MQTT_PASSWORD                        |                    | MQTT password, can be omitted if not needed                                                                                               |
| MQTT_DISCOVERY_TOPIC                 | "homeassistant"    | MQTT discovery topic prefix                                                                                                               |
| MQTT_STATES_TOPIC                    | "aquarioino/state" | MQTT state topic prefix                                                                                                                   |
| MQTT_COMMAND_TOPIC                   | "aquarioino/cmd"   | MQTT topic for custom text commands                                                                                                       |
| MQTT_TIME_SYNC_TOPIC                 | "ha/datetime"      | home assistant MQTT topic that broadcast current date/time (see bellow)                                                                   |
| MQTT_AVAILABILITY_TIME               | 60000              | time to send MQTT availability (default: 1 min)                                                                                           |
| FEEDER_STEPPER_MOTOR_PULSER_PER_TURN | 200                | number of pulses per turn on stepper motor feeder (see above), requires FEEDING_AS_PUSH_BUTTON false                                      |
| STEPPER_MOTOR_DELAY                  | 700                | time delay (in microseconds) between the motor steps (use it for change the rotation speed), requires FEEDING_AS_PUSH_BUTTON false        |
| FEEDER_TURNS                         | 1                  | default number of stepper motor feeder turns (complete cycles), requires FEEDING_AS_PUSH_BUTTON false                                     |
| FEEDER_PUSH_TIME                     | 300                | how long the external feeder button is kept "pressed" (in miliseconds), requires FEEDING_AS_PUSH_BUTTON true                              |
| WATER_SENSOR_LOW_LEVEL_TIME          | 1000               | the water level sensor must report "low" for this long to be trusted (in miliseconds)                                                     |
| WATER_SENSOR_HIGH_LEVEL_TIME         | 20000              | the water level sensor must report "ok" for this long to be trusted (in miliseconds), i.e., the refill margin                             |
| WATER_REPOSITION_MAX_TIME            | 300000             | maximum run of the "water reposition" pump on evaporation refill (default: 5 min) - see [safety](#safety)                                 |
| WATER_REPOSITION_DAILY_MAX_TIME      | 600000             | maximum run of the "water reposition" pump on 24 hours, PWC not included (default: 10 min) - see [safety](#safety)                        |
| PWC_DRAIN_MAX_TIME                   | 1200000            | maximum run of the "drain" pump (default: 20 min) - see [safety](#safety)                                                                 |
| PWC_SUMP_MAX_TIME                    | 300000             | PWC: maximum time to empty the sump (default: 5 min)                                                                                      |
| PWC_REFILL_MAX_TIME                  | 1800000            | PWC: maximum run of the "water reposition" pump (default: 30 min) - see [safety](#safety)                                                 |
| TEMPERATURE_HYSTERESIS               | 0.3                | cooler stops this much below the maximum temperature (celsius)                                                                            |
| PH_NEUTRAL_VOLTAGE                   | 2.50               | pH sensor voltage at pH 7.0 - see [pH calibration](#ph-calibration)                                                                       |
| PH_VOLTAGE_PER_UNIT                  | 0.18               | pH sensor voltage drop for each pH unit - see [pH calibration](#ph-calibration)                                                           |
| ALTITUDE_METERS                      | 0                  | your altitude in meters (sea level pressure)                                                                                              |
| LAMBDA_EWMA                          | 0.96               | exponential weighted mean average (EWMA) lambda (used on averaged measurements)                                                           |
| FEEDER_TURNS_MAX                     | 10                 | maximum number of stepper motor feeder turns                                                                                              |
| CONTROL_TIME                         | 100                | period of the water levels, PWC, safety and relays checking (in miliseconds)                                                              |
| CLOCK_TIME                           | 1000               | period of the clock and timers checking (in miliseconds)                                                                                  |
| SENSORS_TIME                         | 5000               | period of the temperature, pH, humidity and pressure readings (in miliseconds)                                                            |
| DISPLAY_PAGE_TIME                    | 5000               | how long each LCD page is shown (in miliseconds)                                                                                          |
| PRESSURE_HISTORY_TIME                | 1800000            | period of the weather station samples (default: 30 min)                                                                                   |
| NETWORK_RETRY_TIME                   | 30000              | time between ethernet / MQTT connection attempts (in miliseconds)                                                                         |
| NETWORK_DHCP_TIMEOUT                 | 5000               | maximum time waiting for an ip address (in miliseconds)                                                                                   |
| NETWORK_CONNECT_TIMEOUT              | 2000               | maximum time waiting for the MQTT broker (in miliseconds)                                                                                 |
| BUTTON_DEBOUNCE_TIME                 | 50                 | push buttons debounce (in miliseconds)                                                                                                    |
| LOOP_FROZEN_TIME                     | 30000              | pumps and heater are turned off if the main loop freezes for this long (in miliseconds, maximum: 65000) - see [safety](#safety)           |
| LINK_BAUD_RATE                       | 38400              | Wi-fi only: speed of the serial link (the same on both sketches)                                                                          |
| LINK_STARTUP_TIME                    | 6000               | Wi-fi only: commands are ignored for this long after a restart of the Mega (in miliseconds) - do not reduce it                            |
| LINK_REFRESH_TIME                    | 10000              | Wi-fi only: period to send all values again to the wi-fi module (in miliseconds)                                                          |
| LINK_COMMAND_MEMORY_TIME             | 10000              | Wi-fi only: a command repeated by the wi-fi module during this time is not executed again (in miliseconds)                                |
| CLOCK_MAX_FAILURES                   | 10                 | consecutive clock reading failures (one each second) to suspend the timers                                                                |
| DEBUG_MODE                           | false              | enable/disables serial debugging messages                                                                                                 |
| DEBUG_LCD_ROUTINE                    | false              | runs testing routine for LCD display (shows a test message)                                                                               |
| DEBUG_RTC_ROUTINE                    | false              | runs testing routine for RTC (shows current time)                                                                                         |
| DEBUG_RELAY_ROUTINE                  | false              | runs testing routine for Relay (activate relay channels in sequence)                                                                      |
| DEBUG_PUSH_BUTTONS_ROUTINE           | false              | runs testing routine for push buttons                                                                                                     |
| DEBUG_WATER_LEVEL_SENSORS_ROUTINE    | false              | runs testing routine for water level sensors                                                                                              |
| DEBUG_WATER_REPOSITION_PUMP_ROUTINE  | false              | runs testing routine for reposition pump                                                                                                  |
| DEBUG_COOLER_FAN_ROUTINE             | false              | runs testing routine for cooler fan                                                                                                       |



For information on test routines, checks the [video](https://youtu.be/3CjU-o5LTEI) (pt-BR).

# Home Assistant

The solution will be discoverable as MQTT device with:

## MQTT sensors

| Name                   | uid                                        | description                  |
|------------------------|--------------------------------------------|------------------------------|
| Tank Water Temperature | sensor.aquarioino_water_temperature_sensor | water temperature (celsius)  |
| Tank pH                | sensor.aquarioino_water_ph_sensor          | water pH                     |
| Air Temperature        | sensor.aquarioino_air_temperature_sensor   | air temperature (celsius)    |
| Humidity               | sensor.aquarioino_air_humidity_sensor      | air humidity (%)             |
| Atmospheric Pressure   | sensor.aquarioino_air_pressure_sensor      | atmospheric pressure (hPa)   |
| Tank State             | sensor.aquarioino_state_sensor             | running / off / pwc / manual |
| Weather Forecast       | sensor.aquarioino_weather_forecast_sensor  | local weather forecasting    |
| Tank Alarm             | sensor.aquarioino_alarm_sensor             | "ok" or the current alarm    |
| Tank Low Water Level   | binary_sensor.aquarioino_drain_low_level_sensor | "drain" water level sensor |
| Sump Low Water Level   | binary_sensor.aquarioino_sump_low_level_sensor  | "sump" water level sensor  |

**remark**: the *uid* column shows the entity identifiers. Home assistant may choose another *entity_id*, based on device and entity names.

## MQTT switches and buttons

| Name                 | uid                                      | description                                           |
|----------------------|------------------------------------------|-------------------------------------------------------|
| Tank Light           | light.aquarioino_lights                  | lights switch (on/off)                                |
| Tank Heater          | switch.aquarioino_heater_switch          | heater switch (on/off)                                |
| Tank Cooler          | switch.aquarioino_cooler_switch          | cooler switch (on/off)                                |
| Tank UV Filter       | switch.aquarioino_uv_filter_switch       | UV filter switch (on/off)                             |
| Tank Sump Pump       | switch.aquarioino_sump_pump_switch       | sump pump switch (on/off)                             |
| Tank Drain Pump      | switch.aquarioino_drain_pump_switch      | "drain" pump switch (on/off)                          |
| Tank Water Reposition Pump | switch.aquarioino_reposition_pump_switch | "water reposition" pump switch (on/off)         |
| Tank Timers          | switch.aquarioino_timers_switch          | timers switch (enables/disables timers)               |
| Tank Feeder          | switch.aquarioino_feeder_timers_switch   | feeder timers switch (enables/disables feeding)       |
| Tank Feed            | button.aquarioino_feed_button            | feed the fishes button                                |
| Tank Turn Off        | button.aquarioino_turn_off_button        | turn off button (press "restart" to go back)          |
| Tank Restart         | button.aquarioino_restart_button         | restart button                                        |
| Tank PWC             | button.aquarioino_pwc_button             | start automated partial water change (PWC) button     |
| Tank Manual Cleaning | button.aquarioino_manual_cleaning_button | "manual cleaning" button (press "restart" to go back) |
| Save Tank Setup      | button.aquarioino_save_button            | "save" configurations on EEPROM                       |



## MQTT configurations (numbers)

Temperatures are accepted from 10 to 32 celsius (TEMP_MIN and TEMP_MAX) and pH from 3 to 12.

| Name                 | uid                               | description                            |
|----------------------|-----------------------------------|----------------------------------------|
| Tank Temperature Max | number.aquarioino_temperature_max | high water temperature alarm (celsius) |
| Tank Temperature Min | number.aquarioino_temperature_min | low water temperature alarm (celsius)  |
| Tank pH Max          | number.aquarioino_ph_max          | high pH alarm                          |
| Tank pH Min          | number.aquarioino_ph_min          | low pH alarm                           |
| Tank Feeder Turns    | number.aquarioino_feeder_turns    | number of stepper motor feeder turns   |


## MQTT topics

- **aquarioino/state/f024afe632a4/avty_t**: sensors availability ("*online*" / "*offline*"), where *f024afe632a4* is the MAC address set on the sketch
- **aquarioino/cmd**: pushes commands to solution (up to 63 characters, or 52 on Wi-fi; not case sensitive)
  - "off": turn off the solution ("restart" to go back)
  - "restart": back to normal operation (also acknowledges failures and releases blocked pumps)
  - "pwc": starts the water partial change (PWC) routine (refused if a water level is low or a pump is blocked)
  - "manual": enter the "manual cleaning" state ("restart" to go back)
  - "feed": feeds the fishes
  - "turn on/off: [relay name]": turn on/off relay by name
    - relay name: "light", "heater", "filter", "cooler", "repo", "sump", "drain", "feed"
  - "enable/disable timers": enables/disables relay timers
  - "enable/disable feeder": enables/disables feeding timers
  - "relays on/off": turn on/off all relays   
  - "enable/disable timer: [timer id]": enables/disables timer by timer "id" (see "states" for gets "timer id", e.g., 4)
  - "add timer: [hh] [mm] [hh] [mm] [relay name]": adds new relay timer with parameters:
    - turn on hour [hh] (in range 0 to 23, e.g., 12)
    - turn on minute [mm] (in range 0 to 59, e.g., 30)
    - turn off hour [hh] (in range 0 to 23, e.g., 14)
    - turn off minute [mm] (in range 0 to 59, e.g., 00) - turn off may be on the next day, e.g., 20:00 to 05:00
    - relay name: "light", "heater", "filter", "cooler", "repo", "sump", "drain", "feed" (feeder timers ignores the turn off data and executes once at turn on data)
  - "update timer: [timer id] [hh] [mm] [hh] [mm]": updates relay timer by timer "id"
    - timer id: see "states" for gets "timer id" (e.g., 4)
    - turn on hour [hh] (in range 0 to 23, e.g., 12)
    - turn on minute [mm] (in range 0 to 59, e.g., 30)
    - turn off hour [hh] (in range 0 to 23, e.g., 14)
    - turn off minute [mm] (in range 0 to 59, e.g., 00)
  - "delete timer: [timer id]": delete timer by timer "id" (e.g. 4)
  - "delete all timers": deletes all relay timers (warning: all timers will be erased)
  - "default timers": sets default relay timers (i.e. timers "factory reset", warning: all timers will be erased)
  - "set temp max: [celsius]", "set temp min: [celsius]", "set ph max: [pH]", "set ph min: [pH]": changes the alarm bounds ("save" to keep it after a power loss)
  - "set feeder turns: [turns]": changes the number of stepper motor feeder turns
  - "time: [dd] [MM] [yyyy] [hh] [mm] [ss]": adjusts the clock (the same as **ha/datetime**)
  - "save": saves current configurations on EEPROM
  - "states": publishes internal states at topic **aquarioino/state** (see bellow)

- **aquarioino/state**: retrieves states as json, after the "states" command (values are *null* if the sensor is not available). Each measure has 4 values: current, "_max", "_min" and "_avg"
   ```json
        {
           "state": "running",
           "alarm": "ok",
           "timers_enabled": "on",
           "feeding_timers_enabled": "on",
           "feeder_turns": 1,
           "temp": 26.3, "temp_max": 29.3, "temp_min": 23.3, "temp_avg": 27.3,
           "ph": 6.8, "ph_max": 6.9, "ph_min": 6.7, "ph_avg": 6.8,
           "air_temp": 28.3, "air_temp_max": 31.3, "air_temp_min": 23.3, "air_temp_avg": 27.3,
           "humidity": 68.0, "humidity_max": 80.0, "humidity_min": 48.0, "humidity_avg": 71.0,
           "pressure": 1004.0, "pressure_max": 1010.0, "pressure_min": 1001.0, "pressure_avg": 1005.0,
           "altitude": 80.0, "altitude_max": 90.0, "altitude_min": 70.0, "altitude_avg": 80.0,
           "sealevel_pressure": 1013.0, "sealevel_pressure_max": 1015.0, "sealevel_pressure_min": 1010.0, "sealevel_pressure_avg": 1013.0,
           "relays": {
                "light": "on",
                "heater": "on",
                "filter": "off",
                "cooler": "off",
                "sump": "on",
                "repo": "off",
                "drain": "off",
                "feed": "off"
           },
           "timers": {
                "timer_00": {
                     "id": 0,
                     "enabled": "on",
                     "relay": "light",
                     "turn on": "06:00:00",
                     "turn off": "23:00:00"},
                "timer_01": {
                     "id": 1,
                     "enabled": "on",
                     "relay": "filter",
                     "turn on": "08:00:00",
                     "turn off": "15:00:00"},
                "timer_02": {
                     "id": 2,
                     "enabled": "on",
                     "relay": "feed",
                     "turn on": "07:00:00",
                     "turn off": "00:00:00"}
           }
        }
   ```

- **ha/datetime**: (optional) creates a automation on home assistant in order to synchronize data & time with the solution

```
           alias: MQTT date time sync
           description: "synchronize data & time on client MQTT devices"
           trigger:
             - platform: time_pattern
               minutes: /1
           condition: []
           action:
             - service: mqtt.publish
               data:
                 qos: "0"
                 retain: false
                 topic: ha/datetime
                 payload_template: "{{ now().timestamp() | timestamp_custom('%d %m %Y %H %M %S') }}"
           mode: single
```

### MQTT commands (ready to use)

The commands bellow use the *mosquitto* clients ([download](https://mosquitto.org/download/); on Debian / Ubuntu: `sudo apt install mosquitto-clients`). Replace *BROKER_IP*, *MQTT_USER* and *MQTT_PASS* by the same values set on the sketch (without user and password on the broker, removes `-u` and `-P`).

Watch everything that the solution publishes (keep it running on another terminal):

```
mosquitto_sub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t "aquarioino/#" -v
```

Operation:

```
mosquitto_pub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t aquarioino/cmd -m "states"
mosquitto_pub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t aquarioino/cmd -m "feed"
mosquitto_pub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t aquarioino/cmd -m "pwc"
mosquitto_pub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t aquarioino/cmd -m "manual"
mosquitto_pub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t aquarioino/cmd -m "off"
mosquitto_pub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t aquarioino/cmd -m "restart"
```

Relays ("light", "heater", "filter", "cooler", "repo", "sump", "drain" and "feed"):

```
mosquitto_pub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t aquarioino/cmd -m "turn on: light"
mosquitto_pub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t aquarioino/cmd -m "turn off: light"
mosquitto_pub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t aquarioino/cmd -m "relays off"
```

**[IMPORTANT]** "relays on" also turns on the "drain" and "water reposition" pumps: use it only for testing, with someone near the tank.

Timers (they are saved on EEPROM automatically; the "timer id" is shown by the "states" command):

```
mosquitto_pub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t aquarioino/cmd -m "add timer: 08 00 18 30 light"
mosquitto_pub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t aquarioino/cmd -m "add timer: 12 00 00 00 feed"
mosquitto_pub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t aquarioino/cmd -m "update timer: 4 09 00 17 00"
mosquitto_pub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t aquarioino/cmd -m "disable timer: 4"
mosquitto_pub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t aquarioino/cmd -m "enable timer: 4"
mosquitto_pub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t aquarioino/cmd -m "delete timer: 4"
mosquitto_pub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t aquarioino/cmd -m "disable timers"
mosquitto_pub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t aquarioino/cmd -m "enable timers"
mosquitto_pub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t aquarioino/cmd -m "disable feeder"
mosquitto_pub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t aquarioino/cmd -m "enable feeder"
mosquitto_pub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t aquarioino/cmd -m "default timers"
```

Alarm bounds and feeder turns (also available as home assistant [numbers](#mqtt-configurations-numbers)) need to be saved in order to survive a power loss:

```
mosquitto_pub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t aquarioino/cmd -m "set temp max: 29.5"
mosquitto_pub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t aquarioino/cmd -m "save"
```

Clock adjustment by hand (*day month year hour minute second*), if there is no home assistant [automation](#mqtt-topics) for it:

```
mosquitto_pub -h BROKER_IP -u MQTT_USER -P MQTT_PASS -t ha/datetime -m "31 12 2026 23 59 00"
```

**[IMPORTANT]** never publish commands with the "*retain*" flag (`-r`): the broker would send them again at each reconnection, and that may turn on a pump by itself.

## Voice commands (Google Home)

Voice commands work through home assistant: nothing changes on the sketches (neither on [LAN nor on Wi-fi](#lan-or-wi-fi)).

**[IMPORTANT]** expose **only** the entities of this table. A misunderstood sentence should never turn on a pump, change the heater or start a partial water change (PWC): do not expose the other switches, buttons and numbers.

| Entity                 | Type   | What to say (example)                                 |
|------------------------|--------|-------------------------------------------------------|
| Tank Light             | light  | "Hey Google, turn on the Tank Light"                  |
| Tank Water Temperature | sensor | "Hey Google, what is the Tank Water Temperature?"     |
| Air Temperature        | sensor | "Hey Google, what is the Air Temperature?"            |
| Humidity               | sensor | "Hey Google, what is the Humidity?"                   |
| Tank Feed              | button | "Hey Google, activate Tank Feed" (buttons are scenes) |

  - Each "Tank Feed" command feeds the fishes: if Google does not answer, look at the feeder before repeating it.
  - Do not mistake "Tank Feed" (feeds now) for "Tank Feeder" (enables/disables the feeding timers), which should not be exposed.
  - "Turn off all the lights" also turns off the aquarium: see [who controls the relays](#who-controls-the-relays).
  - pH and alarms are not supported by Google Home: check them on home assistant.

### Option 1: Home Assistant Link (easier, paid after the free trial)

  1. Connect home assistant to Google Home: see [Home Assistant Link](https://www.home-assistant.io/link/).
  2. On "*Settings*" -> "*Voice assistants*", keep "*Expose new entities*" turned **off** on the Google Home card.
  3. On the same card, select the number of exposed entities, then "*Expose entities*", and choose only the 5 entities above.
  4. Say "Hey Google, sync my devices".

### Option 2: manual setup (no subscription)

It requires a Google project and access to your home assistant from the internet (HTTPS): follow the [official guide](https://www.home-assistant.io/integrations/google_assistant/). Then use on *configuration.yaml*:

```yaml
google_assistant:
  project_id: YOUR_PROJECT_ID
  service_account: !include SERVICE_ACCOUNT.json
  report_state: true
  expose_by_default: false        # [IMPORTANT] the default is true: it would expose the pumps and the heater!
  entity_config:
    light.aquarioino_lights:
      name: Tank Light
      expose: true
    sensor.aquarioino_water_temperature_sensor:
      name: Tank Water Temperature
      expose: true
    sensor.aquarioino_air_temperature_sensor:
      name: Air Temperature
      expose: true
    sensor.aquarioino_air_humidity_sensor:
      name: Humidity
      expose: true
    button.aquarioino_feed_button:
      name: Tank Feed
      expose: true
```

Home assistant may have chosen other entity ids: check them on "*Settings*" -> "*Devices & services*" -> "*Entities*". Restart home assistant, and say "Hey Google, sync my devices".

**[IMPORTANT]** *SERVICE_ACCOUNT.json* is a password: never publish it.

### Checking

On the Google Home app, no pump, heater, timer or "Tank PWC" should be listed. If one of them is there, stop exposing it before using the voice commands.

## Circuit wiring

### Arduino (Mega 2560 pro mini)

| group            | macro                                | pin (default) | connection                                                                                               | 
|------------------|--------------------------------------|---------------|----------------------------------------------------------------------------------------------------------|
| LCD              | LCD_PIN_RS                           | 12            | LCD pin 4 (see LCD connections bellow)                                                                   |
|                  | LCD_PIN_ENABLED                      | 11            | LCD pin 6 (see LCD connections bellow)                                                                   |
|                  | LCD_PIN_D4                           | 5             | LCD pin 11 (see LCD connections bellow)                                                                  |
|                  | LCD_PIN_D5                           | 4             | LCD pin 12 (see LCD connections bellow)                                                                  |
|                  | LCD_PIN_D6                           | 3             | LCD pin 13 (see LCD connections bellow)                                                                  |
|                  | LCD_PIN_D7                           | 2             | LCD pin 14 (see LCD connections bellow)                                                                  |
| Relay            | RELAY_HEATER_PIN                     | 22            | heater relay pin (normally open, from 110vac to case power plug)                                         |
|                  | RELAY_LIGHTS_PIN                     | 19            | lights relay pin - **33 on Wi-fi** (normally open, from 110vac to case power plug)                                         |
|                  | RELAY_FILTER_UV_PIN                  | 18            | UV filter relay pin - **34 on Wi-fi** (normally open, from 110vac to case power plug)                                      |
|                  | RELAY_SUMP_PUMP_PIN                  | 17            | sump pump relay pin (normally open, from 110vac to case power plug)                                      |
|                  | RELAY_DRAIN_PUMP_PIN                 | 16            | "drain" pump relay pin (normally open, from 110vac to case power plug)                                   |
|                  | RELAY_WATER_REPOSITION_PUMP_PIN      | 13            | water reposition pump relay pin (normally open, from 12vdc power source to water reposition pump)        |
|                  | RELAY_COOLER_FAN_PIN                 | 14            | cooler relay pin (normally open, 12vdc power source into cooler fan terminal)                            |
|                  | RELAY_FEEDER_PIN                     | 15            | feeder relay pin (normally open, to boch terminal of external feeder 'feed' push button)                 |
| Water Level      | DRAIN_WATER_LOW_LEVEL_SENSOR_PIN     | 23            | "drain" water level sensor terminal 1 and 10k olhms resistor to Gnd (pull-down); sensor terminal 2 to 5v    |
|                  | SUMP_WATER_LOW_LEVEL_SENSOR_PIN      | 24            | "sump" water level sensor terminal 1 and 10k olhms resistor to Gnd (pull-down); sensor terminal 2 to 5v     |
| Sensors          | WATER_TEMPERATURE_SENSOR_DS18B20_PIN | 7             | sensor DS18B20 (digital) - see all sensor connections bellow                                              |
|                  | AIR_TEMPERATURE_SENSOR_DHT11_PIN     | 8             | sensor DHT11   (digital) - see all sensor connections bellow                                              |
|                  | (I2C - SDA, fixed)                   | 20            | sensor BMP180 and clock DS3231 (I2C) - see all sensor connections bellow                          |
|                  | (I2C - SCL, fixed)                   | 21            | sensor BMP180 and clock DS3231 (I2C) - see all sensor connections bellow                          |
|                  | WATER_PH_SENSOR_PH450C_PIN           | A6            | sensor Ph4502c (analog) - see all sensor connections bellow                                              |
| Buttons and leds | PUSH_BUTTON_TURN_OFF_PIN             | 25            | tactile button (other terminal to Gnd, internal pull-up): turn off button        |
|                  | PUSH_BUTTON_RESTART_PIN              | 26            | tactile button (other terminal to Gnd, internal pull-up): restart button         |
|                  | PUSH_BUTTON_LIGHTS_PIN               | 27            | tactile button (other terminal to Gnd, internal pull-up): turn on lights button  |
|                  | PUSH_BUTTON_PWC_ROUTINE_PIN          | 28            | tactile button (other terminal to Gnd, internal pull-up): pwc button             |
|                  | PUSH_BUTTON_MANUAL_CLEANING_PIN      | 39            | tactile button (other terminal to Gnd, internal pull-up): manual cleaning button |
|                  | PUSH_BUTTON_FEEDING_PIN              | 30            | tactile button (other terminal to Gnd, internal pull-up): manual feeding button  | 
| Stepper motor    | STEPPER_MOTOR_STEP_PIN               | 31            | stepper motor driver "STEP" (only if FEEDING_AS_PUSH_BUTTON is false)                                    |
|                  | STEPPER_MOTOR_DIRECTION_PIN          | 32            | stepper motor driver "DIR" (only if FEEDING_AS_PUSH_BUTTON is false)                                     |
| Ethernet         | ETHERNETMODULE_PIN_CS                | 10            | ENC28J60 "CS" - see ethernet connections bellow                                                          |
| Wi-fi module     | (Serial1 - TX1, fixed)               | 18            | ESP32 GPIO 16, by a voltage divider (Wi-fi only) - see [wi-fi module wiring](#wi-fi-module-wiring) |
|                  | (Serial1 - RX1, fixed)               | 19            | ESP32 GPIO 17 (Wi-fi only) - see [wi-fi module wiring](#wi-fi-module-wiring) |

 
### LCD pin outs
| Pin | Connection                                                             |
|-----|------------------------------------------------------------------------|
| 1   | Gnd                                                                    |
| 2   | 5v                                                                     |
| 3   | 10k ohm potentiometer middle pin (the other two pins go to 5v and Gnd) |
| 4   | Arduino Pin 12                                                         |                                                           
| 5   | Gnd                                                                    |
| 6   | Arduino Pin 11                                                         |                                                           
| 7   | no connection                                                          |                                                         
| 8   | no connection                                                          |                                                         
| 9   | no connection                                                          |                                                         
| 10  | no connection                                                          |                                                         
| 11  | Arduino Pin 5                                                          |                                                          
| 12  | Arduino Pin 4                                                          |                                                           
| 13  | Arduino Pin 3                                                          |                                                          
| 14  | Arduino Pin 2                                                          |                                                          
| 15  | 5v                                                                     |                                                                     
| 16  | Tactile button (other side of tack button goes to Gnd)                 |                 

### Real time clock (RTC DS3231)

| Pin      | Connection     |
|----------|----------------|
| 1 (SCL)  | Arduino Pin 21 |
| 2 (SDA)  | Arduino Pin 20 |
| 3 (vcc)  | 5v             |
| 4 (gnd)  | Gnd            | 

### Water temperature sensor (DS18B20)

| Pin     | Connection                                              |
|---------|---------------------------------------------------------|
| VCC     | Arduino 5v, plus a 4.7K resistor going from VCC to Data |
| Data    | Arduino Pin 7                                           |
| GND     | Arduino Gnd                                             |                                            

### Air temperature sensor (DHT11)

| Pin | Connection                       |
|----|-----------------------------------|
| 1  | 5v and 10k ohm resistor           |
| 2  | Arduino Pin8 and 10k ohm resistor |
| 3  | no connection                     |
| 4  | Gnd                               |

### Air pressure sensor (BMP180)

| Pin | Connection                         |
|-----|------------------------------------|
| VIN | 5v (3.3v if there is no regulator) |
| GND | Gnd                                |
| SCL | Arduino Pin 21                     |
| SDA | Arduino Pin 20                     |

### Water pH sensor (PH4502C)

| Pin       | Connection     |
|-----------|----------------|
| V+        | 5v             |
| G (both)  | Gnd            |
| Po        | Arduino Pin A6 |
| Do and To | no connection  |

### Ethernet module (ENC28J60)

LAN only. For the ESP32, see [wi-fi module wiring](#wi-fi-module-wiring).

| Pin      | Connection                                                       |
|----------|------------------------------------------------------------------|
| VCC      | 3.3v (or 5v, only if the module has its own regulator)           |
| GND      | Gnd                                                              |
| SI       | Arduino Pin 51 (MOSI)                                            |
| SO       | Arduino Pin 50 (MISO)                                            |
| SCK      | Arduino Pin 52                                                   |
| CS       | Arduino Pin 10                                                   |
| INT, RST | no connection                                                    |

## Development

The main loop never waits: each job (water levels, clock, sensors, display, network) runs on its own period, so all of them seem to run at the same time (cooperative multitasking). The exceptions are short and known: the feeder pulse (~0.3 s) and the network connection (some seconds, never while the "drain" or "water reposition" pumps are running). Please, do not use *delay* on new features.

On Wi-fi, the Mega and the ESP32 exchange text lines (*[content]\*[CRC-8]*): the Mega sends its values when they change (and all of them each 10 s), and the ESP32 sends one command at a time and waits for its answer. See the [design](https://github.com/fortalbrz/aquarioino/blob/main/docs/superpowers/specs/2026-12-25-wifi-module-design.md).

The sketches (also *betta.ino* and *wellspring.ino*) can be tested without hardware: [tests/host](https://github.com/fortalbrz/aquarioino/tree/main/tests/host) runs the real code on a computer, with simulated sensors, pumps, water and clock. It only requires [uv](https://docs.astral.sh/uv/):

```
uv run tests/host/run.py
```

All sketches are also compiled (with several configuration flags) by GitHub Actions at each pull request.

## Furthermore

#### Default timers (basic timers - without home assistant integration)

Timers and alarms can be programmed (number entities and/or home assistant command topic) and stored at EEPROM, however, default values will be saved otherwise (change that if required for standalone use):

| macro                        | value (default) | description                                         |
|------------------------------|-----------------|-----------------------------------------------------|
| DEFAULT_ALARM_BOUND_TEMP_MAX | 29.1            | maximum water temperature in Celsius (alarm/cooler) |
| DEFAULT_ALARM_BOUND_TEMP_MIN | 26.0            | minimum water temperature in Celsius (alarm)        |
| DEFAULT_ALARM_BOUND_PH_MAX   | 8.9             | maximum Ph (alarm)                                  |
| DEFAULT_ALARM_BOUND_PH_MIN   | 7.5             | minimum Ph (alarm)                                  |
| DEFAULT_TIMER_LIGHT_ON       | 6               | light turn on time (hour of the day)                |               
| DEFAULT_TIMER_LIGHT_OFF      | 23              | light turn off time (hour of the day)               |
| DEFAULT_TIMER_UV_ON          | 8               | UV filter turn on time (hour of the day)            |
| DEFAULT_TIMER_UV_OFF         | 15              | UV filter turn off time (hour of the day)           |
| DEFAULT_TIMER_FEED_1         | 7               | 1st Feeding time (hour of the day)                  |
| DEFAULT_TIMER_FEED_2         | 12              | 2nd Feeding time (hour of the day)                  |
| DEFAULT_TIMER_FEED_3         | 18              | 3th Feeding time (hour of the day)                  |


#### Other Arduino/Home Assistant projects
  
   - [fortalbrz/fluxoino](https://github.com/fortalbrz/fluxoino): automated robot to prevent water leakages with arduino and home assistant
   - [fortalbrz/gardenino](https://github.com/fortalbrz/gardenino): automated garden robot with arduino and home assistant


## Author

- **[Jorge Albuquerque](mailto:quantamentalguy@gmail.com)**, Ph.D. [[LinkedIn](https://www.linkedin.com/in/jorgealbuquerque)] [[X](https://x.com/quantamentalguy)]
- GitHub: [fortalbrz/aquarioino](https://github.com/fortalbrz/aquarioino)


## License

This repository is licensed by type of file:

- **Source code** (including scripts, tests, build, CI and configuration files, and the code snippets in the documentation):
  [Apache License 2.0](LICENSE-APACHE).
- **Everything else** (documentation, texts, diagrams and images):
  [Creative Commons Attribution 4.0 International (CC BY 4.0)](LICENSE-CC-BY).

When you reuse or redistribute this project, keep the copyright notices, the [NOTICE](NOTICE) file and the attribution
to the author with a link to this repository. [REUSE.toml](REUSE.toml) maps every file to its license.

---
 2023 - 2026 - Jorge Albuquerque (jorgealbuquerque@gmail.com)
