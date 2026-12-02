#pragma once

// 4 signal wires from EMOS 2801-OT REV:5:
//   MCU TX = thermostat MCU output  (bottom pad of resistor 103)
//   OT  TX = boiler bus TX driver   (lifted side of resistor 103 -> :L7 base)
//   MCU RX = thermostat MCU input   (bottom pad of resistor 392, pull-up on PCB)
//   OT  RX = boiler bus RX opto     (lifted Pin 4 of EL 357N)

#if defined(NRF52840_XXAA) || defined(ARDUINO_SEEED_XIAO_NRF52840)
  // Seeed Studio XIAO nRF52840
  #define PIN_THERM_TX   D0  // MCU TX (pin 1)
  #define PIN_BOILER_TX  D1  // OT  TX (pin 2)
  #define PIN_THERM_RX   D2  // MCU RX (pin 3)
  #define PIN_BOILER_RX  D3  // OT  RX (pin 4)
#elif defined(CONFIG_IDF_TARGET_ESP32C3) || defined(CONFIG_IDF_TARGET_ESP32S3)
  #define PIN_THERM_TX   4   // MCU TX
  #define PIN_BOILER_TX  5   // OT  TX
  #define PIN_THERM_RX   6   // MCU RX
  #define PIN_BOILER_RX  7   // OT  RX
#else
  // ESP32-WROOM
  #define PIN_THERM_TX   18  // MCU TX (GPIO 18)
  #define PIN_BOILER_TX  19  // OT  TX (GPIO 19)
  #define PIN_THERM_RX   21  // MCU RX (GPIO 21)
  #define PIN_BOILER_RX  22  // OT  RX (GPIO 22)
#endif
