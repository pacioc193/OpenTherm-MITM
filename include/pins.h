#pragma once

// 4 signal wires from EMOS 2801-OT REV:5
#if defined(CONFIG_IDF_TARGET_ESP32C3) || defined(CONFIG_IDF_TARGET_ESP32S3)
  #define PIN_THERM_TX   4   // A_MCU: bottom pad of resistor 103 (from thermostat MCU)
  #define PIN_BOILER_TX  5   // A_BUS: lifted side of resistor 103 (to transistor :L7)
  #define PIN_THERM_RX   6   // B_MCU: bottom pad of resistor 392 (to thermostat MCU)
  #define PIN_BOILER_RX  7   // B_BUS: lifted Pin 4 of optocoupler EL 357N
#else
  // Classic ESP32
  #define PIN_THERM_TX   18  // A_MCU: bottom pad of resistor 103 (from thermostat MCU)
  #define PIN_BOILER_TX  19  // A_BUS: lifted side of resistor 103 (to transistor :L7)
  #define PIN_THERM_RX   21  // B_MCU: bottom pad of resistor 392 (to thermostat MCU)
  #define PIN_BOILER_RX  22  // B_BUS: lifted Pin 4 of optocoupler EL 357N
#endif
