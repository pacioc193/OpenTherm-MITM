#pragma once

#include <stdint.h>

// Portable OpenTherm pass-through / MITM core.
// No ESP32 or Arduino dependencies: works the same on ESP32 and nRF52.
struct OpenThermPins {
  bool (*readThermostatTx)();
  void (*writeBoilerTx)(bool level);
  bool (*readBoilerRx)();
  void (*writeThermostatRx)(bool level); // open-drain: true = release, false = pull low
};

struct OpenThermMitm {
  OpenThermPins pins;
  volatile bool passthrough = true;
  volatile uint32_t thermostatEdges = 0;
  volatile uint32_t boilerEdges = 0;

  void start() {
    pins.writeBoilerTx(pins.readThermostatTx());
    pins.writeThermostatRx(pins.readBoilerRx());
  }

  void onThermostatTxChange() {
    thermostatEdges++;
    if (passthrough) {
      pins.writeBoilerTx(pins.readThermostatTx());
    }
  }

  void onBoilerRxChange() {
    boilerEdges++;
    if (passthrough) {
      pins.writeThermostatRx(pins.readBoilerRx());
    }
  }
};
