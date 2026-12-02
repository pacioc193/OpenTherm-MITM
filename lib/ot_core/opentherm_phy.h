#pragma once

#include <stdint.h>

// Portable Manchester 1 kHz (500 us half-bit) decoder & encoder for OpenTherm.
// Works on both ESP32 and nRF52 with zero platform dependencies.

struct ManchesterRx {
  volatile bool     frameReady = false;
  volatile uint32_t lastFrame  = 0;
  volatile uint32_t frameCount = 0;

  // Internal state
  volatile uint8_t  state      = 0; // 0=idle, 1=receiving
  volatile uint8_t  bitCount   = 0;
  volatile uint64_t shiftReg   = 0;
  volatile uint32_t lastEdgeUs = 0;
  volatile bool     halfStep   = false;
  bool              invert     = false;

  void reset() {
    state = 0;
    bitCount = 0;
    shiftReg = 0;
    halfStep = false;
  }

  // Call from GPIO CHANGE interrupt on each pin transition
  void onEdge(bool rawLevel, uint32_t nowUs) {
    bool level = invert ? !rawLevel : rawLevel;
    uint32_t dt = nowUs - lastEdgeUs;
    lastEdgeUs = nowUs;

    // Idle gap (> 2 ms) starts a new frame on rising edge (start bit = 1: HIGH -> LOW)
    if (state == 0 || dt > 2500) {
      if (level) {
        state = 1;
        bitCount = 0;
        shiftReg = 0;
        halfStep = true; // Next mid-bit edge will be the falling edge of start bit '1'
      } else {
        state = 0;
      }
      return;
    }

    // Classify pulse width: ~500 us = half bit, ~1000 us = full bit
    bool isHalf = (dt >= 300 && dt <= 720);
    bool isFull = (dt > 720 && dt <= 1300);
    if (!isHalf && !isFull) {
      reset();
      return;
    }

    if (isHalf) {
      if (!halfStep) {
        halfStep = true;
        return; // Boundary edge, wait for mid-bit edge
      }
      halfStep = false;
    } else {
      // Full-bit jump (1000 us) only happens from mid-bit to mid-bit (when halfStep == false)
      if (halfStep) {
        reset();
        return;
      }
    }

    // Mid-bit transition: falling (level==false) = '1', rising (level==true) = '0'
    uint8_t bit = level ? 0 : 1;
    shiftReg = (shiftReg << 1) | bit;
    bitCount++;

    // Complete OpenTherm packet = 34 bits: [start=1][32-bit frame][stop=1]
    if (bitCount == 34) {
      uint8_t startBit = (uint8_t)((shiftReg >> 33) & 1U);
      uint8_t stopBit  = (uint8_t)(shiftReg & 1U);
      if (startBit == 1 && stopBit == 1) {
        lastFrame = (uint32_t)((shiftReg >> 1) & 0xFFFFFFFFUL);
        frameReady = true;
        frameCount++;
      }
      reset();
    }
  }

  bool popFrame(uint32_t& out) {
    if (!frameReady) return false;
    out = lastFrame;
    frameReady = false;
    return true;
  }
};

// Send one 34-bit OpenTherm Manchester packet (1 start + 32 data + 1 stop).
// Takes ~34 ms. Uses board-provided writePin and delayUs callbacks.
static inline void otSendManchester(uint32_t frame32,
                                    bool idleHigh,
                                    bool invert,
                                    void (*writePin)(bool),
                                    void (*delayUs)(uint32_t)) {
  auto putBit = [&](bool bit) {
    // Active-high OpenTherm: '1' = HIGH then LOW, '0' = LOW then HIGH
    bool first  = invert ? !bit : bit;
    bool second = !first;
    writePin(first);
    delayUs(500);
    writePin(second);
    delayUs(500);
  };

  putBit(true); // Start bit
  for (int i = 31; i >= 0; i--) {
    putBit(((frame32 >> i) & 1UL) != 0);
  }
  putBit(true); // Stop bit

  writePin(idleHigh);
}
