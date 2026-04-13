#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\rgb_led.h"
#pragma once

#include <Arduino.h>

#include "assistant_types.h"
#include "esp32-hal-rmt.h"

// Single WS2812 RGB LED driven via the ESP32 RMT peripheral.
// Call begin() once, then poll(state, nowMs) every loop iteration.
// Idle = dim white static, Listening = blue breathe, Thinking = yellow breathe,
// Speaking = cyan static, Recording = red static, Syncing = purple breathe,
// ErrorState = red blink, Booting = white fade-in.

class RgbLed {
 public:
  bool begin(int pin) {
    pin_ = pin;
    // 10 MHz clock → 100 ns per tick, suitable for WS2812 timing
    if (!rmtInit(pin_, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 10000000)) {
      return false;
    }
    ready_ = true;
    writeColor(0, 0, 0);
    return true;
  }

  void poll(AssistantState state, uint32_t nowMs) {
    if (!ready_) {
      return;
    }

    if (state != lastState_) {
      lastState_ = state;
      stateEnteredMs_ = nowMs;
    }

    // Throttle updates to 25 ms to avoid hammering RMT.
    if ((nowMs - lastWriteMs_) < 25) {
      return;
    }
    lastWriteMs_ = nowMs;

    uint8_t r = 0, g = 0, b = 0;
    colorForState(state, nowMs, r, g, b);
    writeColor(r, g, b);
  }

  void off() {
    if (!ready_) {
      return;
    }
    writeColor(0, 0, 0);
  }

 private:
  // WS2812B timing at 10 MHz (100 ns/tick):
  //   Bit 0: HIGH 400 ns (4 ticks), LOW 850 ns (9 ticks... round to 8 for margin)
  //   Bit 1: HIGH 800 ns (8 ticks), LOW 450 ns (5 ticks... round to 4 for margin)
  static constexpr uint8_t kT0H = 4;
  static constexpr uint8_t kT0L = 8;
  static constexpr uint8_t kT1H = 8;
  static constexpr uint8_t kT1L = 4;

  void colorForState(AssistantState state, uint32_t nowMs,
                     uint8_t& r, uint8_t& g, uint8_t& b) {
    const uint32_t elapsed = nowMs - stateEnteredMs_;

    switch (state) {
      case AssistantState::Booting: {
        // Fade from off to dim white over 1 s
        const uint8_t v = fadeIn(elapsed, 1000, 20);
        r = v; g = v; b = v;
        break;
      }
      case AssistantState::Idle:
        r = 8; g = 8; b = 8;  // dim white
        break;

      case AssistantState::Listening: {
        // Blue breathe, 1.8 s period
        const uint8_t v = breathe(nowMs, 1800, 12, 80);
        r = 0; g = 0; b = v;
        break;
      }
      case AssistantState::Thinking: {
        // Amber breathe, 1.2 s period
        const uint8_t v = breathe(nowMs, 1200, 10, 70);
        r = v; g = static_cast<uint8_t>(v / 3); b = 0;
        break;
      }
      case AssistantState::Speaking:
        r = 0; g = 40; b = 40;  // cyan
        break;

      case AssistantState::Recording:
        r = 60; g = 0; b = 0;   // red
        break;

      case AssistantState::Syncing: {
        // Purple breathe, 1.4 s period
        const uint8_t v = breathe(nowMs, 1400, 10, 70);
        r = static_cast<uint8_t>(v / 2); g = 0; b = v;
        break;
      }
      case AssistantState::ErrorState: {
        // Red blink, 300 ms on/off
        const bool on = ((nowMs / 300) % 2) == 0;
        r = on ? 60 : 0; g = 0; b = 0;
        break;
      }
    }
  }

  // Linear fade from 0 to peak over fadeMs, then holds.
  static uint8_t fadeIn(uint32_t elapsedMs, uint32_t fadeMs, uint8_t peak) {
    if (elapsedMs >= fadeMs) {
      return peak;
    }
    return static_cast<uint8_t>((static_cast<uint32_t>(peak) * elapsedMs) / fadeMs);
  }

  // Triangle-wave breathe between floor and peak on a fixed period.
  static uint8_t breathe(uint32_t nowMs, uint32_t periodMs,
                          uint8_t floor, uint8_t peak) {
    const uint32_t half = periodMs / 2;
    const uint32_t phase = nowMs % periodMs;
    const uint32_t tri = (phase < half)
                             ? (phase * 256) / half
                             : ((periodMs - phase) * 256) / half;
    const uint32_t range = peak > floor ? static_cast<uint32_t>(peak - floor) : 0;
    return static_cast<uint8_t>(floor + (range * tri) / 256);
  }

  // Encode one byte MSB-first into 8 rmt_data_t symbols (GRB order expected by caller).
  static void encodeByte(rmt_data_t* out, uint8_t byte) {
    for (int bit = 7; bit >= 0; --bit) {
      const int idx = 7 - bit;
      const bool isOne = (byte >> bit) & 1;
      out[idx].duration0 = isOne ? kT1H : kT0H;
      out[idx].level0    = 1;
      out[idx].duration1 = isOne ? kT1L : kT0L;
      out[idx].level1    = 0;
    }
  }

  void writeColor(uint8_t r, uint8_t g, uint8_t b) {
    if (r == lastR_ && g == lastG_ && b == lastB_) {
      return;
    }
    lastR_ = r; lastG_ = g; lastB_ = b;

    // WS2812 expects GRB byte order
    rmt_data_t symbols[24];
    encodeByte(symbols + 0,  g);
    encodeByte(symbols + 8,  r);
    encodeByte(symbols + 16, b);

    rmtWrite(pin_, symbols, 24, 20 /*timeout_ms*/);
  }

  int pin_ = -1;
  bool ready_ = false;
  AssistantState lastState_ = AssistantState::Booting;
  uint32_t stateEnteredMs_ = 0;
  uint32_t lastWriteMs_ = 0;
  uint8_t lastR_ = 1;  // non-zero so first writeColor always fires
  uint8_t lastG_ = 1;
  uint8_t lastB_ = 1;
};
