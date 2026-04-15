#pragma once

#include <Arduino.h>
#include <Wire.h>

#include "board_pins.h"

struct TouchPoint {
  uint16_t x = 0;
  uint16_t y = 0;
};

class Ft6336Touch {
 public:
  bool begin(uint8_t sdaPin,
             uint8_t sclPin,
             int8_t rstPin = -1,
             int8_t intPin = -1,
             uint32_t i2cFreq = 400000,
             bool useIntGate = false) {
    sdaPin_ = sdaPin;
    sclPin_ = sclPin;
    i2cFreq_ = i2cFreq;
    rstPin_ = rstPin;
    intPin_ = intPin;
    useIntGate_ = useIntGate;

    if (rstPin_ >= 0) {
      pinMode(rstPin_, OUTPUT);
      digitalWrite(rstPin_, LOW);
      delay(16);
      digitalWrite(rstPin_, HIGH);
      delay(80);
    }

    if (intPin_ >= 0) {
      pinMode(intPin_, INPUT);
    }

    wire_ = &Wire;
    wire_->begin(sdaPin_, sclPin_, i2cFreq_);
    wire_->setTimeOut(20);
    delay(8);

    for (uint8_t attempt = 0; attempt < 6; ++attempt) {
      if (probeDevice()) {
        return true;
      }
      delay(12);
      wire_->begin(sdaPin_, sclPin_, i2cFreq_);
    }
    return false;
  }

  bool readPoint(TouchPoint& point) {
    if (!wire_) {
      return false;
    }

    if (useIntGate_ && intPin_ >= 0 && digitalRead(intPin_) == HIGH) {
      return false;
    }

    uint8_t data[5] = {0};
    if (!readRegisters(0x02, data, sizeof(data))) {
      return false;
    }

    const uint8_t touchCount = data[0] & 0x0F;
    if (touchCount == 0) {
      return false;
    }

    point.x = static_cast<uint16_t>(((data[1] & 0x0F) << 8) | data[2]);
    point.y = static_cast<uint16_t>(((data[3] & 0x0F) << 8) | data[4]);
    return true;
  }

 private:
  bool probeDevice() {
    wire_->beginTransmission(FT6336_I2C_ADDR);
    return wire_->endTransmission() == 0;
  }

  bool readRegisters(uint8_t startReg, uint8_t* buffer, size_t len) {
    if (!wire_ || buffer == nullptr || len == 0) {
      return false;
    }

    for (uint8_t attempt = 0; attempt < 3; ++attempt) {
      wire_->beginTransmission(FT6336_I2C_ADDR);
      wire_->write(startReg);
      const uint8_t txStatus = wire_->endTransmission(false);
      if (txStatus != 0) {
        delay(1);
        if (attempt == 1) {
          wire_->begin(sdaPin_, sclPin_, i2cFreq_);
        }
        continue;
      }

      const uint8_t received =
          wire_->requestFrom(static_cast<int>(FT6336_I2C_ADDR), static_cast<int>(len));
      if (received == len) {
        for (size_t i = 0; i < len; ++i) {
          buffer[i] = wire_->read();
        }
        return true;
      }

      while (wire_->available()) {
        (void)wire_->read();
      }
      delay(1);
      if (attempt == 1) {
        wire_->begin(sdaPin_, sclPin_, i2cFreq_);
      }
    }
    return false;
  }

  TwoWire* wire_ = nullptr;
  uint8_t sdaPin_ = 0;
  uint8_t sclPin_ = 0;
  uint32_t i2cFreq_ = 400000;
  int8_t rstPin_ = -1;
  int8_t intPin_ = -1;
  bool useIntGate_ = false;
};
