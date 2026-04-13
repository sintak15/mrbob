#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\build-sr-en\\sketch\\build-sr-meter\\sketch\\es8311_codec.h"
#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\build-sr-meter\\sketch\\es8311_codec.h"
#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\es8311_codec.h"
#pragma once

#include <Arduino.h>
#include <Wire.h>

class Es8311Codec {
 public:
  bool begin(TwoWire& wire, uint8_t address = 0x18) {
    wire_ = &wire;
    address_ = address;
    return detectChip();
  }

  bool initFor16kCapture() {
    if (!wire_) {
      return false;
    }

    if (!writeReg(0x00, 0x1F)) {
      return false;
    }
    delay(20);

    return writeReg(0x00, 0x00) &&
           writeReg(0x00, 0x80) &&
           writeReg(0x01, 0x3F) &&
           writeReg(0x02, 0x48) &&
           writeReg(0x03, 0x10) &&
           writeReg(0x04, 0x10) &&
           writeReg(0x05, 0x00) &&
           writeReg(0x06, 0x03) &&
           writeReg(0x07, 0x00) &&
           writeReg(0x08, 0xFF) &&
           writeReg(0x09, 0x0C) &&
           writeReg(0x0A, 0x0C) &&
           writeReg(0x0D, 0x01) &&
           writeReg(0x0E, 0x02) &&
           writeReg(0x12, 0x00) &&
           writeReg(0x13, 0x10) &&
           writeReg(0x31, 0x00) &&
           writeReg(0x32, 0xD0) &&
           writeReg(0x17, 0xC8) &&
           writeReg(0x1C, 0x6A) &&
           writeReg(0x37, 0x08) &&
           writeReg(0x44, 0x00) &&
           writeReg(0x45, 0x00) &&
           writeReg(0x14, 0x1A);
  }

  bool setMicGainDb(uint8_t gainDb) {
    uint8_t regValue = 0x00;
    if (gainDb >= 42) {
      regValue = 0x07;
    } else {
      regValue = gainDb / 6;
    }
    return writeReg(0x16, regValue);
  }

 private:
  bool detectChip() {
    uint8_t chipIdHi = 0;
    uint8_t chipIdLo = 0;
    return readReg(0xFD, chipIdHi) && readReg(0xFE, chipIdLo);
  }

  bool writeReg(uint8_t reg, uint8_t value) {
    wire_->beginTransmission(address_);
    wire_->write(reg);
    wire_->write(value);
    return wire_->endTransmission() == 0;
  }

  bool readReg(uint8_t reg, uint8_t& value) {
    wire_->beginTransmission(address_);
    wire_->write(reg);
    if (wire_->endTransmission(false) != 0) {
      return false;
    }
    if (wire_->requestFrom(static_cast<int>(address_), 1) != 1) {
      return false;
    }
    value = wire_->read();
    return true;
  }

  TwoWire* wire_ = nullptr;
  uint8_t address_ = 0x18;
};
