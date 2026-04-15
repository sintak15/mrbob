#pragma once

#include <Arduino.h>
#include <SPI.h>

#include "board_pins.h"

class DirectLcdSmoke {
 public:
  bool begin() {
    pinMode(PIN_TFT_BL, OUTPUT);
    digitalWrite(PIN_TFT_BL, HIGH);

    pinMode(PIN_TFT_CS, OUTPUT);
    pinMode(PIN_TFT_DC, OUTPUT);
    digitalWrite(PIN_TFT_CS, HIGH);
    digitalWrite(PIN_TFT_DC, HIGH);

#if PIN_TFT_RST >= 0
    pinMode(PIN_TFT_RST, OUTPUT);
    digitalWrite(PIN_TFT_RST, HIGH);
#endif

#if defined(HSPI)
    spi_ = new SPIClass(HSPI);
#else
    spi_ = &SPI;
#endif
    spi_->begin(PIN_TFT_SCLK, PIN_TFT_MISO, PIN_TFT_MOSI, PIN_TFT_CS);

    hardReset();
    initVendorSequence();
    ready_ = true;
    return true;
  }

  void poll(uint32_t nowMs) {
    if (!ready_) {
      return;
    }

    const uint32_t step = (nowMs / 1800U) % 6U;
    if (step == lastStep_) {
      return;
    }
    lastStep_ = step;

    uint16_t color = 0x0000;
    switch (step) {
      case 0:
        color = 0x0000;
        break;
      case 1:
        color = 0xF800;
        break;
      case 2:
        color = 0x07E0;
        break;
      case 3:
        color = 0x001F;
        break;
      case 4:
        color = 0xFFFF;
        break;
      default:
        color = 0x7BEF;
        break;
    }

    fillScreen(color);
    drawCrosshair(color ^ 0xFFFF);
  }

 private:
  static constexpr uint32_t kSpiHz = 10000000;

  void beginWrite() {
    spi_->beginTransaction(SPISettings(kSpiHz, MSBFIRST, SPI_MODE0));
    digitalWrite(PIN_TFT_CS, LOW);
  }

  void endWrite() {
    digitalWrite(PIN_TFT_CS, HIGH);
    spi_->endTransaction();
  }

  void writeCommand(uint8_t command) {
    beginWrite();
    digitalWrite(PIN_TFT_DC, LOW);
    spi_->transfer(command);
    digitalWrite(PIN_TFT_DC, HIGH);
    endWrite();
  }

  void writeCommand(uint8_t command, const uint8_t* data, size_t count) {
    beginWrite();
    digitalWrite(PIN_TFT_DC, LOW);
    spi_->transfer(command);
    digitalWrite(PIN_TFT_DC, HIGH);
    for (size_t i = 0; i < count; ++i) {
      spi_->transfer(data[i]);
    }
    endWrite();
  }

  void writeColorBurst(uint16_t color, uint32_t count) {
    uint8_t burst[64];
    for (size_t i = 0; i < sizeof(burst); i += 2) {
      burst[i] = static_cast<uint8_t>(color >> 8);
      burst[i + 1] = static_cast<uint8_t>(color & 0xFF);
    }

    beginWrite();
    digitalWrite(PIN_TFT_DC, LOW);
    spi_->transfer(0x2C);
    digitalWrite(PIN_TFT_DC, HIGH);
    while (count > 0) {
      const uint32_t chunkPixels = count > 32 ? 32 : count;
      spi_->writeBytes(burst, chunkPixels * 2);
      count -= chunkPixels;
    }
    endWrite();
  }

  void setAddrWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
    uint8_t data[4];

    data[0] = static_cast<uint8_t>(x0 >> 8);
    data[1] = static_cast<uint8_t>(x0 & 0xFF);
    data[2] = static_cast<uint8_t>(x1 >> 8);
    data[3] = static_cast<uint8_t>(x1 & 0xFF);
    writeCommand(0x2A, data, 4);

    data[0] = static_cast<uint8_t>(y0 >> 8);
    data[1] = static_cast<uint8_t>(y0 & 0xFF);
    data[2] = static_cast<uint8_t>(y1 >> 8);
    data[3] = static_cast<uint8_t>(y1 & 0xFF);
    writeCommand(0x2B, data, 4);
  }

  void fillScreen(uint16_t color) {
    setAddrWindow(0, 0, 239, 319);
    writeColorBurst(color, 240UL * 320UL);
  }

  void drawCrosshair(uint16_t color) {
    setAddrWindow(0, 159, 239, 160);
    writeColorBurst(color, 240UL * 2UL);
    setAddrWindow(119, 0, 120, 319);
    writeColorBurst(color, 320UL * 2UL);
  }

  void hardReset() {
#if PIN_TFT_RST >= 0
    digitalWrite(PIN_TFT_RST, HIGH);
    delay(50);
    digitalWrite(PIN_TFT_RST, LOW);
    delay(120);
    digitalWrite(PIN_TFT_RST, HIGH);
    delay(50);
#else
    delay(120);
#endif
  }

  void initVendorSequence() {
    static const uint8_t cmdCF[] = {0x00, 0xC1, 0x30};
    static const uint8_t cmdED[] = {0x64, 0x03, 0x12, 0x81};
    static const uint8_t cmdE8[] = {0x85, 0x00, 0x78};
    static const uint8_t cmdCB[] = {0x39, 0x2C, 0x00, 0x34, 0x02};
    static const uint8_t cmdEA[] = {0x00, 0x00};
    static const uint8_t cmdC5[] = {0x22, 0x35};
    static const uint8_t cmdB6[] = {0x0A, 0xA2};
    static const uint8_t cmdF6[] = {0x01, 0x30};
    static const uint8_t cmdB1[] = {0x00, 0x1B};
    static const uint8_t gammaP[] = {
        0x0F, 0x35, 0x31, 0x0B, 0x0E, 0x06, 0x49, 0xA7,
        0x33, 0x07, 0x0F, 0x03, 0x0C, 0x0A, 0x00};
    static const uint8_t gammaN[] = {
        0x00, 0x0A, 0x0F, 0x04, 0x11, 0x08, 0x36, 0x58,
        0x4D, 0x07, 0x10, 0x0C, 0x32, 0x34, 0x0F};

    writeCommand(0xCF, cmdCF, sizeof(cmdCF));
    writeCommand(0xED, cmdED, sizeof(cmdED));
    writeCommand(0xE8, cmdE8, sizeof(cmdE8));
    writeCommand(0xCB, cmdCB, sizeof(cmdCB));
    writeCommand(0xF7, reinterpret_cast<const uint8_t*>("\x20"), 1);
    writeCommand(0xEA, cmdEA, sizeof(cmdEA));
    writeCommand(0xC0, reinterpret_cast<const uint8_t*>("\x13"), 1);
    writeCommand(0xC1, reinterpret_cast<const uint8_t*>("\x13"), 1);
    writeCommand(0xC5, cmdC5, sizeof(cmdC5));
    writeCommand(0xC7, reinterpret_cast<const uint8_t*>("\xBD"), 1);
    writeCommand(0x21);
    writeCommand(0x36, reinterpret_cast<const uint8_t*>("\x08"), 1);
    writeCommand(0xB6, cmdB6, sizeof(cmdB6));
    writeCommand(0x3A, reinterpret_cast<const uint8_t*>("\x55"), 1);
    writeCommand(0xF6, cmdF6, sizeof(cmdF6));
    writeCommand(0xB1, cmdB1, sizeof(cmdB1));
    writeCommand(0xF2, reinterpret_cast<const uint8_t*>("\x00"), 1);
    writeCommand(0x26, reinterpret_cast<const uint8_t*>("\x01"), 1);
    writeCommand(0xE0, gammaP, sizeof(gammaP));
    writeCommand(0xE1, gammaN, sizeof(gammaN));
    writeCommand(0x11);
    delay(120);
    writeCommand(0x29);
    delay(20);
  }

  SPIClass* spi_ = nullptr;
  bool ready_ = false;
  uint32_t lastStep_ = 255;
};
