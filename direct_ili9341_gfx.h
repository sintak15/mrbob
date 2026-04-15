#pragma once

#include <Adafruit_GFX.h>
#include <Arduino.h>
#include <SPI.h>

#include "board_pins.h"

class DirectIli9341Gfx : public Adafruit_GFX {
 public:
  DirectIli9341Gfx() : Adafruit_GFX(240, 320) {}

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

    if (spi_ == nullptr) {
#if defined(HSPI)
      spi_ = new SPIClass(HSPI);
#else
      spi_ = &SPI;
#endif
    }

    spi_->begin(PIN_TFT_SCLK, PIN_TFT_MISO, PIN_TFT_MOSI, PIN_TFT_CS);

    ready_ = true;
    hardReset();
    initVendorSequence();
    setRotation(0);
    fillScreen(kBlack);
    return true;
  }

  bool ready() const {
    return ready_;
  }

  void setRotation(uint8_t rotation) override {
    (void)rotation;
    Adafruit_GFX::setRotation(0);

    if (!ready_) {
      return;
    }

    static const uint8_t madctl = 0x08;  // Native portrait, BGR.
    writeCommand(0x36, &madctl, 1);
  }

  void invertDisplay(bool invert) {
    if (!ready_) {
      return;
    }
    writeCommand(invert ? 0x21 : 0x20);
  }

  void drawPixel(int16_t x, int16_t y, uint16_t color) override {
    if (!ready_ || x < 0 || y < 0 || x >= width() || y >= height()) {
      return;
    }

    startWrite();
    writePixel(x, y, color);
    endWrite();
  }

  void startWrite() override {
    if (!ready_ || inTransaction_) {
      return;
    }

    spi_->beginTransaction(SPISettings(kSpiHz, MSBFIRST, SPI_MODE0));
    digitalWrite(PIN_TFT_CS, LOW);
    inTransaction_ = true;
  }

  void endWrite() override {
    if (!ready_ || !inTransaction_) {
      return;
    }

    digitalWrite(PIN_TFT_CS, HIGH);
    spi_->endTransaction();
    inTransaction_ = false;
  }

  void writePixel(int16_t x, int16_t y, uint16_t color) override {
    if (x < 0 || y < 0 || x >= width() || y >= height()) {
      return;
    }

    setAddrWindow(x, y, x, y);
    writeRamStart();
    writeColorBurst(color, 1);
  }

  void writeFastVLine(int16_t x, int16_t y, int16_t h,
                      uint16_t color) override {
    writeFillRect(x, y, 1, h, color);
  }

  void writeFastHLine(int16_t x, int16_t y, int16_t w,
                      uint16_t color) override {
    writeFillRect(x, y, w, 1, color);
  }

  void writeFillRect(int16_t x, int16_t y, int16_t w, int16_t h,
                     uint16_t color) override {
    if (!ready_ || w <= 0 || h <= 0) {
      return;
    }

    if (x < 0) {
      w += x;
      x = 0;
    }
    if (y < 0) {
      h += y;
      y = 0;
    }
    if ((x + w) > width()) {
      w = width() - x;
    }
    if ((y + h) > height()) {
      h = height() - y;
    }
    if (w <= 0 || h <= 0) {
      return;
    }

    setAddrWindow(x, y, x + w - 1, y + h - 1);
    writeRamStart();
    writeColorBurst(color, static_cast<uint32_t>(w) * static_cast<uint32_t>(h));
  }

  void fillScreen(uint16_t color) override {
    if (!ready_) {
      return;
    }

    startWrite();
    writeFillRect(0, 0, width(), height(), color);
    endWrite();
  }

  void pushRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                const uint16_t* colors) {
    if (!ready_ || colors == nullptr || w == 0 || h == 0) {
      return;
    }

    startWrite();
    setAddrWindow(x, y, x + w - 1, y + h - 1);
    writeRamStart();
    writePixels(colors, static_cast<uint32_t>(w) * static_cast<uint32_t>(h));
    endWrite();
  }

 private:
  static constexpr uint16_t kBlack = 0x0000;
  static constexpr uint32_t kSpiHz = 27000000;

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

  void writeRamStart() {
    digitalWrite(PIN_TFT_DC, LOW);
    spi_->transfer(0x2C);
    digitalWrite(PIN_TFT_DC, HIGH);
  }

  void writeCommand(uint8_t command) {
    startWrite();
    digitalWrite(PIN_TFT_DC, LOW);
    spi_->transfer(command);
    digitalWrite(PIN_TFT_DC, HIGH);
    endWrite();
  }

  void writeCommand(uint8_t command, const uint8_t* data, size_t count) {
    startWrite();
    digitalWrite(PIN_TFT_DC, LOW);
    spi_->transfer(command);
    digitalWrite(PIN_TFT_DC, HIGH);
    if (count > 0) {
      spi_->writeBytes(data, count);
    }
    endWrite();
  }

  void setAddrWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
    uint8_t data[4];

    data[0] = static_cast<uint8_t>(x0 >> 8);
    data[1] = static_cast<uint8_t>(x0 & 0xFF);
    data[2] = static_cast<uint8_t>(x1 >> 8);
    data[3] = static_cast<uint8_t>(x1 & 0xFF);
    digitalWrite(PIN_TFT_DC, LOW);
    spi_->transfer(0x2A);
    digitalWrite(PIN_TFT_DC, HIGH);
    spi_->writeBytes(data, sizeof(data));

    data[0] = static_cast<uint8_t>(y0 >> 8);
    data[1] = static_cast<uint8_t>(y0 & 0xFF);
    data[2] = static_cast<uint8_t>(y1 >> 8);
    data[3] = static_cast<uint8_t>(y1 & 0xFF);
    digitalWrite(PIN_TFT_DC, LOW);
    spi_->transfer(0x2B);
    digitalWrite(PIN_TFT_DC, HIGH);
    spi_->writeBytes(data, sizeof(data));
  }

  void writeColorBurst(uint16_t color, uint32_t count) {
    uint8_t burst[256];
    for (size_t i = 0; i < sizeof(burst); i += 2) {
      burst[i] = static_cast<uint8_t>(color >> 8);
      burst[i + 1] = static_cast<uint8_t>(color & 0xFF);
    }

    while (count > 0) {
      const uint32_t chunkPixels =
          count > (sizeof(burst) / 2U) ? (sizeof(burst) / 2U) : count;
      spi_->writeBytes(burst, chunkPixels * 2U);
      count -= chunkPixels;
    }
  }

  void writePixels(const uint16_t* colors, uint32_t count) {
    const uint8_t* bytes = reinterpret_cast<const uint8_t*>(colors);
    uint32_t remaining = count * 2U;
    while (remaining > 0) {
      const size_t chunk = remaining > 1024U ? 1024U : remaining;
      spi_->writeBytes(bytes, chunk);
      bytes += chunk;
      remaining -= static_cast<uint32_t>(chunk);
    }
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
    static const uint8_t data20[] = {0x20};
    static const uint8_t data13[] = {0x13};
    static const uint8_t dataBD[] = {0xBD};
    static const uint8_t data08[] = {0x08};
    static const uint8_t data55[] = {0x55};
    static const uint8_t data00[] = {0x00};
    static const uint8_t data01[] = {0x01};

    writeCommand(0xCF, cmdCF, sizeof(cmdCF));
    writeCommand(0xED, cmdED, sizeof(cmdED));
    writeCommand(0xE8, cmdE8, sizeof(cmdE8));
    writeCommand(0xCB, cmdCB, sizeof(cmdCB));
    writeCommand(0xF7, data20, sizeof(data20));
    writeCommand(0xEA, cmdEA, sizeof(cmdEA));
    writeCommand(0xC0, data13, sizeof(data13));
    writeCommand(0xC1, data13, sizeof(data13));
    writeCommand(0xC5, cmdC5, sizeof(cmdC5));
    writeCommand(0xC7, dataBD, sizeof(dataBD));
    writeCommand(0x21);
    writeCommand(0x36, data08, sizeof(data08));
    writeCommand(0xB6, cmdB6, sizeof(cmdB6));
    writeCommand(0x3A, data55, sizeof(data55));
    writeCommand(0xF6, cmdF6, sizeof(cmdF6));
    writeCommand(0xB1, cmdB1, sizeof(cmdB1));
    writeCommand(0xF2, data00, sizeof(data00));
    writeCommand(0x26, data01, sizeof(data01));
    writeCommand(0xE0, gammaP, sizeof(gammaP));
    writeCommand(0xE1, gammaN, sizeof(gammaN));
    writeCommand(0x11);
    delay(120);
    writeCommand(0x29);
    delay(20);
  }

  SPIClass* spi_ = nullptr;
  bool ready_ = false;
  bool inTransaction_ = false;
};
