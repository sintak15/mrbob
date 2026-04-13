#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\build-sr-en\\sketch\\build-sr-meter\\sketch\\board_pins.h"
#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\build-sr-meter\\sketch\\board_pins.h"
#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\board_pins.h"
#pragma once

#include <Arduino.h>

// Hosyond/LILYGO/Freenove-style ESP32-S3 2.8-inch touch board profile.
constexpr int PIN_TFT_CS = 10;
constexpr int PIN_TFT_DC = 46;
constexpr int PIN_TFT_MOSI = 11;
constexpr int PIN_TFT_SCLK = 12;
constexpr int PIN_TFT_MISO = 13;
constexpr int PIN_TFT_RST = -1;
constexpr int PIN_TFT_BL = 45;

constexpr int PIN_TOUCH_SDA = 16;
constexpr int PIN_TOUCH_SCL = 15;
constexpr int PIN_TOUCH_RST = 18;
constexpr int PIN_TOUCH_INT = 17;
constexpr uint8_t FT6336_I2C_ADDR = 0x38;

constexpr int PIN_AUDIO_ENABLE = 1;
constexpr int PIN_AUDIO_MCLK = 4;
constexpr int PIN_AUDIO_BCLK = 5;
constexpr int PIN_AUDIO_DOUT = 8;
constexpr int PIN_AUDIO_LRCLK = 7;
constexpr int PIN_AUDIO_DIN = 6;

constexpr int PIN_STATUS_RGB = 42;
constexpr int PIN_BAT_ADC = 9;
constexpr int PIN_BOOT_BUTTON = 0;

constexpr int PIN_SD_CLK = 38;
constexpr int PIN_SD_CMD = 40;
constexpr int PIN_SD_D0 = 39;
constexpr int PIN_SD_D1 = 41;
constexpr int PIN_SD_D2 = 48;
constexpr int PIN_SD_D3 = 47;
