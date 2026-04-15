// TFT_eSPI config for MrBob / LCDWiki 2.8" ESP32-S3 ILI9341 display.
// Injected via build_opt.h so the sketch does not depend on global library edits.

#pragma once

#define USER_SETUP_LOADED
#define USER_SETUP_ID 2027
#define USER_SETUP_INFO "ES3C28P_2_8_IPS_ESP32S3"

#define ILI9341_DRIVER

#define TFT_CS   10
#define TFT_DC   46
#define TFT_MOSI 11
#define TFT_SCLK 12
#define TFT_MISO 13
#define TFT_RST  -1
#define TFT_BL   45
#define TFT_BACKLIGHT_ON HIGH

// Keep the SPI host aligned with the local diagnostic sketch baseline.
#define USE_HSPI_PORT

#define LOAD_GLCD
#define LOAD_FONT2
#define LOAD_FONT4

#define SPI_FREQUENCY       27000000
#define SPI_READ_FREQUENCY  20000000
#define SPI_TOUCH_FREQUENCY 2500000
