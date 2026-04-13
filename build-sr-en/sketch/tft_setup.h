#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\tft_setup.h"
// TFT_eSPI config for MrBob — Hosyond/LILYGO/Freenove ESP32-S3 2.8" ILI9341
// Injected into all compilation units via build_opt.h (-include flag).
// Do NOT rely on __has_include — arduino-cli does not add sketch dir to
// library compile paths.

#pragma once

#define USER_SETUP_LOADED
#define USER_SETUP_ID 2027

#define ILI9341_DRIVER
#define TFT_WIDTH  240
#define TFT_HEIGHT 320

#define TFT_CS   10
#define TFT_DC   46
#define TFT_MOSI 11
#define TFT_SCLK 12
#define TFT_MISO 13
#define TFT_RST  -1   // no dedicated reset pin on this board

// On ESP32-S3, FSPI=0 and REG_SPI_BASE(0)=0 (null), which crashes pushBlock.
// USE_FSPI_PORT forces SPI_PORT=2 so registers resolve to 0x60024000 (SPI2).
#define USE_FSPI_PORT

#define LOAD_GLCD
#define LOAD_FONT2
#define LOAD_FONT4
#define LOAD_GFXFF
#define SMOOTH_FONT

#define SPI_FREQUENCY      40000000
#define SPI_READ_FREQUENCY  6000000
