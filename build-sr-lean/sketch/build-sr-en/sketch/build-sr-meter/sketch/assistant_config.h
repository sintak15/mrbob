#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\build-sr-en\\sketch\\build-sr-meter\\sketch\\assistant_config.h"
#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\build-sr-meter\\sketch\\assistant_config.h"
#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\assistant_config.h"
#pragma once

#include <Arduino.h>

constexpr uint32_t kSerialBaudRate = 115200;
constexpr bool kAssistantEnableHaFallback = false;
constexpr bool kAssistantEnableLocalSpeech = true;
constexpr uint32_t kBatterySampleIntervalMs = 5000;
constexpr uint16_t kDefaultBatteryPercent = 100;
constexpr uint32_t kWakeSessionWindowMs = 15000;
constexpr uint32_t kBootShortPressMinMs = 35;
constexpr uint32_t kBootLongPressMs = 900;
constexpr size_t kLocalStoreTextMaxLen = 160;
constexpr uint32_t kLocalSpeechSampleRate = 16000;
constexpr uint8_t kLocalSpeechCodecAddress = 0x18;
constexpr char kLocalSpeechInputFormat[] = "MM";
