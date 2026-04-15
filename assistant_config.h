#pragma once

#include <Arduino.h>

constexpr uint32_t kSerialBaudRate = 115200;
constexpr bool kAssistantEnableHaFallback = true;
constexpr bool kAssistantEnableLocalSpeech = true;
constexpr bool kAssistantEnableWakeWord = false;
constexpr bool kAssistantDisplaySmokeTestOnly = false;
constexpr uint32_t kBatterySampleIntervalMs = 5000;
constexpr uint16_t kDefaultBatteryPercent = 100;
constexpr uint32_t kWakeSessionWindowMs = 15000;
constexpr uint32_t kBootShortPressMinMs = 35;
constexpr uint32_t kBootLongPressMs = 900;
constexpr size_t kLocalStoreTextMaxLen = 160;
constexpr uint32_t kLocalSpeechSampleRate = 16000;
constexpr uint8_t kLocalSpeechCodecAddress = 0x18;
constexpr char kLocalSpeechInputFormat[] = "MM";
constexpr uint32_t kWifiConnectTimeoutMs = 15000;
constexpr char kDefaultWifiSsid[] = "SOB";
constexpr char kDefaultWifiPassword[] = "CestLaVie629!";
constexpr uint32_t kHaVoiceCaptureMaxSeconds = 4;
constexpr uint16_t kHaVoiceCaptureMaxWaitMs = 900;
constexpr uint16_t kHaVoiceCaptureTrailingSilenceMs = 180;
constexpr uint16_t kHaVoiceCaptureMinSpeechMs = 140;
constexpr uint16_t kHaVoiceCapturePreRollMs = 140;
