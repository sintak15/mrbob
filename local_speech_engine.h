#pragma once

#include <Arduino.h>
#include "sdkconfig.h"

#include "assistant_config.h"

#if (CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32P4) && (CONFIG_MODEL_IN_FLASH || CONFIG_MODEL_IN_SDCARD)
#include <ESP_SR.h>
#include <Wire.h>
#define ASSISTANT_CAN_USE_LOCAL_SPEECH 1
#else
#define ASSISTANT_CAN_USE_LOCAL_SPEECH 0
#endif

using LocalSpeechPhraseCallback = void (*)(const String& phrase, void* userData);

#if ASSISTANT_CAN_USE_LOCAL_SPEECH

#include "es8311_codec.h"
#include "i2s_mic_capture.h"
#include "local_speech_commands.h"

class LocalSpeechEngine {
 public:
  bool begin(LocalSpeechPhraseCallback callback, void* userData) {
    if (running_) {
      return true;
    }

    callback_ = callback;
    userData_ = userData;

    if (!kAssistantEnableLocalSpeech) {
      status_ = "Local speech disabled in config";
      return false;
    }

    pinMode(PIN_AUDIO_ENABLE, OUTPUT);
    digitalWrite(PIN_AUDIO_ENABLE, LOW);

    // Touch and codec share the same I2C bus on this board. Initialize at a
    // conservative speed for codec setup, then restore the faster touch-friendly
    // bus speed once the codec is configured.
    Wire.begin(PIN_TOUCH_SDA, PIN_TOUCH_SCL);
    Wire.setClock(100000);

    if (!codec_.begin(Wire, kLocalSpeechCodecAddress)) {
      status_ = "Codec detect failed";
      return false;
    }

    if (!capture_.begin(codec_, kLocalSpeechSampleRate)) {
      status_ = "I2S capture init failed";
      return false;
    }
    Wire.setClock(400000);
    if (!capture_.prepareCaptureClock()) {
      status_ = "Capture clock setup failed";
      return false;
    }
    capture_.flushIoBuffers();

    pendingPhraseId_ = -1;
    pendingCommandId_ = -1;
    pendingEvent_ = SR_EVENT_MAX;
    fillOkCount_ = 0;
    fillFailCount_ = 0;
    liveRmsNorm_ = 0.0f;
    livePeakNorm_ = 0.0f;
    liveUpdatedAtMs_ = 0;
    lastPhraseAtMs_ = 0;
    lastPhrase_ = "";
    running_ = true;

    const esp_err_t startErr = sr_start(
            LocalSpeechEngine::onSrFillStatic,
            this,
            SR_CHANNELS_STEREO,
            SR_MODE_COMMAND,
            kLocalSpeechInputFormat,
            kLocalSpeechCommands,
            kLocalSpeechCommandCount,
            LocalSpeechEngine::onSrEventStatic,
            this);
    if (startErr != ESP_OK) {
      running_ = false;
      status_ = String("sr_start failed err=") + startErr;
      capture_.end();
      return false;
    }

    status_ = "Local speech running";
    return true;
  }

  void poll() {
    if (!running_) {
      return;
    }

    const uint32_t nowMs = millis();
    if (meterEnabled_ && (nowMs - lastMeterPrintAtMs_) >= 800) {
      lastMeterPrintAtMs_ = nowMs;
      Serial.println(meterLine(nowMs));
    }

    noInterrupts();
    const int phraseId = pendingPhraseId_;
    const int commandId = pendingCommandId_;
    const sr_event_t event = pendingEvent_;
    pendingPhraseId_ = -1;
    pendingCommandId_ = -1;
    pendingEvent_ = SR_EVENT_MAX;
    interrupts();

    if (event == SR_EVENT_TIMEOUT) {
      sr_set_mode(SR_MODE_COMMAND);
      status_ = "Command timeout; still listening";
      return;
    }

    if (event == SR_EVENT_WAKEWORD || event == SR_EVENT_WAKEWORD_CHANNEL) {
      status_ = "Wake event surfaced while in command mode";
      sr_set_mode(SR_MODE_COMMAND);
      return;
    }

    if (event != SR_EVENT_COMMAND || phraseId < 0 || commandId < 0 ||
        phraseId >= static_cast<int>(kLocalSpeechCommandCount)) {
      return;
    }

    sr_set_mode(SR_MODE_COMMAND);
    const char* phrase = kLocalSpeechCommands[phraseId].str;
    lastPhrase_ = phrase ? String(phrase) : String();
    lastPhraseAtMs_ = nowMs;
    if (!shouldSurfacePhrase(lastPhrase_)) {
      status_ = String("Ignored idle phrase: ") + lastPhrase_;
      return;
    }
    status_ = String("Heard: ") + lastPhrase_ + " (cmd " + commandId + ")";

    if (callback_ && lastPhrase_.length() > 0) {
      callback_(lastPhrase_, userData_);
    }
  }

  void end() {
    if (!running_) {
      return;
    }
    sr_stop();
    capture_.end();
    running_ = false;
    status_ = "Local speech stopped";
  }

  bool isAvailable() const {
    return true;
  }

  bool isRunning() const {
    return running_;
  }

  void setRecognitionContext(bool wakeSessionOpen, bool assistantBusy) {
    wakeSessionOpen_ = wakeSessionOpen;
    assistantBusy_ = assistantBusy;
  }

  void setMeterEnabled(bool enabled) {
    meterEnabled_ = enabled;
    lastMeterPrintAtMs_ = 0;
  }

  bool meterEnabled() const {
    return meterEnabled_;
  }

  float liveRmsNorm() const {
    return liveRmsNorm_;
  }

  float livePeakNorm() const {
    return livePeakNorm_;
  }

  float rawPeakNorm() const {
    return capture_.srRawPeakNorm();
  }

  float currentGain() const {
    return capture_.srCurrentGain();
  }

  bool captureEnableHigh() const {
    return capture_.captureEnableHigh();
  }

  const String& lastPhrase() const {
    return lastPhrase_;
  }

  uint32_t lastPhraseAtMs() const {
    return lastPhraseAtMs_;
  }

  bool forceCaptureEnable(bool high) {
    return capture_.forceCaptureEnable(high);
  }

  bool reprobeCaptureEnable() {
    return capture_.reprobeCaptureEnable();
  }

  String statusLine() const {
    String line = running_ ? "speech:on" : "speech:off";
    line += " | ";
    line += status_;
    line += " | rawpk=";
    line += String(capture_.srRawPeakNorm(), 4);
    line += " | gain=";
    line += String(capture_.srCurrentGain(), 2);
    line += " | clip=";
    line += String(capture_.srClipSamples());
    line += " | en=";
    line += capture_.captureEnableHigh() ? "HIGH" : "LOW";
    line += " | fill=";
    line += String(fillOkCount_);
    line += "/";
    line += String(fillFailCount_);
    if (lastPhrase_.length() > 0) {
      line += " | last=";
      line += lastPhrase_;
    }
    return line;
  }

  String meterLine(uint32_t nowMs = 0) const {
    if (nowMs == 0) {
      nowMs = millis();
    }

    String line = "meter:";
    line += meterEnabled_ ? "on" : "off";
    line += " | rms=";
    line += String(liveRmsNorm_, 4);
    line += " | pk=";
    line += String(livePeakNorm_, 4);
    line += " | rawpk=";
    line += String(capture_.srRawPeakNorm(), 4);
    line += " | gain=";
    line += String(capture_.srCurrentGain(), 2);
    line += " | en=";
    line += capture_.captureEnableHigh() ? "HIGH" : "LOW";
    line += " | age=";
    if (liveUpdatedAtMs_ == 0 || nowMs < liveUpdatedAtMs_) {
      line += "n/a";
    } else {
      line += String(nowMs - liveUpdatedAtMs_);
      line += "ms";
    }
    return line;
  }

 private:
  static esp_err_t onSrFillStatic(void* arg, void* out, size_t len, size_t* bytesRead, uint32_t timeoutMs) {
    return static_cast<LocalSpeechEngine*>(arg)->onSrFill(out, len, bytesRead, timeoutMs);
  }

  static void onSrEventStatic(void* arg, sr_event_t event, int commandId, int phraseId) {
    static_cast<LocalSpeechEngine*>(arg)->onSrEvent(event, commandId, phraseId);
  }

  esp_err_t onSrFill(void* out, size_t len, size_t* bytesRead, uint32_t timeoutMs) {
    const esp_err_t fillErr = capture_.readForSr(out, len, bytesRead, timeoutMs);
    if (fillErr == ESP_OK && bytesRead && *bytesRead >= sizeof(int16_t)) {
      fillOkCount_++;
      const CaptureMetrics metrics = I2SMicCapture::analyze(
          static_cast<const int16_t*>(out),
          *bytesRead / sizeof(int16_t));
      liveRmsNorm_ = metrics.rmsNorm;
      livePeakNorm_ = metrics.peakNorm;
      liveUpdatedAtMs_ = millis();
    } else {
      fillFailCount_++;
    }
    return fillErr;
  }

  void onSrEvent(sr_event_t event, int commandId, int phraseId) {
    pendingCommandId_ = commandId;
    pendingPhraseId_ = phraseId;
    pendingEvent_ = event;
  }

  static bool equalsPhrase(const String& phrase, const char* needle) {
    return phrase.equalsIgnoreCase(needle);
  }

  static bool isBareCancelPhrase(const String& phrase) {
    return equalsPhrase(phrase, "cancel") ||
           equalsPhrase(phrase, "stop") ||
           equalsPhrase(phrase, "nevermind") ||
           equalsPhrase(phrase, "never mind") ||
           equalsPhrase(phrase, "forget it");
  }

  bool shouldSurfacePhrase(const String& phrase) const {
    if (phrase.length() == 0) {
      return false;
    }
    if (wakeSessionOpen_) {
      return true;
    }
    if (assistantBusy_ && isBareCancelPhrase(phrase)) {
      return true;
    }
    return false;
  }

  LocalSpeechPhraseCallback callback_ = nullptr;
  void* userData_ = nullptr;
  Es8311Codec codec_;
  I2SMicCapture capture_;
  volatile int pendingPhraseId_ = -1;
  volatile int pendingCommandId_ = -1;
  volatile sr_event_t pendingEvent_ = SR_EVENT_MAX;
  volatile uint32_t fillOkCount_ = 0;
  volatile uint32_t fillFailCount_ = 0;
  bool meterEnabled_ = false;
  uint32_t lastMeterPrintAtMs_ = 0;
  float liveRmsNorm_ = 0.0f;
  float livePeakNorm_ = 0.0f;
  uint32_t liveUpdatedAtMs_ = 0;
  uint32_t lastPhraseAtMs_ = 0;
  bool wakeSessionOpen_ = false;
  bool assistantBusy_ = false;
  bool running_ = false;
  String status_ = "Local speech not started";
  String lastPhrase_;
};

#else

class LocalSpeechEngine {
 public:
  bool begin(LocalSpeechPhraseCallback callback, void* userData) {
    (void)callback;
    (void)userData;
    return false;
  }

  void poll() {}

  void end() {}

  bool isAvailable() const {
    return false;
  }

  bool isRunning() const {
    return false;
  }

  void setRecognitionContext(bool wakeSessionOpen, bool assistantBusy) {
    (void)wakeSessionOpen;
    (void)assistantBusy;
  }

  void setMeterEnabled(bool enabled) {
    (void)enabled;
  }

  bool meterEnabled() const {
    return false;
  }

  bool forceCaptureEnable(bool high) {
    (void)high;
    return false;
  }

  bool reprobeCaptureEnable() {
    return false;
  }

  String statusLine() const {
    return "speech:unavailable | build with an ESP-SR partition scheme such as esp_sr_16";
  }

  String meterLine(uint32_t nowMs = 0) const {
    (void)nowMs;
    return "meter:off | speech unavailable";
  }
};

#endif
