#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\build-sr-en\\sketch\\i2s_mic_capture.h"
#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\i2s_mic_capture.h"
#pragma once

#include <Arduino.h>
#include <ESP_I2S.h>
#include <esp_err.h>
#include <math.h>
#include <stdint.h>

#include "board_pins.h"
#include "es8311_codec.h"

#ifndef ASSISTANT_LOCAL_WAKE_DIGITAL_GAIN
#define ASSISTANT_LOCAL_WAKE_DIGITAL_GAIN 2.2f
#endif

#ifndef ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN
#define ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN 1
#endif

#ifndef ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_MIN
#define ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_MIN 2.2f
#endif

#ifndef ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_MAX
#define ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_MAX 9.5f
#endif

#ifndef ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_QUIET_PEAK
#define ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_QUIET_PEAK 0.070f
#endif

#ifndef ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_HOT_PEAK
#define ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_HOT_PEAK 0.220f
#endif

#ifndef ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_STEP_UP
#define ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_STEP_UP 1.12f
#endif

#ifndef ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_STEP_DOWN
#define ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_STEP_DOWN 0.90f
#endif

#ifndef ASSISTANT_AUDIO_EN_AUTOPROBE_ON_BOOT
#define ASSISTANT_AUDIO_EN_AUTOPROBE_ON_BOOT 1
#endif

#ifndef ASSISTANT_AUDIO_EN_AUTOPROBE_SWITCH_RATIO
#define ASSISTANT_AUDIO_EN_AUTOPROBE_SWITCH_RATIO 1.20f
#endif

#ifndef ASSISTANT_AUDIO_EN_AUTOPROBE_SWITCH_MARGIN
#define ASSISTANT_AUDIO_EN_AUTOPROBE_SWITCH_MARGIN 0.0015f
#endif

struct CaptureMetrics {
  float rmsNorm = 0.0f;
  float peakNorm = 0.0f;
  size_t samples = 0;
};

class I2SMicCapture {
 public:
  bool begin(Es8311Codec& codec, uint32_t sampleRate = 16000) {
    if (ready_) {
      return true;
    }

    sampleRate_ = sampleRate;

    pinMode(PIN_AUDIO_ENABLE, OUTPUT);
    setAudioEnable(false);

    if (!codec.initFor16kCapture()) {
      return false;
    }
    codec.setMicGainDb(42);

    i2s_.setPins(PIN_AUDIO_BCLK, PIN_AUDIO_LRCLK, PIN_AUDIO_DOUT, PIN_AUDIO_DIN, PIN_AUDIO_MCLK);
    i2s_.setTimeout(100);
    if (!i2s_.begin(
            I2S_MODE_STD,
            sampleRate_,
            I2S_DATA_BIT_WIDTH_16BIT,
            I2S_SLOT_MODE_STEREO,
            I2S_STD_SLOT_BOTH)) {
      return false;
    }

    activeSampleRate_ = sampleRate_;
    activeSlotMode_ = I2S_SLOT_MODE_STEREO;
    ready_ = true;
    srClipSamples_ = 0;
    srAdaptiveGain_ = ASSISTANT_LOCAL_WAKE_DIGITAL_GAIN > 0.2f ? ASSISTANT_LOCAL_WAKE_DIGITAL_GAIN : 1.0f;
    srLastAppliedGain_ = srAdaptiveGain_;
    srLastRawPeakNorm_ = 0.0f;
    captureEnableHigh_ = false;
    setAudioEnable(captureEnableHigh_);
    flushIoBuffers();
#if ASSISTANT_AUDIO_EN_AUTOPROBE_ON_BOOT
    autoProbeCaptureEnable();
#endif
    return true;
  }

  bool end() {
    if (!ready_) {
      return true;
    }
    const bool ended = i2s_.end();
    ready_ = false;
    activeSampleRate_ = 0;
    activeSlotMode_ = I2S_SLOT_MODE_MONO;
    return ended;
  }

  bool isReady() const { return ready_; }

  bool prepareCaptureClock() {
    if (!ready_) {
      return false;
    }
    setAudioEnable(captureEnableHigh_);
    return setClock(sampleRate_, I2S_SLOT_MODE_STEREO);
  }

  bool flushIoBuffers() {
    if (!ready_) {
      return false;
    }

    int16_t scratch[128 * 2] = {0};
    i2s_.setTimeout(6);
    for (uint8_t i = 0; i < 4; ++i) {
      const size_t bytesRead = i2s_.readBytes(reinterpret_cast<char*>(scratch), sizeof(scratch));
      if (bytesRead == 0) {
        break;
      }
    }
    i2s_.setTimeout(100);
    return true;
  }

  bool probeLevel(CaptureMetrics& metrics, uint16_t frames = 128) {
    metrics = CaptureMetrics{};
    if (!ready_) {
      return false;
    }

    if (frames == 0) {
      frames = 1;
    }
    if (frames > 256) {
      frames = 256;
    }

    setAudioEnable(captureEnableHigh_);
    if (!setClock(sampleRate_, I2S_SLOT_MODE_STEREO)) {
      return false;
    }

    int16_t stereoSamples[256 * 2] = {0};
    const size_t bytesToRead = static_cast<size_t>(frames) * sizeof(int16_t) * 2;
    const size_t bytesRead = i2s_.readBytes(reinterpret_cast<char*>(stereoSamples), bytesToRead);
    if (bytesRead == 0) {
      return false;
    }

    int16_t mono[256] = {0};
    const size_t framesRead = bytesRead / (sizeof(int16_t) * 2);
    if (framesRead == 0) {
      return false;
    }

    for (size_t i = 0; i < framesRead; ++i) {
      const int16_t left = stereoSamples[i * 2];
      const int16_t right = stereoSamples[i * 2 + 1];
      const int32_t absLeft = left < 0 ? -static_cast<int32_t>(left) : static_cast<int32_t>(left);
      const int32_t absRight = right < 0 ? -static_cast<int32_t>(right) : static_cast<int32_t>(right);
      mono[i] = absLeft >= absRight ? left : right;
    }

    metrics = analyze(mono, framesRead);
    return true;
  }

  esp_err_t readForSr(void* out, size_t len, size_t* bytesRead, uint32_t timeoutMs) {
    if (bytesRead) {
      *bytesRead = 0;
    }
    if (!ready_ || !out || len == 0 || !bytesRead) {
      return ESP_ERR_INVALID_ARG;
    }

    const uint32_t boundedTimeout = (timeoutMs == 0 || timeoutMs == UINT32_MAX) ? 100 : timeoutMs;
    setAudioEnable(captureEnableHigh_);
    i2s_.setTimeout(boundedTimeout);
    const size_t got = i2s_.readBytes(reinterpret_cast<char*>(out), len);
    if (got == 0) {
      return ESP_FAIL;
    }

    int16_t* samples = reinterpret_cast<int16_t*>(out);
    const size_t stereoFrames = got / (sizeof(int16_t) * 2);
    float configuredSrGain = ASSISTANT_LOCAL_WAKE_DIGITAL_GAIN;
    if (configuredSrGain < 0.2f) {
      configuredSrGain = 1.0f;
    }

    int32_t maxAbs = 0;
    for (size_t i = 0; i < stereoFrames; ++i) {
      const int16_t left = samples[i * 2];
      const int16_t right = samples[i * 2 + 1];
      const int32_t absLeft = left < 0 ? -static_cast<int32_t>(left) : static_cast<int32_t>(left);
      const int32_t absRight = right < 0 ? -static_cast<int32_t>(right) : static_cast<int32_t>(right);
      const int32_t monoAbs = absLeft >= absRight ? absLeft : absRight;
      if (monoAbs > maxAbs) {
        maxAbs = monoAbs;
      }
    }
    srLastRawPeakNorm_ = maxAbs > 0 ? (static_cast<float>(maxAbs) / 32768.0f) : 0.0f;

    float effectiveSrGain = configuredSrGain;
#if ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN
    if (srAdaptiveGain_ <= 0.0f) {
      srAdaptiveGain_ = configuredSrGain;
    }
    float minGain = ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_MIN;
    float maxGain = ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_MAX;
    if (minGain < 0.2f) {
      minGain = 0.2f;
    }
    if (maxGain < minGain) {
      maxGain = minGain;
    }

    float quietPeak = ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_QUIET_PEAK;
    float hotPeak = ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_HOT_PEAK;
    if (quietPeak < 0.005f) {
      quietPeak = 0.005f;
    }
    if (hotPeak < quietPeak + 0.02f) {
      hotPeak = quietPeak + 0.02f;
    }

    float stepUp = ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_STEP_UP;
    float stepDown = ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_STEP_DOWN;
    if (stepUp < 1.0f || stepUp > 1.4f) {
      stepUp = 1.08f;
    }
    if (stepDown < 0.5f || stepDown > 1.0f) {
      stepDown = 0.90f;
    }

    if (srLastRawPeakNorm_ > hotPeak) {
      srAdaptiveGain_ *= stepDown;
    } else if (srLastRawPeakNorm_ < quietPeak) {
      srAdaptiveGain_ *= stepUp;
    } else {
      srAdaptiveGain_ = (srAdaptiveGain_ * 0.985f) + (configuredSrGain * 0.015f);
    }

    if (srAdaptiveGain_ < minGain) {
      srAdaptiveGain_ = minGain;
    } else if (srAdaptiveGain_ > maxGain) {
      srAdaptiveGain_ = maxGain;
    }
    effectiveSrGain = srAdaptiveGain_;
#endif

    if (effectiveSrGain > 1.01f && maxAbs > 0) {
      const float clipSafeGain = 30000.0f / static_cast<float>(maxAbs);
      if (effectiveSrGain > clipSafeGain) {
        effectiveSrGain = clipSafeGain;
      }
    }
    srLastAppliedGain_ = effectiveSrGain;

    for (size_t i = 0; i < stereoFrames; ++i) {
      const int16_t left = samples[i * 2];
      const int16_t right = samples[i * 2 + 1];
      const int32_t absLeft = left < 0 ? -static_cast<int32_t>(left) : static_cast<int32_t>(left);
      const int32_t absRight = right < 0 ? -static_cast<int32_t>(right) : static_cast<int32_t>(right);
      int32_t mono = absLeft >= absRight ? static_cast<int32_t>(left) : static_cast<int32_t>(right);
      if (effectiveSrGain > 1.01f) {
        mono = static_cast<int32_t>(mono * effectiveSrGain);
        if (mono > 32767) {
          mono = 32767;
          srClipSamples_++;
        } else if (mono < -32768) {
          mono = -32768;
          srClipSamples_++;
        }
      }

      const int16_t mono16 = static_cast<int16_t>(mono);
      samples[i * 2] = mono16;
      samples[i * 2 + 1] = mono16;
    }

    *bytesRead = stereoFrames * sizeof(int16_t) * 2;
    return *bytesRead > 0 ? ESP_OK : ESP_FAIL;
  }

  static CaptureMetrics analyze(const int16_t* samples, size_t count) {
    CaptureMetrics result{};
    if (!samples || count == 0) {
      return result;
    }

    int32_t peak = 0;
    double sumSq = 0.0;
    for (size_t i = 0; i < count; ++i) {
      const int32_t value = samples[i];
      const int32_t absValue = value < 0 ? -value : value;
      if (absValue > peak) {
        peak = absValue;
      }
      sumSq += static_cast<double>(value) * static_cast<double>(value);
    }

    result.samples = count;
    result.rmsNorm = sqrt(sumSq / static_cast<double>(count)) / 32768.0f;
    result.peakNorm = static_cast<float>(peak) / 32768.0f;
    return result;
  }

  uint32_t sampleRate() const { return sampleRate_; }
  uint32_t srClipSamples() const { return srClipSamples_; }
  void resetSrClipSamples() { srClipSamples_ = 0; }
  float srCurrentGain() const { return srLastAppliedGain_; }
  float srRawPeakNorm() const { return srLastRawPeakNorm_; }
  bool captureEnableHigh() const { return captureEnableHigh_; }
  bool forceCaptureEnable(bool high) {
    if (!ready_) {
      return false;
    }
    captureEnableHigh_ = high;
    setAudioEnable(captureEnableHigh_);
    flushIoBuffers();
    return true;
  }
  bool reprobeCaptureEnable() {
    if (!ready_) {
      return false;
    }
    return probeCaptureEnableLevel(true);
  }

 private:
  void setAudioEnable(bool high) {
    digitalWrite(PIN_AUDIO_ENABLE, high ? HIGH : LOW);
    audioEnableHigh_ = high;
  }

  float probeMicPeakNormForEnable(bool enableHigh) {
    if (!ready_) {
      return 0.0f;
    }

    setAudioEnable(enableHigh);
    delay(18);

    if (!setClock(sampleRate_, I2S_SLOT_MODE_STEREO)) {
      return 0.0f;
    }

    static const size_t kProbeFrames = 256;
    int16_t probe[kProbeFrames * 2] = {0};
    const size_t bytesRead = i2s_.readBytes(reinterpret_cast<char*>(probe), sizeof(probe));
    if (bytesRead == 0) {
      return 0.0f;
    }

    const size_t framesRead = bytesRead / (sizeof(int16_t) * 2);
    int32_t peak = 0;
    for (size_t i = 0; i < framesRead; ++i) {
      const int16_t left = probe[i * 2];
      const int16_t right = probe[i * 2 + 1];
      const int32_t absLeft = left < 0 ? -static_cast<int32_t>(left) : static_cast<int32_t>(left);
      const int32_t absRight = right < 0 ? -static_cast<int32_t>(right) : static_cast<int32_t>(right);
      const int32_t candidate = absLeft >= absRight ? absLeft : absRight;
      if (candidate > peak) {
        peak = candidate;
      }
    }

    return static_cast<float>(peak) / 32768.0f;
  }

  bool probeCaptureEnableLevel(bool includeLogTag) {
    const bool previous = captureEnableHigh_;
    const bool alternate = !previous;
    const float currentPeak = probeMicPeakNormForEnable(previous);
    const float alternatePeak = probeMicPeakNormForEnable(alternate);

    float ratio = ASSISTANT_AUDIO_EN_AUTOPROBE_SWITCH_RATIO;
    if (ratio < 1.02f || ratio > 4.0f) {
      ratio = 1.20f;
    }
    float margin = ASSISTANT_AUDIO_EN_AUTOPROBE_SWITCH_MARGIN;
    if (margin < 0.0f || margin > 0.20f) {
      margin = 0.0015f;
    }

    const bool useAlternate =
        alternatePeak > (currentPeak * ratio) &&
        (alternatePeak - currentPeak) >= margin;

    captureEnableHigh_ = useAlternate ? alternate : previous;
    setAudioEnable(captureEnableHigh_);
    flushIoBuffers();

    if (includeLogTag) {
      Serial.println(
          String("[MIC] EN probe keep=") + (previous ? "HIGH" : "LOW") +
          " pk=" + String(currentPeak * 100.0f, 2) +
          "% alt=" + (alternate ? "HIGH" : "LOW") +
          " pk=" + String(alternatePeak * 100.0f, 2) +
          "% -> use " + (captureEnableHigh_ ? "HIGH" : "LOW"));
    }

    return captureEnableHigh_ != previous;
  }

  bool autoProbeCaptureEnable() {
    return probeCaptureEnableLevel(true);
  }

  bool setClock(uint32_t sampleRate, i2s_slot_mode_t slotMode) {
    if (!ready_) {
      return false;
    }
    if (sampleRate == activeSampleRate_ && slotMode == activeSlotMode_) {
      return true;
    }
    if (!i2s_.configureRX(sampleRate, I2S_DATA_BIT_WIDTH_16BIT, slotMode)) {
      return false;
    }
    const int8_t slotMask = slotMode == I2S_SLOT_MODE_STEREO ? I2S_STD_SLOT_BOTH : I2S_STD_SLOT_LEFT;
    if (!i2s_.configureTX(sampleRate, I2S_DATA_BIT_WIDTH_16BIT, slotMode, slotMask)) {
      return false;
    }
    activeSampleRate_ = sampleRate;
    activeSlotMode_ = slotMode;
    return true;
  }

  I2SClass i2s_;
  bool ready_ = false;
  uint32_t sampleRate_ = 16000;
  uint32_t activeSampleRate_ = 0;
  i2s_slot_mode_t activeSlotMode_ = I2S_SLOT_MODE_MONO;
  bool audioEnableHigh_ = false;
  bool captureEnableHigh_ = false;
  uint32_t srClipSamples_ = 0;
  float srAdaptiveGain_ = ASSISTANT_LOCAL_WAKE_DIGITAL_GAIN;
  float srLastAppliedGain_ = ASSISTANT_LOCAL_WAKE_DIGITAL_GAIN;
  float srLastRawPeakNorm_ = 0.0f;
};
