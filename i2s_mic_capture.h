#pragma once

#include <Arduino.h>
#include <ESP_I2S.h>
#include <esp_err.h>
#include <esp_heap_caps.h>
#include <math.h>
#include <stdint.h>

#include "board_pins.h"
#include "es8311_codec.h"

#ifndef ASSISTANT_LOCAL_WAKE_DIGITAL_GAIN
#define ASSISTANT_LOCAL_WAKE_DIGITAL_GAIN 1.8f
#endif

#ifndef ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN
#define ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN 1
#endif

#ifndef ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_MIN
#define ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_MIN 2.2f
#endif

#ifndef ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_MAX
#define ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_MAX 6.2f
#endif

#ifndef ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_QUIET_PEAK
#define ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_QUIET_PEAK 0.050f
#endif

#ifndef ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_HOT_PEAK
#define ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_HOT_PEAK 0.220f
#endif

#ifndef ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_STEP_UP
#define ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_STEP_UP 1.08f
#endif

#ifndef ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_STEP_DOWN
#define ASSISTANT_LOCAL_WAKE_ADAPTIVE_GAIN_STEP_DOWN 0.90f
#endif

#ifndef ASSISTANT_SPEAKER_OUTPUT_GAIN
#define ASSISTANT_SPEAKER_OUTPUT_GAIN 1.0f
#endif

#ifndef ASSISTANT_AUDIO_EN_AUTOPROBE_ON_BOOT
#define ASSISTANT_AUDIO_EN_AUTOPROBE_ON_BOOT 0
#endif

#ifndef ASSISTANT_AUDIO_EN_AUTOPROBE_MIN_PEAK
#define ASSISTANT_AUDIO_EN_AUTOPROBE_MIN_PEAK 0.0035f
#endif

#ifndef ASSISTANT_AUDIO_EN_AUTOPROBE_SWITCH_RATIO
#define ASSISTANT_AUDIO_EN_AUTOPROBE_SWITCH_RATIO 1.25f
#endif

#ifndef ASSISTANT_AUDIO_EN_AUTOPROBE_SWITCH_MARGIN
#define ASSISTANT_AUDIO_EN_AUTOPROBE_SWITCH_MARGIN 0.0025f
#endif

struct CaptureMetrics {
  float rmsNorm = 0.0f;
  float peakNorm = 0.0f;
  size_t samples = 0;
};

struct CaptureVadConfig {
  float startRmsNorm = 0.012f;
  float stopRmsNorm = 0.007f;
  uint16_t frameMs = 20;
  uint16_t maxWaitMs = 2200;
  uint16_t trailingSilenceMs = 900;
  uint16_t minSpeechMs = 280;
  uint16_t preRollMs = 260;
};

struct CaptureResult {
  CaptureMetrics metrics{};
  size_t sampleCount = 0;
  bool speechDetected = false;
  bool timedOutWaitingSpeech = false;
  bool canceled = false;
  uint32_t speechMs = 0;
};

typedef void (*CaptureProgressCallback)(
    const CaptureMetrics& frameMetrics,
    bool speechStarted,
    size_t capturedSamples,
    void* userData);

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
    // Max analog mic gain to improve capture on quieter ES8311 front-ends.
    codec.setMicGainDb(42);

    i2s_.setPins(PIN_AUDIO_BCLK, PIN_AUDIO_LRCLK, PIN_AUDIO_DOUT, PIN_AUDIO_DIN, PIN_AUDIO_MCLK);
    i2s_.setTimeout(100);
    if (!i2s_.begin(I2S_MODE_STD, sampleRate_, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO, I2S_STD_SLOT_BOTH)) {
      return false;
    }

    activeSampleRate_ = sampleRate_;
    activeSlotMode_ = I2S_SLOT_MODE_STEREO;
    ready_ = true;
    srAdaptiveGain_ = ASSISTANT_LOCAL_WAKE_DIGITAL_GAIN > 0.2f ? ASSISTANT_LOCAL_WAKE_DIGITAL_GAIN : 1.0f;
    srLastAppliedGain_ = srAdaptiveGain_;
    srLastRawPeakNorm_ = 0.0f;

    if (!preRollBuffer_) {
      const size_t preRollBytes = kPreRollMaxSamples_ * sizeof(int16_t);
      if (psramFound()) {
        preRollBuffer_ = static_cast<int16_t*>(
            heap_caps_malloc(preRollBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        preRollBufferInPsram_ = preRollBuffer_ != nullptr;
      }
      if (!preRollBuffer_) {
        preRollBuffer_ = static_cast<int16_t*>(
            heap_caps_malloc(preRollBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        preRollBufferInPsram_ = false;
      }
      if (preRollBuffer_) {
        preRollBufferCapacity_ = kPreRollMaxSamples_;
        Serial.println(
            String("[MIC] pre-roll buffer samples=") + preRollBufferCapacity_ +
            " psram=" + (preRollBufferInPsram_ ? "yes" : "no"));
      } else {
        preRollBufferCapacity_ = 0;
        Serial.println("[MIC] pre-roll buffer alloc failed; continuing without pre-roll");
      }
    }

    // ES3C28P reference demos keep AP/EN low for both mic and speaker path.
    captureEnableHigh_ = false;
    setAudioEnable(false);
#if ASSISTANT_AUDIO_EN_AUTOPROBE_ON_BOOT
    recoverCaptureEnableIfLow(ASSISTANT_AUDIO_EN_AUTOPROBE_MIN_PEAK);
#else
    Serial.println("[MIC] EN fixed LOW for capture/playback");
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

  bool captureBlocking(int16_t* out, size_t sampleCount, CaptureMetrics& metrics) {
    if (!ready_ || !out || sampleCount == 0) {
      return false;
    }

    setAudioEnable(false);

    if (!setClock(sampleRate_, I2S_SLOT_MODE_STEREO)) {
      return false;
    }

    static const size_t kMaxFramesPerRead = 256;
    int16_t stereoSamples[kMaxFramesPerRead * 2] = {0};

    size_t captured = 0;
    while (captured < sampleCount) {
      const size_t framesRemaining = sampleCount - captured;
      const size_t framesToRead = framesRemaining < kMaxFramesPerRead ? framesRemaining : kMaxFramesPerRead;
      const size_t bytesToRead = framesToRead * sizeof(int16_t) * 2;

      const size_t bytesRead = i2s_.readBytes(reinterpret_cast<char*>(stereoSamples), bytesToRead);
      if (bytesRead == 0) {
        return false;
      }

      const size_t framesRead = bytesRead / (sizeof(int16_t) * 2);
      if (framesRead == 0) {
        return false;
      }

      for (size_t i = 0; i < framesRead && captured < sampleCount; ++i) {
        const int16_t left = stereoSamples[i * 2];
        const int16_t right = stereoSamples[i * 2 + 1];
        const int32_t absLeft = left < 0 ? -static_cast<int32_t>(left) : static_cast<int32_t>(left);
        const int32_t absRight = right < 0 ? -static_cast<int32_t>(right) : static_cast<int32_t>(right);

        // Pick the dominant channel to avoid phase cancellation and channel-wiring mismatches.
        out[captured++] = absLeft >= absRight ? left : right;
      }
    }

    metrics = analyze(out, captured);
    return true;
  }

  bool captureVoiceCommand(
      int16_t* out,
      size_t maxSamples,
      const CaptureVadConfig& config,
      CaptureResult& outResult,
      CaptureProgressCallback progressCallback = nullptr,
      void* progressUserData = nullptr,
      volatile bool* cancelRequested = nullptr) {
    outResult = CaptureResult{};
    if (!ready_ || !out || maxSamples == 0) {
      return false;
    }

    setAudioEnable(false);
    if (!setClock(sampleRate_, I2S_SLOT_MODE_STEREO)) {
      return false;
    }

    static const size_t kMaxFrameSamples = 640;
    int16_t stereoSamples[kMaxFrameSamples * 2] = {0};
    int16_t monoFrame[kMaxFrameSamples] = {0};
    const size_t preRollBufferSamples = preRollBufferCapacity_;

    uint16_t frameMs = config.frameMs;
    if (frameMs < 10) {
      frameMs = 10;
    }
    if (frameMs > 40) {
      frameMs = 40;
    }

    size_t frameSamples = (static_cast<size_t>(sampleRate_) * frameMs) / 1000;
    if (frameSamples < 80) {
      frameSamples = 80;
    }
    if (frameSamples > kMaxFrameSamples) {
      frameSamples = kMaxFrameSamples;
    }

    const uint16_t waitFrames =
        static_cast<uint16_t>((static_cast<uint32_t>(config.maxWaitMs) + frameMs - 1) / frameMs);
    uint16_t trailingSilenceFrames =
        static_cast<uint16_t>((static_cast<uint32_t>(config.trailingSilenceMs) + frameMs - 1) / frameMs);
    uint16_t minSpeechFrames =
        static_cast<uint16_t>((static_cast<uint32_t>(config.minSpeechMs) + frameMs - 1) / frameMs);
    if (trailingSilenceFrames < 1) {
      trailingSilenceFrames = 1;
    }
    if (minSpeechFrames < 1) {
      minSpeechFrames = 1;
    }

    size_t preRollSamples = (static_cast<size_t>(sampleRate_) * config.preRollMs) / 1000;
    if (preRollSamples > maxSamples / 2) {
      preRollSamples = maxSamples / 2;
    }
    if (preRollSamples > preRollBufferSamples) {
      preRollSamples = preRollBufferSamples;
    }

    size_t preRollWrite = 0;
    size_t preRollCount = 0;
    size_t captured = 0;
    bool speechStarted = false;
    uint16_t waitedFrames = 0;
    uint16_t voicedFrames = 0;
    uint16_t silenceFrames = 0;

    const float voiceRmsStart = config.startRmsNorm > 0.001f ? config.startRmsNorm : 0.001f;
    const float voiceRmsStop = config.stopRmsNorm > 0.0005f ? config.stopRmsNorm : 0.0005f;
    const float voicePeakStartBase = voiceRmsStart * 2.7f;
    const float voicePeakStopBase = voiceRmsStop * 2.7f;
    float noiseRmsEma = 0.0f;
    uint16_t noiseFrames = 0;
    float dynamicStopRms = voiceRmsStop;
    float dynamicStopPeak = voicePeakStopBase;

    while (captured < maxSamples) {
      if (cancelRequested && *cancelRequested) {
        outResult.metrics = captured > 0 ? analyze(out, captured) : CaptureMetrics{};
        outResult.sampleCount = captured;
        outResult.speechDetected = speechStarted && captured > 0;
        outResult.timedOutWaitingSpeech = false;
        outResult.canceled = true;
        outResult.speechMs = static_cast<uint32_t>((captured * 1000ULL) / sampleRate_);
        return true;
      }

      const size_t bytesToRead = frameSamples * sizeof(int16_t) * 2;
      const size_t bytesRead = i2s_.readBytes(reinterpret_cast<char*>(stereoSamples), bytesToRead);
      if (bytesRead == 0) {
        return false;
      }

      const size_t framesRead = bytesRead / (sizeof(int16_t) * 2);
      if (framesRead == 0) {
        return false;
      }

      for (size_t i = 0; i < framesRead; ++i) {
        const int16_t left = stereoSamples[i * 2];
        const int16_t right = stereoSamples[i * 2 + 1];
        const int32_t absLeft = left < 0 ? -static_cast<int32_t>(left) : static_cast<int32_t>(left);
        const int32_t absRight = right < 0 ? -static_cast<int32_t>(right) : static_cast<int32_t>(right);
        monoFrame[i] = absLeft >= absRight ? left : right;
      }

      const CaptureMetrics frameMetrics = analyze(monoFrame, framesRead);
      if (!speechStarted) {
        if (noiseFrames == 0) {
          noiseRmsEma = frameMetrics.rmsNorm;
        } else {
          noiseRmsEma = (noiseRmsEma * 0.90f) + (frameMetrics.rmsNorm * 0.10f);
        }
        noiseFrames++;
      }

      const float adaptiveStartRms = noiseRmsEma * 2.2f;
      const float dynamicStartRms = adaptiveStartRms > voiceRmsStart ? adaptiveStartRms : voiceRmsStart;
      const float dynamicStartPeak = dynamicStartRms * 2.7f;
      const bool frameHasVoice =
          frameMetrics.rmsNorm >= dynamicStartRms ||
          frameMetrics.peakNorm >= dynamicStartPeak ||
          frameMetrics.peakNorm >= voicePeakStartBase;
      const bool frameAboveStop =
          frameMetrics.rmsNorm >= dynamicStopRms ||
          frameMetrics.peakNorm >= dynamicStopPeak;

      if (progressCallback) {
        progressCallback(frameMetrics, speechStarted, captured, progressUserData);
      }

      if (!speechStarted) {
        if (frameHasVoice) {
          speechStarted = true;
          dynamicStopRms = voiceRmsStop;
          const float adaptiveStop = noiseRmsEma * 1.35f;
          if (adaptiveStop > dynamicStopRms) {
            dynamicStopRms = adaptiveStop;
          }
          dynamicStopPeak = dynamicStopRms * 2.7f;
          if (dynamicStopPeak < voicePeakStopBase) {
            dynamicStopPeak = voicePeakStopBase;
          }
          if (preRollSamples > 0 && preRollBuffer_ && preRollCount > 0) {
            const size_t start = (preRollWrite + preRollSamples - preRollCount) % preRollSamples;
            for (size_t i = 0; i < preRollCount && captured < maxSamples; ++i) {
              out[captured++] = preRollBuffer_[(start + i) % preRollSamples];
            }
          }
        } else {
          if (preRollSamples > 0 && preRollBuffer_) {
            for (size_t i = 0; i < framesRead; ++i) {
              preRollBuffer_[preRollWrite] = monoFrame[i];
              preRollWrite = (preRollWrite + 1) % preRollSamples;
              if (preRollCount < preRollSamples) {
                preRollCount++;
              }
            }
          }

          waitedFrames++;
          if (waitedFrames >= waitFrames) {
            outResult.metrics = CaptureMetrics{};
            outResult.sampleCount = 0;
            outResult.speechDetected = false;
            outResult.timedOutWaitingSpeech = true;
            outResult.speechMs = 0;
            return true;
          }
          continue;
        }
      }

      for (size_t i = 0; i < framesRead && captured < maxSamples; ++i) {
        out[captured++] = monoFrame[i];
      }

      if (progressCallback) {
        progressCallback(frameMetrics, speechStarted, captured, progressUserData);
      }

      if (frameAboveStop) {
        voicedFrames++;
        silenceFrames = 0;
      } else if (voicedFrames > 0) {
        silenceFrames++;
      }

      if (voicedFrames >= minSpeechFrames && silenceFrames >= trailingSilenceFrames) {
        break;
      }
    }

    outResult.metrics = analyze(out, captured);
    outResult.sampleCount = captured;
    outResult.speechDetected = speechStarted && captured > 0;
    outResult.timedOutWaitingSpeech = !speechStarted;
    outResult.canceled = false;
    outResult.speechMs = static_cast<uint32_t>((captured * 1000ULL) / sampleRate_);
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

    setAudioEnable(false);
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

  bool playPcm16Blocking(const uint8_t* pcmBytes, size_t byteCount, uint32_t sampleRate) {
    if (!ready_ || !pcmBytes || byteCount == 0) {
      return false;
    }

    if ((byteCount % sizeof(int16_t)) != 0) {
      return false;
    }

    // Hosyond ES3C28P demos keep AP/EN low during playback.
    setAudioEnable(false);

    if (!setClock(sampleRate, I2S_SLOT_MODE_MONO)) {
      return false;
    }

    // Keep playback bounded so Speaking cannot hang if the TX path stalls.
    const uint32_t startedMs = millis();
    uint32_t lastProgressMs = startedMs;
    i2s_.setTimeout(80);

    size_t played = 0;
    float outputGain = ASSISTANT_SPEAKER_OUTPUT_GAIN;
    if (outputGain < 0.2f) {
      outputGain = 0.2f;
    }
    if (outputGain > 8.0f) {
      outputGain = 8.0f;
    }
    int16_t boostedSamples[512] = {0};
    while (played < byteCount) {
      const size_t remaining = byteCount - played;
      const size_t chunkBytes = remaining > 1024 ? 1024 : remaining;
      size_t bytesWritten = 0;
      if (outputGain > 1.01f) {
        const int16_t* src = reinterpret_cast<const int16_t*>(pcmBytes + played);
        const size_t sampleCount = chunkBytes / sizeof(int16_t);
        for (size_t i = 0; i < sampleCount; ++i) {
          int32_t scaled = static_cast<int32_t>(src[i] * outputGain);
          if (scaled > 32767) {
            scaled = 32767;
          } else if (scaled < -32768) {
            scaled = -32768;
          }
          boostedSamples[i] = static_cast<int16_t>(scaled);
        }
        bytesWritten = i2s_.write(
            reinterpret_cast<const uint8_t*>(boostedSamples),
            chunkBytes);
      } else {
        bytesWritten = i2s_.write(
            reinterpret_cast<const uint8_t*>(pcmBytes + played),
            chunkBytes);
      }
      if (bytesWritten == 0) {
        const uint32_t nowMs = millis();
        const bool stalled = (nowMs - lastProgressMs) > 1800;
        const bool overtime = (nowMs - startedMs) > 20000;
        if (stalled || overtime) {
          i2s_.setTimeout(100);
          return false;
        }
        delay(1);
        continue;
      }

      played += bytesWritten;
      lastProgressMs = millis();
    }

    i2s_.setTimeout(100);
    return true;
  }

  bool prepareCaptureClock() {
    if (!ready_) {
      return false;
    }
    setAudioEnable(false);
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

  bool restartDriver() {
    if (!ready_) {
      return false;
    }

    i2s_.end();
    delay(8);
    i2s_.setPins(PIN_AUDIO_BCLK, PIN_AUDIO_LRCLK, PIN_AUDIO_DOUT, PIN_AUDIO_DIN, PIN_AUDIO_MCLK);
    i2s_.setTimeout(100);
    if (!i2s_.begin(I2S_MODE_STD, sampleRate_, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO, I2S_STD_SLOT_BOTH)) {
      ready_ = false;
      activeSampleRate_ = 0;
      activeSlotMode_ = I2S_SLOT_MODE_MONO;
      return false;
    }

    activeSampleRate_ = sampleRate_;
    activeSlotMode_ = I2S_SLOT_MODE_STEREO;
    srAdaptiveGain_ = ASSISTANT_LOCAL_WAKE_DIGITAL_GAIN > 0.2f ? ASSISTANT_LOCAL_WAKE_DIGITAL_GAIN : 1.0f;
    srLastAppliedGain_ = srAdaptiveGain_;
    srLastRawPeakNorm_ = 0.0f;
    setAudioEnable(false);
    flushIoBuffers();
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
    i2s_.setTimeout(boundedTimeout);
    const size_t got = i2s_.readBytes(reinterpret_cast<char*>(out), len);
    if (got == 0) {
      return ESP_FAIL;
    }

    // SR currently consumes stereo input. Collapse each stereo frame to the
    // dominant channel so channel polarity/wiring differences do not suppress
    // recognizer confidence.
    int16_t* samples = reinterpret_cast<int16_t*>(out);
    const size_t stereoFrames = got / (sizeof(int16_t) * 2);
    float configuredSrGain = ASSISTANT_LOCAL_WAKE_DIGITAL_GAIN;
    if (configuredSrGain < 0.2f) {
      configuredSrGain = 1.0f;
    }
    float effectiveSrGain = configuredSrGain;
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
    const float rawPeakNorm = maxAbs > 0 ? (static_cast<float>(maxAbs) / 32768.0f) : 0.0f;
    srLastRawPeakNorm_ = rawPeakNorm;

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

    if (rawPeakNorm > hotPeak) {
      srAdaptiveGain_ *= stepDown;
    } else if (rawPeakNorm < quietPeak) {
      srAdaptiveGain_ *= stepUp;
    } else {
      // Keep gain centered on configured target when level is in-range.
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
      // Keep SR input linear by backing off gain before clipping.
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
      const int32_t v = samples[i];
      const int32_t absV = v < 0 ? -v : v;
      if (absV > peak) {
        peak = absV;
      }
      sumSq += static_cast<double>(v) * static_cast<double>(v);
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
  bool recoverCaptureEnableIfLow(float lowPeakNorm = 0.0035f) {
    if (!ready_) {
      return false;
    }

    if (!setClock(sampleRate_, I2S_SLOT_MODE_STEREO)) {
      return false;
    }

    const float currentPeak = probeMicPeakNormForEnable(captureEnableHigh_);
    if (currentPeak >= lowPeakNorm) {
      setAudioEnable(captureEnableHigh_);
      return false;
    }
    return probeCaptureEnableLevel(currentPeak, true);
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
    delay(20);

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

  bool probeCaptureEnableLevel(float currentPeak, bool includeLowSignalTag) {
    const bool previous = captureEnableHigh_;
    const bool alternate = !previous;
    const float altPeak = probeMicPeakNormForEnable(alternate);

    float ratio = ASSISTANT_AUDIO_EN_AUTOPROBE_SWITCH_RATIO;
    if (ratio < 1.02f || ratio > 4.0f) {
      ratio = 1.25f;
    }
    float margin = ASSISTANT_AUDIO_EN_AUTOPROBE_SWITCH_MARGIN;
    if (margin < 0.0f || margin > 0.20f) {
      margin = 0.0025f;
    }

    const bool useAlternate =
        altPeak > (currentPeak * ratio) &&
        (altPeak - currentPeak) >= margin;

    captureEnableHigh_ = useAlternate ? alternate : previous;
    setAudioEnable(captureEnableHigh_);
    flushIoBuffers();

    Serial.println(
        String("[MIC] EN probe keep=") + (previous ? "HIGH" : "LOW") +
        " pk=" + String(currentPeak * 100.0f, 2) +
        "% alt=" + (alternate ? "HIGH" : "LOW") +
        " pk=" + String(altPeak * 100.0f, 2) +
        "% -> use " + (captureEnableHigh_ ? "HIGH" : "LOW") +
        (includeLowSignalTag ? " (low-signal recover)" : ""));
    return captureEnableHigh_ != previous;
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
  static const size_t kPreRollMaxSamples_ = 8192;
  int16_t* preRollBuffer_ = nullptr;
  size_t preRollBufferCapacity_ = 0;
  bool preRollBufferInPsram_ = false;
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
