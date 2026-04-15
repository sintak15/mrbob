#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <Wire.h>
#include <esp_heap_caps.h>

#include "assistant_config.h"
#include "board_pins.h"
#include "es8311_codec.h"
#include "i2s_mic_capture.h"

#if __has_include("secrets.h")
#include "secrets.h"
#else
#include "secrets.example.h"
#endif

#ifndef HA_BASE_URL
#define HA_BASE_URL ""
#endif

#ifndef HA_ACCESS_TOKEN
#define HA_ACCESS_TOKEN ""
#endif

#ifndef HA_STT_PROVIDER
#define HA_STT_PROVIDER ""
#endif

#ifndef HA_LANGUAGE
#define HA_LANGUAGE "en-US"
#endif

#ifndef HA_STT_LANGUAGE
#define HA_STT_LANGUAGE HA_LANGUAGE
#endif

#ifndef HA_AGENT_ID
#define HA_AGENT_ID ""
#endif

#ifndef HA_TTS_ENGINE_ID
#define HA_TTS_ENGINE_ID ""
#endif

#ifndef HA_TTS_VOICE
#define HA_TTS_VOICE ""
#endif

#ifndef HA_TTS_GENDER
#define HA_TTS_GENDER ""
#endif

class HaVoiceClient {
 public:
  bool begin() {
    if (ready_) {
      return true;
    }

    pinMode(PIN_AUDIO_ENABLE, OUTPUT);
    digitalWrite(PIN_AUDIO_ENABLE, LOW);

    Wire.begin(PIN_TOUCH_SDA, PIN_TOUCH_SCL);
    Wire.setClock(100000);

    if (!codec_.begin(Wire, kLocalSpeechCodecAddress)) {
      status_ = "HA voice codec detect failed";
      return false;
    }
    if (!capture_.begin(codec_, kLocalSpeechSampleRate)) {
      status_ = "HA voice I2S init failed";
      return false;
    }

    Wire.setClock(400000);
    capture_.prepareCaptureClock();
    capture_.flushIoBuffers();

    if (!captureBuffer_) {
      const size_t captureBytes =
          static_cast<size_t>(kHaVoiceCaptureMaxSeconds) *
          static_cast<size_t>(kLocalSpeechSampleRate) *
          sizeof(int16_t);
      if (psramFound()) {
        captureBuffer_ = static_cast<int16_t*>(
            heap_caps_malloc(captureBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        captureBufferInPsram_ = captureBuffer_ != nullptr;
      }
      if (!captureBuffer_) {
        captureBuffer_ = static_cast<int16_t*>(
            heap_caps_malloc(captureBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        captureBufferInPsram_ = false;
      }
      if (!captureBuffer_) {
        status_ = "HA voice buffer alloc failed";
        return false;
      }
      captureBufferCapacity_ = captureBytes / sizeof(int16_t);
    }

    ready_ = true;
    status_ = "HA voice ready";
    return true;
  }

  bool isReady() const {
    return ready_;
  }

  bool isConfigured() const {
    return trimmedConfig(HA_BASE_URL).length() > 0 &&
           trimmedConfig(HA_ACCESS_TOKEN).length() > 0 &&
           trimmedConfig(HA_STT_PROVIDER).length() > 0;
  }

  bool canSpeak() const {
    return isConfigured() && trimmedConfig(HA_TTS_ENGINE_ID).length() > 0;
  }

  const String& status() const {
    return status_;
  }

  String statusLine() const {
    String line = ready_ ? "ha:on" : "ha:off";
    line += " | ";
    line += status_;
    line += " | cfg=";
    line += isConfigured() ? "yes" : "no";
    line += " | wifi=";
    line += WiFi.status() == WL_CONNECTED ? "on" : "off";
    if (captureBufferCapacity_ > 0) {
      line += " | cap=";
      line += String(captureBufferCapacity_ / static_cast<size_t>(kLocalSpeechSampleRate));
      line += "s";
      line += " | buf=";
      line += captureBufferInPsram_ ? "psram" : "internal";
    }
    if (lastRoundTripMs_ > 0) {
      line += " | last=";
      line += String(lastRoundTripMs_);
      line += "ms";
    }
    return line;
  }

  String timingLine() const {
    String line = "ha timing";
    line += " | cap=";
    line += String(lastCaptureMs_);
    line += "ms | stt=";
    line += String(lastSttMs_);
    line += "ms | conv=";
    line += String(lastConversationMs_);
    line += "ms | tts_url=";
    line += String(lastTtsUrlMs_);
    line += "ms | tts_play=";
    line += String(lastTtsPlaybackMs_);
    line += "ms | total=";
    line += String(lastRoundTripMs_);
    line += "ms";
    return line;
  }

  void beginRoundTrip() {
    roundTripStartedAtMs_ = millis();
    lastCaptureMs_ = 0;
    lastSttMs_ = 0;
    lastConversationMs_ = 0;
    lastTtsUrlMs_ = 0;
    lastTtsPlaybackMs_ = 0;
    lastRoundTripMs_ = 0;
  }

  void finishRoundTrip() {
    if (roundTripStartedAtMs_ != 0) {
      lastRoundTripMs_ = millis() - roundTripStartedAtMs_;
    }
  }

  bool captureAndTranscribe(String& outTranscript, String& outError) {
    outTranscript = "";
    outError = "";

    if (!isConfigured()) {
      outError = "Home Assistant STT not configured";
      return false;
    }
    if (WiFi.status() != WL_CONNECTED) {
      outError = "Wi-Fi is offline";
      return false;
    }
    if (!begin()) {
      outError = status_;
      return false;
    }

    CaptureVadConfig vad;
    vad.startRmsNorm = 0.012f;
    vad.stopRmsNorm = 0.007f;
    vad.frameMs = 20;
    vad.maxWaitMs = kHaVoiceCaptureMaxWaitMs;
    vad.trailingSilenceMs = kHaVoiceCaptureTrailingSilenceMs;
    vad.minSpeechMs = kHaVoiceCaptureMinSpeechMs;
    vad.preRollMs = kHaVoiceCapturePreRollMs;

    CaptureResult captureResult;
    status_ = "Capturing voice";
    const uint32_t captureStartedAtMs = millis();
    if (!capture_.captureVoiceCommand(
            captureBuffer_,
            captureBufferCapacity_,
            vad,
            captureResult,
            nullptr,
            nullptr,
            nullptr,
            true)) {
      outError = "Microphone capture failed";
      status_ = outError;
      return false;
    }
    lastCaptureMs_ = millis() - captureStartedAtMs;

    if (captureResult.canceled) {
      outError = "Voice capture cancelled";
      status_ = outError;
      return false;
    }
    if (!captureResult.speechDetected || captureResult.sampleCount == 0) {
      outError = captureResult.timedOutWaitingSpeech ? "I didn't hear speech." : "Voice capture was empty.";
      status_ = outError;
      return false;
    }

    status_ = "Uploading STT";
    const uint32_t sttStartedAtMs = millis();
    if (!homeAssistantStt(captureBuffer_, captureResult.sampleCount, outTranscript, outError)) {
      lastSttMs_ = millis() - sttStartedAtMs;
      status_ = outError;
      return false;
    }
    lastSttMs_ = millis() - sttStartedAtMs;

    status_ = "Transcript ready";
    return true;
  }

  bool conversation(const String& text, String& outReply, String& outError) {
    const uint32_t startedAtMs = millis();
    const bool ok = homeAssistantConversation(text, outReply, outError);
    lastConversationMs_ = millis() - startedAtMs;
    return ok;
  }

  bool speakText(const String& text, String& outError) {
    outError = "";
    if (!canSpeak()) {
      outError = "Home Assistant TTS not configured";
      return false;
    }

    String url;
    const uint32_t ttsUrlStartedAtMs = millis();
    if (!homeAssistantTtsGetUrl(text, url, outError)) {
      lastTtsUrlMs_ = millis() - ttsUrlStartedAtMs;
      status_ = outError;
      return false;
    }
    lastTtsUrlMs_ = millis() - ttsUrlStartedAtMs;
    const uint32_t playbackStartedAtMs = millis();
    if (!homeAssistantPlayTtsWav(url, outError)) {
      lastTtsPlaybackMs_ = millis() - playbackStartedAtMs;
      status_ = outError;
      return false;
    }
    lastTtsPlaybackMs_ = millis() - playbackStartedAtMs;
    status_ = "TTS played";
    return true;
  }

 private:
  class WavUploadStream : public Stream {
   public:
    WavUploadStream(const int16_t* samples, size_t sampleCount, uint32_t sampleRate)
        : pcmBytes_(reinterpret_cast<const uint8_t*>(samples)),
          pcmSizeBytes_(sampleCount * sizeof(int16_t)),
          cursor_(0) {
      writeWavHeader(header_, pcmSizeBytes_, sampleRate);
    }

    size_t totalSize() const {
      return sizeof(header_) + pcmSizeBytes_;
    }

    int available() override {
      const size_t remaining = totalSize() - cursor_;
      return remaining > 0x7FFFFFFF ? 0x7FFFFFFF : static_cast<int>(remaining);
    }

    int peek() override {
      if (cursor_ >= totalSize()) {
        return -1;
      }
      return byteAt(cursor_);
    }

    int read() override {
      if (cursor_ >= totalSize()) {
        return -1;
      }
      return byteAt(cursor_++);
    }

    size_t readBytes(char* buffer, size_t length) override {
      if (!buffer || length == 0 || cursor_ >= totalSize()) {
        return 0;
      }

      const size_t remaining = totalSize() - cursor_;
      const size_t toCopy = length < remaining ? length : remaining;
      size_t copied = 0;

      while (copied < toCopy) {
        if (cursor_ < sizeof(header_)) {
          const size_t headerRemain = sizeof(header_) - cursor_;
          const size_t chunk = (toCopy - copied) < headerRemain ? (toCopy - copied) : headerRemain;
          memcpy(buffer + copied, header_ + cursor_, chunk);
          cursor_ += chunk;
          copied += chunk;
        } else {
          const size_t pcmOffset = cursor_ - sizeof(header_);
          const size_t pcmRemain = pcmSizeBytes_ - pcmOffset;
          const size_t chunk = (toCopy - copied) < pcmRemain ? (toCopy - copied) : pcmRemain;
          memcpy(buffer + copied, pcmBytes_ + pcmOffset, chunk);
          cursor_ += chunk;
          copied += chunk;
        }
      }

      return copied;
    }

    size_t write(uint8_t b) override {
      (void)b;
      return 0;
    }

   private:
    static void writeWavHeader(uint8_t* header, size_t dataBytes, uint32_t sampleRate) {
      const uint16_t audioFormatPcm = 1;
      const uint16_t channels = 1;
      const uint16_t bitsPerSample = 16;
      const uint32_t byteRate = sampleRate * channels * (bitsPerSample / 8);
      const uint16_t blockAlign = channels * (bitsPerSample / 8);
      const uint32_t riffChunkSize = 36 + dataBytes;

      memcpy(header + 0, "RIFF", 4);
      memcpy(header + 4, &riffChunkSize, 4);
      memcpy(header + 8, "WAVE", 4);
      memcpy(header + 12, "fmt ", 4);

      const uint32_t fmtChunkSize = 16;
      memcpy(header + 16, &fmtChunkSize, 4);
      memcpy(header + 20, &audioFormatPcm, 2);
      memcpy(header + 22, &channels, 2);
      memcpy(header + 24, &sampleRate, 4);
      memcpy(header + 28, &byteRate, 4);
      memcpy(header + 32, &blockAlign, 2);
      memcpy(header + 34, &bitsPerSample, 2);
      memcpy(header + 36, "data", 4);
      memcpy(header + 40, &dataBytes, 4);
    }

    uint8_t byteAt(size_t idx) const {
      if (idx < sizeof(header_)) {
        return header_[idx];
      }
      return pcmBytes_[idx - sizeof(header_)];
    }

    uint8_t header_[44] = {0};
    const uint8_t* pcmBytes_;
    size_t pcmSizeBytes_;
    size_t cursor_;
  };

  static String trimmedConfig(const char* value) {
    String out = value ? String(value) : String();
    out.trim();
    return out;
  }

  static String joinedUrl(const String& base, const String& path) {
    if (base.length() == 0) {
      return path;
    }
    if (path.length() == 0) {
      return base;
    }

    const bool baseEnds = base.endsWith("/");
    const bool pathStarts = path.startsWith("/");
    if (baseEnds && pathStarts) {
      return base + path.substring(1);
    }
    if (!baseEnds && !pathStarts) {
      return base + "/" + path;
    }
    return base + path;
  }

  static String authHeaderValue() {
    const String token = trimmedConfig(HA_ACCESS_TOKEN);
    return token.length() > 0 ? (String("Bearer ") + token) : String();
  }

  static String sttLanguageConfig() {
    String lang = trimmedConfig(HA_STT_LANGUAGE);
    if (lang.length() == 0) {
      lang = trimmedConfig(HA_LANGUAGE);
    }
    return lang;
  }

  static String normalizedTtsVoice(const String& engineId, const String& rawVoice) {
    String voice = rawVoice;
    voice.trim();
    if (voice.length() == 0) {
      return voice;
    }

    if (engineId == "tts.home_assistant_cloud") {
      const int firstDash = voice.indexOf('-');
      const int secondDash = firstDash >= 0 ? voice.indexOf('-', firstDash + 1) : -1;
      if (firstDash > 0 && secondDash > (firstDash + 1)) {
        voice = voice.substring(secondDash + 1);
        voice.trim();
      }
    }

    return voice;
  }

  static bool beginHttp(
      HTTPClient& http,
      WiFiClient& plainClient,
      WiFiClientSecure& secureClient,
      const String& url) {
    if (url.startsWith("https://")) {
      secureClient.setInsecure();
      return http.begin(secureClient, url);
    }
    return http.begin(plainClient, url);
  }

  static bool normalizeUrl(String& url) {
    if (url.length() == 0) {
      return false;
    }
    if (!url.startsWith("http://") && !url.startsWith("https://")) {
      if (!url.startsWith("/")) {
        url = "/" + url;
      }
      url = joinedUrl(trimmedConfig(HA_BASE_URL), url);
    }
    return true;
  }

  static uint16_t readLe16(const uint8_t* in) {
    return static_cast<uint16_t>(in[0]) | (static_cast<uint16_t>(in[1]) << 8);
  }

  static uint32_t readLe32(const uint8_t* in) {
    return static_cast<uint32_t>(in[0]) |
           (static_cast<uint32_t>(in[1]) << 8) |
           (static_cast<uint32_t>(in[2]) << 16) |
           (static_cast<uint32_t>(in[3]) << 24);
  }

  static bool readExactFromStream(Stream& stream, uint8_t* out, size_t len, uint32_t timeoutMs) {
    if (!out || len == 0) {
      return len == 0;
    }

    size_t total = 0;
    uint32_t lastProgressMs = millis();
    while (total < len) {
      const size_t n = stream.readBytes(reinterpret_cast<char*>(out + total), len - total);
      if (n > 0) {
        total += n;
        lastProgressMs = millis();
        continue;
      }
      if ((millis() - lastProgressMs) > timeoutMs) {
        return false;
      }
      delay(1);
    }
    return true;
  }

  static bool discardStreamBytes(Stream& stream, size_t len, uint32_t timeoutMs) {
    uint8_t scratch[128] = {0};
    size_t remaining = len;
    while (remaining > 0) {
      const size_t chunk = remaining < sizeof(scratch) ? remaining : sizeof(scratch);
      if (!readExactFromStream(stream, scratch, chunk, timeoutMs)) {
        return false;
      }
      remaining -= chunk;
    }
    return true;
  }

  bool streamWavPcmToSpeaker(
      Stream& stream,
      uint32_t dataBytes,
      uint16_t channels,
      uint32_t sampleRate,
      String& outError,
      uint32_t maxPlaybackMs) {
    if (channels != 1 && channels != 2) {
      outError = "WAV channels unsupported";
      return false;
    }

    const bool unknownDataLen = (dataBytes == 0);
    const size_t frameBytes = channels * sizeof(int16_t);
    static const size_t kChunkBytes = 2048;
    static int16_t inSamples[kChunkBytes / sizeof(int16_t)] = {0};
    static int16_t monoSamples[1024] = {0};

    uint32_t remaining = dataBytes;
    uint32_t lastProgressMs = millis();
    const uint32_t startedMs = lastProgressMs;
    uint32_t resamplePhase = 0;
    size_t resampleOutCount = 0;
    size_t totalStreamed = 0;

    while (unknownDataLen || remaining > 0) {
      if (maxPlaybackMs > 0 && (millis() - startedMs) > maxPlaybackMs) {
        outError = "WAV playback deadline";
        return false;
      }

      size_t toRead = unknownDataLen ? kChunkBytes : (remaining < kChunkBytes ? remaining : kChunkBytes);
      toRead -= (toRead % frameBytes);
      if (toRead == 0) {
        break;
      }

      size_t readBytes = 0;
      if (unknownDataLen) {
        const int availableNow = stream.available();
        if (availableNow <= 0) {
          if ((millis() - lastProgressMs) > 1500) {
            break;
          }
          delay(2);
          continue;
        }
        const size_t readable = static_cast<size_t>(availableNow);
        const size_t readTarget = readable < toRead ? readable : toRead;
        readBytes = stream.readBytes(reinterpret_cast<char*>(inSamples), readTarget);
        if (readBytes == 0) {
          if ((millis() - lastProgressMs) > 1500) {
            break;
          }
          delay(2);
          continue;
        }
      } else {
        if (!readExactFromStream(stream, reinterpret_cast<uint8_t*>(inSamples), toRead, 12000)) {
          outError = "WAV stream timeout";
          return false;
        }
        readBytes = toRead;
      }

      lastProgressMs = millis();
      totalStreamed += readBytes;

      const size_t playableBytes = readBytes - (readBytes % frameBytes);
      if (playableBytes == 0) {
        continue;
      }

      if (sampleRate == kLocalSpeechSampleRate && channels == 1) {
        const size_t sampleCount = playableBytes / sizeof(int16_t);
        if (!capture_.playPcm16Blocking(
                reinterpret_cast<const uint8_t*>(inSamples),
                sampleCount * sizeof(int16_t),
                kLocalSpeechSampleRate)) {
          outError = "PCM playback failed";
          return false;
        }
      } else if (sampleRate == kLocalSpeechSampleRate && channels == 2) {
        const size_t frameCount = playableBytes / (2 * sizeof(int16_t));
        for (size_t i = 0; i < frameCount; ++i) {
          const int32_t mix = static_cast<int32_t>(inSamples[i * 2]) +
                              static_cast<int32_t>(inSamples[i * 2 + 1]);
          monoSamples[i] = static_cast<int16_t>(mix / 2);
        }
        if (!capture_.playPcm16Blocking(
                reinterpret_cast<const uint8_t*>(monoSamples),
                frameCount * sizeof(int16_t),
                kLocalSpeechSampleRate)) {
          outError = "Stereo downmix playback failed";
          return false;
        }
      } else {
        const size_t inFrames = playableBytes / frameBytes;
        for (size_t i = 0; i < inFrames; ++i) {
          int16_t mono = 0;
          if (channels == 1) {
            mono = inSamples[i];
          } else {
            const int32_t mix = static_cast<int32_t>(inSamples[i * 2]) +
                                static_cast<int32_t>(inSamples[i * 2 + 1]);
            mono = static_cast<int16_t>(mix / 2);
          }

          resamplePhase += kLocalSpeechSampleRate;
          while (resamplePhase >= sampleRate) {
            monoSamples[resampleOutCount++] = mono;
            resamplePhase -= sampleRate;
            if (resampleOutCount >= (sizeof(monoSamples) / sizeof(monoSamples[0]))) {
              if (!capture_.playPcm16Blocking(
                      reinterpret_cast<const uint8_t*>(monoSamples),
                      resampleOutCount * sizeof(int16_t),
                      kLocalSpeechSampleRate)) {
                outError = "Resample playback failed";
                return false;
              }
              resampleOutCount = 0;
            }
          }
        }
      }

      if (!unknownDataLen) {
        remaining -= static_cast<uint32_t>(readBytes);
      }
      yield();
    }

    if (resampleOutCount > 0) {
      if (!capture_.playPcm16Blocking(
              reinterpret_cast<const uint8_t*>(monoSamples),
              resampleOutCount * sizeof(int16_t),
              kLocalSpeechSampleRate)) {
        outError = "Resample playback failed";
        return false;
      }
    }

    if (totalStreamed == 0) {
      outError = "WAV has no data";
      return false;
    }
    return true;
  }

  bool playWavFromStream(Stream& stream, String& outError, uint32_t maxPlaybackMs) {
    const uint32_t startedMs = millis();
    uint8_t riff[12] = {0};
    if (!readExactFromStream(stream, riff, sizeof(riff), 9000)) {
      outError = "WAV header timeout";
      return false;
    }

    if (memcmp(riff + 0, "RIFF", 4) != 0 || memcmp(riff + 8, "WAVE", 4) != 0) {
      outError = "Not a WAV file";
      return false;
    }

    bool fmtSeen = false;
    uint16_t wavFormat = 0;
    uint16_t wavChannels = 0;
    uint16_t wavBitsPerSample = 0;
    uint32_t wavSampleRate = 0;

    while (true) {
      if (maxPlaybackMs > 0 && (millis() - startedMs) > maxPlaybackMs) {
        outError = "WAV parse deadline";
        return false;
      }

      uint8_t chunkHeader[8] = {0};
      if (!readExactFromStream(stream, chunkHeader, sizeof(chunkHeader), 9000)) {
        outError = "WAV chunk timeout";
        return false;
      }

      const uint32_t chunkSize = readLe32(chunkHeader + 4);
      if (memcmp(chunkHeader, "fmt ", 4) == 0) {
        if (chunkSize < 16) {
          outError = "WAV fmt too short";
          return false;
        }
        uint8_t fmt[16] = {0};
        if (!readExactFromStream(stream, fmt, sizeof(fmt), 9000)) {
          outError = "WAV fmt read failed";
          return false;
        }

        wavFormat = readLe16(fmt + 0);
        wavChannels = readLe16(fmt + 2);
        wavSampleRate = readLe32(fmt + 4);
        wavBitsPerSample = readLe16(fmt + 14);
        fmtSeen = true;

        if (chunkSize > 16 && !discardStreamBytes(stream, chunkSize - 16, 9000)) {
          outError = "WAV fmt skip failed";
          return false;
        }
      } else if (memcmp(chunkHeader, "data", 4) == 0) {
        if (!fmtSeen) {
          outError = "WAV missing fmt";
          return false;
        }
        if (wavFormat != 1 || wavBitsPerSample != 16) {
          outError = "WAV format unsupported";
          return false;
        }
        return streamWavPcmToSpeaker(
            stream,
            chunkSize,
            wavChannels,
            wavSampleRate,
            outError,
            maxPlaybackMs);
      } else {
        if (!discardStreamBytes(stream, chunkSize, 9000)) {
          outError = "WAV chunk skip failed";
          return false;
        }
      }

      if ((chunkSize & 1U) != 0U && !discardStreamBytes(stream, 1, 2000)) {
        outError = "WAV pad skip failed";
        return false;
      }
    }
  }

  bool homeAssistantStt(const int16_t* samples, size_t sampleCount, String& outText, String& outError) {
    outText = "";
    outError = "";

    const String endpoint = joinedUrl(trimmedConfig(HA_BASE_URL), String("/api/stt/") + trimmedConfig(HA_STT_PROVIDER));
    const String authHeader = authHeaderValue();
    if (endpoint.length() == 0 || authHeader.length() == 0) {
      outError = "Home Assistant STT config missing";
      return false;
    }

    const String speechHeader = String("language=") + sttLanguageConfig() +
                                ";format=wav;codec=pcm;bit_rate=16;sample_rate=16000;channel=1";

    HTTPClient http;
    WiFiClient plainClient;
    WiFiClientSecure secureClient;
    if (!beginHttp(http, plainClient, secureClient, endpoint)) {
      outError = "STT HTTP begin failed";
      return false;
    }

    http.setReuse(false);
    http.useHTTP10(true);
    http.setConnectTimeout(12000);
    http.setTimeout(20000);
    http.addHeader("Authorization", authHeader);
    http.addHeader("Content-Type", "audio/wav");
    http.addHeader("X-Speech-Content", speechHeader);

    WavUploadStream wavStream(samples, sampleCount, kLocalSpeechSampleRate);
    const int code = http.sendRequest("POST", &wavStream, wavStream.totalSize());
    const String response = (code >= 200 && code <= 599) ? http.getString() : "";
    http.end();

    if (code < 200 || code > 299) {
      outError = String("STT HTTP ") + code;
      if (response.length() > 0) {
        outError += ": " + response;
      }
      return false;
    }

    DynamicJsonDocument doc(2048);
    if (deserializeJson(doc, response)) {
      outError = "STT JSON parse failed";
      return false;
    }

    outText = doc["text"] | "";
    outText.trim();
    if (outText.length() == 0) {
      outError = "STT returned empty text";
      return false;
    }
    return true;
  }

  bool homeAssistantConversation(const String& text, String& outReply, String& outError) {
    outReply = "";
    outError = "";

    const String endpoint = joinedUrl(trimmedConfig(HA_BASE_URL), "/api/conversation/process");
    const String authHeader = authHeaderValue();
    if (endpoint.length() == 0 || authHeader.length() == 0) {
      outError = "Home Assistant conversation config missing";
      return false;
    }

    DynamicJsonDocument req(768);
    req["text"] = text;
    req["language"] = trimmedConfig(HA_LANGUAGE);
    if (trimmedConfig(HA_AGENT_ID).length() > 0) {
      req["agent_id"] = trimmedConfig(HA_AGENT_ID);
    }
    if (conversationId_.length() > 0) {
      req["conversation_id"] = conversationId_;
    }

    String body;
    serializeJson(req, body);

    HTTPClient http;
    WiFiClient plainClient;
    WiFiClientSecure secureClient;
    if (!beginHttp(http, plainClient, secureClient, endpoint)) {
      outError = "Conversation HTTP begin failed";
      return false;
    }

    http.setReuse(false);
    http.setConnectTimeout(12000);
    http.setTimeout(20000);
    http.addHeader("Authorization", authHeader);
    http.addHeader("Content-Type", "application/json");

    const int code = http.POST(body);
    const String response = (code >= 200 && code <= 599) ? http.getString() : "";
    http.end();

    if (code < 200 || code > 299) {
      outError = String("Conversation HTTP ") + code;
      if (response.length() > 0) {
        outError += ": " + response;
      }
      return false;
    }

    DynamicJsonDocument doc(4096);
    if (deserializeJson(doc, response)) {
      outError = "Conversation JSON parse failed";
      return false;
    }

    conversationId_ = doc["conversation_id"] | "";
    outReply = doc["response"]["speech"]["plain"]["speech"] | "";
    if (outReply.length() == 0) {
      outReply = doc["response"]["data"]["message"] | "";
    }
    outReply.trim();
    if (outReply.length() == 0) {
      outError = "Conversation reply empty";
      return false;
    }
    return true;
  }

  bool homeAssistantTtsGetUrl(const String& text, String& outUrl, String& outError) {
    outUrl = "";
    outError = "";

    const String endpoint = joinedUrl(trimmedConfig(HA_BASE_URL), "/api/tts_get_url");
    const String authHeader = authHeaderValue();
    const String ttsEngine = trimmedConfig(HA_TTS_ENGINE_ID);
    const String configuredVoice = normalizedTtsVoice(ttsEngine, trimmedConfig(HA_TTS_VOICE));
    const String configuredGender = trimmedConfig(HA_TTS_GENDER);
    if (endpoint.length() == 0 || authHeader.length() == 0 || ttsEngine.length() == 0) {
      outError = "Home Assistant TTS config missing";
      return false;
    }

    DynamicJsonDocument req(640);
    req["engine_id"] = ttsEngine;
    req["message"] = text;
    req["language"] = trimmedConfig(HA_LANGUAGE);
    JsonObject options = req.createNestedObject("options");
    options["preferred_format"] = "wav";
    if (configuredVoice.length() > 0) {
      options["voice"] = configuredVoice;
    }
    if (configuredGender.length() > 0) {
      options["gender"] = configuredGender;
    }

    String body;
    serializeJson(req, body);

    HTTPClient http;
    WiFiClient plainClient;
    WiFiClientSecure secureClient;
    if (!beginHttp(http, plainClient, secureClient, endpoint)) {
      outError = "TTS URL begin failed";
      return false;
    }

    http.setReuse(false);
    http.setConnectTimeout(12000);
    http.setTimeout(20000);
    http.addHeader("Authorization", authHeader);
    http.addHeader("Content-Type", "application/json");

    const int code = http.POST(body);
    const String response = (code >= 200 && code <= 599) ? http.getString() : "";
    http.end();

    if (code < 200 || code > 299) {
      outError = String("TTS URL HTTP ") + code;
      if (response.length() > 0) {
        outError += ": " + response;
      }
      return false;
    }

    DynamicJsonDocument doc(2048);
    if (deserializeJson(doc, response)) {
      outError = "TTS URL JSON parse failed";
      return false;
    }

    outUrl = doc["url"] | "";
    if (outUrl.length() == 0) {
      outUrl = doc["path"] | "";
    }
    if (!normalizeUrl(outUrl)) {
      outError = "TTS URL missing";
      return false;
    }

    String lowered = outUrl;
    lowered.toLowerCase();
    if (lowered.endsWith(".mp3")) {
      outError = "TTS returned MP3 URL";
      return false;
    }
    return true;
  }

  bool homeAssistantPlayTtsWav(const String& ttsUrl, String& outError) {
    outError = "";

    String resolved = ttsUrl;
    if (!normalizeUrl(resolved)) {
      outError = "TTS URL invalid";
      return false;
    }

    HTTPClient http;
    WiFiClient plainClient;
    WiFiClientSecure secureClient;
    if (!beginHttp(http, plainClient, secureClient, resolved)) {
      outError = "TTS WAV begin failed";
      return false;
    }

    http.setReuse(false);
    http.useHTTP10(true);
    http.setConnectTimeout(12000);
    http.setTimeout(20000);
    http.addHeader("Authorization", authHeaderValue());
    const char* wantedHeaders[] = {"Content-Type"};
    http.collectHeaders(wantedHeaders, 1);

    const int code = http.GET();
    if (code < 200 || code > 299) {
      outError = String("TTS WAV HTTP ") + code;
      const String body = (code >= 200 && code <= 599) ? http.getString() : "";
      if (body.length() > 0) {
        outError += ": " + body;
      }
      http.end();
      return false;
    }

    const String contentType = http.header("Content-Type");
    if (contentType.length() > 0 &&
        contentType.indexOf("audio/wav") < 0 &&
        contentType.indexOf("audio/x-wav") < 0 &&
        contentType.indexOf("audio/wave") < 0) {
      outError = "TTS content-type not WAV: " + contentType;
      http.end();
      return false;
    }

    Stream* wavStream = http.getStreamPtr();
    if (!wavStream) {
      outError = "TTS stream unavailable";
      http.end();
      return false;
    }

    const bool ok = playWavFromStream(*wavStream, outError, 25000);
    http.end();
    return ok;
  }

  Es8311Codec codec_;
  I2SMicCapture capture_;
  int16_t* captureBuffer_ = nullptr;
  size_t captureBufferCapacity_ = 0;
  bool captureBufferInPsram_ = false;
  bool ready_ = false;
  uint32_t lastCaptureMs_ = 0;
  uint32_t lastSttMs_ = 0;
  uint32_t lastConversationMs_ = 0;
  uint32_t lastTtsUrlMs_ = 0;
  uint32_t lastTtsPlaybackMs_ = 0;
  uint32_t lastRoundTripMs_ = 0;
  uint32_t roundTripStartedAtMs_ = 0;
  String status_ = "HA voice idle";
  String conversationId_;
};
