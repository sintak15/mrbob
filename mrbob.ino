#include <Arduino.h>

#include "assistant_config.h"
#include "assistant_runtime.h"
#include "assistant_types.h"
#include "board_pins.h"
#include "direct_lcd_smoke.h"
#include "ha_voice_client.h"
#include "local_intents.h"
#include "local_speech_engine.h"
#include "rgb_led.h"
#include "tft_display.h"
#include "wifi_settings_manager.h"

namespace {

AssistantRuntime assistant;
HaVoiceClient haVoice;
LocalSpeechEngine speechEngine;
RgbLed rgbLed;
DirectLcdSmoke directLcdSmoke;
TftDisplay tftDisplay;
WifiSettingsManager wifiSettings;
String serialBuffer;

void printBanner() {
  Serial.println();
  Serial.println("MrBob organizer + push-to-talk voice");
  Serial.println("Press BOOT to start listening. Press it again to stop.");
  Serial.println("Type :listen in Serial to simulate BOOT, then try bare commands like:");
  Serial.println("save note buy milk | show tasks | show today | nevermind");
  Serial.println("Debug cache seeding: :today <text> | :tasks <text> | :status | :listen | :cancel | :speech");
  Serial.println();
}

void printDecision(const String& transcript, const AssistantDecision& decision) {
  Serial.print("input: ");
  Serial.println(transcript);

  Serial.print("normalized: ");
  Serial.println(local_intents::normalizeTranscript(transcript));

  Serial.print("intent: ");
  Serial.println(assistantIntentName(decision.match.intent));

  Serial.print("action: ");
  Serial.println(assistantActionName(decision.action));

  Serial.print("match phrase: ");
  Serial.println(decision.match.phrase ? decision.match.phrase : "(none)");

  Serial.print("reply: ");
  Serial.println(decision.reply);

  Serial.print("state: ");
  Serial.println(assistant.stateName());
  Serial.println();
}

void handleTranscriptLine(const String& transcript) {
  const AssistantDecision decision = assistant.handleTranscript(transcript);
  if (decision.reply.length() == 0 && decision.match.intent == AssistantIntent::None) {
    return;
  }
  printDecision(transcript, decision);
}

void onLocalSpeechPhrase(const String& phrase, void* userData) {
  (void)userData;
  handleTranscriptLine(phrase);
}

bool preferHaVoicePath() {
  return haVoice.isConfigured();
}

void renderPanel(uint32_t nowMs) {
  TftDisplay::Panel panel;
  panel.state = assistant.state();
  panel.stateReason = assistant.lastStateReason();
  panel.lastReply = assistant.lastReply();
  panel.wifiConnected = wifiSettings.isConnected();
  panel.wifiBusy = wifiSettings.isBusy();
  panel.wifiConfiguredSsid = wifiSettings.configuredSsid();
  panel.wifiActiveSsid = wifiSettings.activeSsid();
  panel.wifiIpAddress = wifiSettings.ipAddress();
  panel.wifiStatusText = wifiSettings.statusText();
  panel.batteryPercent = assistant.batteryPercent();
  panel.batteryValid = assistant.batteryValid();
  panel.noteCount = assistant.noteCount();
  panel.wakeSessionOpen = assistant.wakeSessionOpen();
  panel.todaySummary = assistant.todaySummary();
  panel.tasksSummary = assistant.tasksSummary();
  panel.lastNote = assistant.lastNote();
  panel.lastSyncAtMs = assistant.lastSyncAtMs();
  panel.uptimeMs = nowMs;
  tftDisplay.poll(panel, nowMs);
}

bool shouldRunSpeechNow() {
  if (preferHaVoicePath()) {
    return false;
  }
  const AssistantState state = assistant.state();
  return assistant.wakeSessionOpen() ||
         state == AssistantState::Thinking ||
         state == AssistantState::Speaking ||
         state == AssistantState::Recording ||
         state == AssistantState::Syncing;
}

void syncSpeechMode() {
  const bool shouldRun = kAssistantEnableLocalSpeech && shouldRunSpeechNow();
  if (shouldRun && !speechEngine.isRunning()) {
    const bool started = speechEngine.begin(onLocalSpeechPhrase, nullptr);
    Serial.println(speechEngine.statusLine());
    if (started) {
      Serial.println("[VOICE] Push-to-talk session active.");
      Serial.println();
    }
  } else if (!shouldRun && speechEngine.isRunning()) {
    speechEngine.end();
    Serial.println("[VOICE] Speech idle.");
    Serial.println(speechEngine.statusLine());
    Serial.println();
  }

  if (speechEngine.isRunning()) {
    speechEngine.setRecognitionContext(
        assistant.wakeSessionOpen(),
        local_intents::stateIsBusy(assistant.state()));
  }
}

void runHaVoiceCycle() {
  haVoice.beginRoundTrip();
  String transcript;
  String sttError;
  if (!haVoice.captureAndTranscribe(transcript, sttError)) {
    haVoice.finishRoundTrip();
    if (sttError == "Voice capture cancelled") {
      assistant.cancelVoiceSession();
      Serial.println("[HA] Capture cancelled from BOOT button.");
      Serial.println(haVoice.timingLine());
      Serial.println();
      return;
    }
    assistant.failReply(sttError.length() > 0 ? sttError : String("Speech capture failed."),
                        "Home Assistant STT failed");
    Serial.println(String("[HA] STT failed: ") + sttError);
    Serial.println(haVoice.timingLine());
    Serial.println();
    return;
  }

  Serial.print("ha transcript: ");
  Serial.println(transcript);

  const AssistantDecision decision = assistant.handleTranscript(transcript);
  if (decision.reply.length() > 0 || decision.match.intent != AssistantIntent::None) {
    printDecision(transcript, decision);
  }

  String finalReply = decision.reply;
  bool shouldSpeak = finalReply.length() > 0 &&
                     assistant.state() != AssistantState::Recording &&
                     assistant.state() != AssistantState::Syncing;

  if (decision.action == AssistantAction::ReachOutToHa) {
    assistant.setThinking("Reaching Home Assistant");
    String remoteReply;
    String convError;
    if (!haVoice.conversation(transcript, remoteReply, convError)) {
      haVoice.finishRoundTrip();
      assistant.failReply(
          convError.length() > 0 ? convError : String("Home Assistant conversation failed."),
          "Home Assistant conversation failed");
      Serial.println(String("[HA] conversation failed: ") + convError);
      Serial.println(haVoice.timingLine());
      Serial.println();
      return;
    }
    finalReply = remoteReply;
    shouldSpeak = finalReply.length() > 0;
  }

  if (shouldSpeak && haVoice.canSpeak()) {
    assistant.setSpeakingReply(finalReply, "Playing Home Assistant TTS");
    renderPanel(millis());
    String ttsError;
    if (!haVoice.speakText(finalReply, ttsError)) {
      haVoice.finishRoundTrip();
      assistant.finishReply(finalReply, "Reply ready; TTS failed");
      Serial.println(String("[HA] TTS failed: ") + ttsError);
      Serial.println(haVoice.timingLine());
      Serial.println();
      return;
    }
    assistant.finishReply(finalReply, "Reply spoken");
  } else {
    assistant.finishReply(finalReply, decision.action == AssistantAction::ReachOutToHa
                                          ? "Home Assistant replied"
                                          : "Reply ready");
  }

  haVoice.finishRoundTrip();
  Serial.println(haVoice.timingLine());
  Serial.println();
}

bool handleConsoleCommand(const String& line) {
  if (line == ":status") {
    Serial.println(assistant.statusLine());
    Serial.println(haVoice.statusLine());
    Serial.println(speechEngine.statusLine());
    Serial.print("last note: ");
    Serial.println(assistant.lastNoteSummary());
    Serial.println();
    return true;
  }

  if (line.startsWith(":today ")) {
    assistant.seedTodayCache(line.substring(7));
    Serial.println("updated local today cache");
    Serial.println();
    return true;
  }

  if (line.startsWith(":tasks ")) {
    assistant.seedTasksCache(line.substring(7));
    Serial.println("updated local tasks cache");
    Serial.println();
    return true;
  }

  if (line == ":speech") {
    Serial.println(speechEngine.statusLine());
    Serial.println();
    return true;
  }

  if (line == ":ha") {
    Serial.println(haVoice.statusLine());
    Serial.println(haVoice.timingLine());
    Serial.println();
    return true;
  }

  if (line == ":listen") {
    assistant.startVoiceSession();
    Serial.println(assistant.statusLine());
    Serial.println();
    return true;
  }

  if (line == ":cancel") {
    assistant.cancelVoiceSession();
    Serial.println(assistant.statusLine());
    Serial.println();
    return true;
  }

  if (line == ":meter") {
    Serial.println(speechEngine.meterLine());
    Serial.println();
    return true;
  }

  if (line == ":meter on") {
    speechEngine.setMeterEnabled(true);
    Serial.println("live meter enabled");
    Serial.println(speechEngine.meterLine());
    Serial.println();
    return true;
  }

  if (line == ":meter off") {
    speechEngine.setMeterEnabled(false);
    Serial.println("live meter disabled");
    Serial.println(speechEngine.meterLine());
    Serial.println();
    return true;
  }

  if (line == ":en low") {
    if (speechEngine.forceCaptureEnable(false)) {
      Serial.println("capture enable forced LOW");
      Serial.println(speechEngine.statusLine());
    } else {
      Serial.println("capture enable change failed");
    }
    Serial.println();
    return true;
  }

  if (line == ":en high") {
    if (speechEngine.forceCaptureEnable(true)) {
      Serial.println("capture enable forced HIGH");
      Serial.println(speechEngine.statusLine());
    } else {
      Serial.println("capture enable change failed");
    }
    Serial.println();
    return true;
  }

  if (line == ":en probe") {
    if (speechEngine.reprobeCaptureEnable()) {
      Serial.println("capture enable probe switched state");
    } else {
      Serial.println("capture enable probe kept current state");
    }
    Serial.println(speechEngine.statusLine());
    Serial.println();
    return true;
  }

  return false;
}

void pollSerialInput() {
  while (Serial.available() > 0) {
    const char incoming = static_cast<char>(Serial.read());
    if (incoming == '\r') {
      continue;
    }

    if (incoming == '\n') {
      serialBuffer.trim();
      if (serialBuffer.length() > 0) {
        if (!handleConsoleCommand(serialBuffer)) {
          handleTranscriptLine(serialBuffer);
        }
      }
      serialBuffer = "";
      continue;
    }

    if (serialBuffer.length() < 160) {
      serialBuffer += incoming;
    }
  }
}

}  // namespace

void setup() {
  Serial.begin(kSerialBaudRate);
  delay(200);
  printBanner();

  if (kAssistantDisplaySmokeTestOnly) {
    directLcdSmoke.begin();
    Serial.println("Display smoke test firmware active.");
    Serial.println("Direct vendor-style ILI9341 init is active.");
    Serial.println();
    return;
  }

  tftDisplay.begin();
  if (!rgbLed.begin(PIN_STATUS_RGB)) {
    Serial.println("RGB LED init failed (RMT unavailable).");
  }
  assistant.begin();
  wifiSettings.begin(millis());
  Serial.println(assistant.statusLine());
  Serial.println(haVoice.statusLine());
  Serial.println();
}

void loop() {
  const uint32_t nowMs = millis();

  if (kAssistantDisplaySmokeTestOnly) {
    directLcdSmoke.poll(nowMs);
    pollSerialInput();
    return;
  }

  assistant.poll(nowMs);
  pollSerialInput();
  rgbLed.poll(assistant.state(), nowMs);
  wifiSettings.poll(nowMs);
  const bool shouldRunHaVoiceCycle = preferHaVoicePath() && assistant.consumeVoiceCaptureRequest();

  syncSpeechMode();
  renderPanel(millis());

  if (shouldRunHaVoiceCycle) {
    runHaVoiceCycle();
    renderPanel(millis());
  }

  if (speechEngine.isRunning()) {
    speechEngine.poll();
  }

  {
    TftDisplay::UiAction action;
    while (tftDisplay.takeAction(action)) {
      switch (action.type) {
        case TftDisplay::UiActionType::WifiConnectSaved:
          wifiSettings.connectSaved(nowMs);
          break;
        case TftDisplay::UiActionType::WifiDisconnect:
          wifiSettings.disconnect();
          break;
        case TftDisplay::UiActionType::VoiceToggle:
          if (assistant.isVoiceSessionActive()) {
            assistant.cancelVoiceSession();
          } else {
            assistant.startVoiceSession();
          }
          break;
        case TftDisplay::UiActionType::None:
        default:
          break;
      }
    }
  }
}
