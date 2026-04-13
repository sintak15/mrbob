#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\mrbob.ino"
#include <Arduino.h>

#include "assistant_config.h"
#include "assistant_runtime.h"
#include "assistant_types.h"
#include "board_pins.h"
#include "local_intents.h"
#include "local_speech_engine.h"
#include "rgb_led.h"
#include "tft_display.h"

namespace {

AssistantRuntime assistant;
LocalSpeechEngine speechEngine;
RgbLed rgbLed;
TftDisplay tftDisplay;
String serialBuffer;

void printBanner() {
  Serial.println();
  Serial.println("MrBob local-first scaffold");
  Serial.println("Type phrases into Serial Monitor to exercise the router.");
  Serial.println("Examples: mr bob | mr bob save note buy milk | show tasks | nevermind");
  Serial.println("Debug cache seeding: :today <text> | :tasks <text> | :status | :speech | :meter on/off");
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

bool handleConsoleCommand(const String& line) {
  if (line == ":status") {
    Serial.println(assistant.statusLine());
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

#line 180 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\mrbob.ino"
void setup();
#line 198 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\mrbob.ino"
void loop();
#line 180 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\mrbob.ino"
void setup() {
  Serial.begin(kSerialBaudRate);
  delay(200);
  printBanner();
  if (!rgbLed.begin(PIN_STATUS_RGB)) {
    Serial.println("RGB LED init failed (RMT unavailable).");
  }
  tftDisplay.begin();
  assistant.begin();
  Serial.println(assistant.statusLine());
  const bool speechStarted = speechEngine.begin(onLocalSpeechPhrase, nullptr);
  Serial.println(speechEngine.statusLine());
  if (!speechStarted) {
    Serial.println("Local speech did not start; serial harness remains available.");
  }
  Serial.println();
}

void loop() {
  const uint32_t nowMs = millis();
  assistant.poll(nowMs);
  speechEngine.poll();
  pollSerialInput();
  rgbLed.poll(assistant.state(), nowMs);

  {
    TftDisplay::Panel panel;
    panel.state          = assistant.state();
    panel.lastReply      = assistant.lastReply();
    panel.wifiConnected  = WiFi.status() == WL_CONNECTED;
    panel.batteryPercent = assistant.batteryPercent();
    panel.batteryValid   = assistant.batteryValid();
    panel.noteCount      = assistant.noteCount();
    panel.wakeSessionOpen = assistant.wakeSessionOpen();
    tftDisplay.poll(panel, nowMs);
  }
}

