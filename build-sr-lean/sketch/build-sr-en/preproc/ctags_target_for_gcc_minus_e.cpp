#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\build-sr-en\\preproc\\ctags_target_for_gcc_minus_e.cpp"
# 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\mrbob.ino"
# 2 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\mrbob.ino" 2

# 4 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\mrbob.ino" 2
# 5 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\mrbob.ino" 2


# 8 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\mrbob.ino" 2

namespace {

AssistantRuntime assistant;
LocalSpeechEngine speechEngine;
String serialBuffer;

void printBanner() {
  HWCDCSerial.println();
  HWCDCSerial.println("MrBob local-first scaffold");
  HWCDCSerial.println("Type phrases into Serial Monitor to exercise the router.");
  HWCDCSerial.println("Examples: mr bob | mr bob save note buy milk | show tasks | nevermind");
  HWCDCSerial.println("Debug cache seeding: :today <text> | :tasks <text> | :status | :speech | :meter on/off");
  HWCDCSerial.println();
}

void printDecision(const String& transcript, const AssistantDecision& decision) {
  HWCDCSerial.print("input: ");
  HWCDCSerial.println(transcript);

  HWCDCSerial.print("normalized: ");
  HWCDCSerial.println(local_intents::normalizeTranscript(transcript));

  HWCDCSerial.print("intent: ");
  HWCDCSerial.println(assistantIntentName(decision.match.intent));

  HWCDCSerial.print("action: ");
  HWCDCSerial.println(assistantActionName(decision.action));

  HWCDCSerial.print("match phrase: ");
  HWCDCSerial.println(decision.match.phrase ? decision.match.phrase : "(none)");

  HWCDCSerial.print("reply: ");
  HWCDCSerial.println(decision.reply);

  HWCDCSerial.print("state: ");
  HWCDCSerial.println(assistant.stateName());
  HWCDCSerial.println();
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
    HWCDCSerial.println(assistant.statusLine());
    HWCDCSerial.println(speechEngine.statusLine());
    HWCDCSerial.print("last note: ");
    HWCDCSerial.println(assistant.lastNoteSummary());
    HWCDCSerial.println();
    return true;
  }

  if (line.startsWith(":today ")) {
    assistant.seedTodayCache(line.substring(7));
    HWCDCSerial.println("updated local today cache");
    HWCDCSerial.println();
    return true;
  }

  if (line.startsWith(":tasks ")) {
    assistant.seedTasksCache(line.substring(7));
    HWCDCSerial.println("updated local tasks cache");
    HWCDCSerial.println();
    return true;
  }

  if (line == ":speech") {
    HWCDCSerial.println(speechEngine.statusLine());
    HWCDCSerial.println();
    return true;
  }

  if (line == ":meter") {
    HWCDCSerial.println(speechEngine.meterLine());
    HWCDCSerial.println();
    return true;
  }

  if (line == ":meter on") {
    speechEngine.setMeterEnabled(true);
    HWCDCSerial.println("live meter enabled");
    HWCDCSerial.println(speechEngine.meterLine());
    HWCDCSerial.println();
    return true;
  }

  if (line == ":meter off") {
    speechEngine.setMeterEnabled(false);
    HWCDCSerial.println("live meter disabled");
    HWCDCSerial.println(speechEngine.meterLine());
    HWCDCSerial.println();
    return true;
  }

  if (line == ":en low") {
    if (speechEngine.forceCaptureEnable(false)) {
      HWCDCSerial.println("capture enable forced LOW");
      HWCDCSerial.println(speechEngine.statusLine());
    } else {
      HWCDCSerial.println("capture enable change failed");
    }
    HWCDCSerial.println();
    return true;
  }

  if (line == ":en high") {
    if (speechEngine.forceCaptureEnable(true)) {
      HWCDCSerial.println("capture enable forced HIGH");
      HWCDCSerial.println(speechEngine.statusLine());
    } else {
      HWCDCSerial.println("capture enable change failed");
    }
    HWCDCSerial.println();
    return true;
  }

  if (line == ":en probe") {
    if (speechEngine.reprobeCaptureEnable()) {
      HWCDCSerial.println("capture enable probe switched state");
    } else {
      HWCDCSerial.println("capture enable probe kept current state");
    }
    HWCDCSerial.println(speechEngine.statusLine());
    HWCDCSerial.println();
    return true;
  }

  return false;
}

void pollSerialInput() {
  while (HWCDCSerial.available() > 0) {
    const char incoming = static_cast<char>(HWCDCSerial.read());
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

} // namespace

void setup() {
  HWCDCSerial.begin(kSerialBaudRate);
  delay(200);
  printBanner();
  assistant.begin();
  HWCDCSerial.println(assistant.statusLine());
  const bool speechStarted = speechEngine.begin(onLocalSpeechPhrase, nullptr);
  HWCDCSerial.println(speechEngine.statusLine());
  if (!speechStarted) {
    HWCDCSerial.println("Local speech did not start; serial harness remains available.");
  }
  HWCDCSerial.println();
}

void loop() {
  assistant.poll(millis());
  speechEngine.poll();
  pollSerialInput();
}
