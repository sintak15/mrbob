#pragma once

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>

#include "assistant_config.h"
#include "assistant_types.h"
#include "board_pins.h"
#include "local_data_store.h"
#include "local_intents.h"

class AssistantRuntime {
 public:
  void begin() {
    pinMode(PIN_BOOT_BUTTON, INPUT_PULLUP);
    pinMode(PIN_BAT_ADC, INPUT);
#if defined(ADC_11db)
    analogSetPinAttenuation(PIN_BAT_ADC, ADC_11db);
#endif
    store_.begin();
    setState(AssistantState::Idle, "Local-first scaffold ready");
  }

  void poll(uint32_t nowMs) {
    pollBootButton(nowMs);
    pollWakeSession(nowMs);

    if ((nowMs - lastBatterySampleAtMs_) >= kBatterySampleIntervalMs) {
      lastBatterySampleAtMs_ = nowMs;
      const int raw = analogRead(PIN_BAT_ADC);
      if (raw <= 0) {
        batteryPercent_ = kDefaultBatteryPercent;
        batteryVoltage_ = 0.0f;
        batteryValid_ = false;
        return;
      }

      batteryValid_ = true;
      const float adcVolts = (static_cast<float>(raw) / 4095.0f) * 3.3f;
      batteryVoltage_ = adcVolts * 2.0f;
      const float normalized = (batteryVoltage_ - 3.20f) / (4.20f - 3.20f);
      const float clamped = normalized < 0.0f ? 0.0f : (normalized > 1.0f ? 1.0f : normalized);
      batteryPercent_ = static_cast<uint16_t>(clamped * 100.0f + 0.5f);
    }
  }

  AssistantDecision handleTranscript(const String& transcript) {
    AssistantDecision decision;
    const uint32_t nowMs = millis();
    const String normalized = local_intents::normalizeTranscript(transcript);
    decision.match = local_intents::matchLocalIntent(transcript, state_, isWakeSessionOpen(nowMs));

    if (decision.match.intent == AssistantIntent::None &&
        pendingCapture_ == PendingCapture::NoteText &&
        isWakeSessionOpen(nowMs) &&
        normalized.length() > 0) {
      if (store_.saveNote(transcript)) {
        pendingCapture_ = PendingCapture::None;
        closeWakeSession();
        setState(AssistantState::Idle, "Saved note content locally");
        decision.action = AssistantAction::HandleLocally;
        decision.reply = "Saved note locally.";
        rememberReply(decision.reply);
        return decision;
      }
    }

    if (decision.match.intent == AssistantIntent::None) {
      decision.action = kAssistantEnableHaFallback ? AssistantAction::ReachOutToHa : AssistantAction::None;
      if (decision.action == AssistantAction::ReachOutToHa) {
        setState(AssistantState::Thinking, "Local miss, preparing HA fallback");
        decision.reply = "No local match. This would fall back to Home Assistant.";
      } else {
        if (!isWakeSessionOpen(nowMs) && local_intents::isWakeScopedCandidate(transcript)) {
          return decision;
        }
        if (!isWakeSessionOpen(nowMs) && !local_intents::stateIsBusy(state_)) {
          return decision;
        }
        if (state_ == AssistantState::Listening || isWakeSessionOpen(nowMs)) {
          pendingCapture_ = PendingCapture::None;
          closeWakeSession();
          setState(AssistantState::Idle, "No local intent matched");
        }
        decision.reply = normalized.length() == 0
                             ? "I didn't hear a usable phrase."
                             : "No local match yet. Keeping this on-device for now.";
      }
      rememberReply(decision.reply);
      return decision;
    }

    decision.action = AssistantAction::HandleLocally;
    executeLocalIntent(decision, nowMs);
    return decision;
  }

  AssistantState state() const {
    return state_;
  }

  String stateName() const {
    return String(assistantStateName(state_));
  }

  String statusLine() const {
    return statusLine(millis());
  }

  String statusLine(uint32_t nowMs) const {
    String line = "State: ";
    line += assistantStateName(state_);
    line += " | Wi-Fi: ";
    line += (WiFi.status() == WL_CONNECTED) ? "connected" : "offline";
    line += " | Battery: ";
    if (batteryValid_) {
      line += String(batteryPercent_);
      line += "%";
    } else {
      line += "unknown";
    }
    line += " | Notes: ";
    line += String(store_.noteCount());
    line += " | Session: ";
    line += isWakeSessionOpen(nowMs) ? "open" : "closed";
    return line;
  }

  void seedTodayCache(const String& text) {
    store_.setTodaySummary(text);
  }

  void seedTasksCache(const String& text) {
    store_.setTasksSummary(text);
  }

  String lastNoteSummary() const {
    return store_.lastNote().length() > 0 ? store_.lastNote() : String("(none)");
  }

  const String& todaySummary() const {
    return store_.todaySummary();
  }

  const String& tasksSummary() const {
    return store_.tasksSummary();
  }

  const String& lastNote() const {
    return store_.lastNote();
  }

  uint32_t lastSyncAtMs() const {
    return store_.lastSyncAtMs();
  }

  bool saveNoteFromUi(const String& text) {
    if (!store_.saveNote(text)) {
      return false;
    }
    pendingCapture_ = PendingCapture::None;
    closeWakeSession();
    setState(AssistantState::Idle, "Saved note from organizer");
    rememberReply("Saved note locally.");
    return true;
  }

  const String& lastReply() const {
    return lastReply_;
  }

  const String& lastStateReason() const {
    return lastStateReason_;
  }

  uint16_t batteryPercent() const {
    return batteryPercent_;
  }

  bool batteryValid() const {
    return batteryValid_;
  }

  float batteryVoltage() const {
    return batteryVoltage_;
  }

  uint32_t noteCount() const {
    return store_.noteCount();
  }

  bool wakeSessionOpen() const {
    return isWakeSessionOpen(millis());
  }

  uint32_t wakeSessionRemainingMs() const {
    return wakeSessionRemainingMs(millis());
  }

  uint32_t wakeSessionRemainingMs(uint32_t nowMs) const {
    if (!isWakeSessionOpen(nowMs) || wakeSessionUntilMs_ <= nowMs) {
      return 0;
    }
    return wakeSessionUntilMs_ - nowMs;
  }

  void startVoiceSession() {
    pendingCapture_ = PendingCapture::None;
    voiceCaptureRequested_ = true;
    openWakeSession(millis(), "Voice session opened");
    rememberReply("Listening...");
  }

  void cancelVoiceSession() {
    pendingCapture_ = PendingCapture::None;
    voiceCaptureRequested_ = false;
    closeWakeSession();
    setState(AssistantState::Idle, "Voice session cancelled");
    rememberReply("Cancelled.");
  }

  bool isVoiceSessionActive() const {
    return isVoiceSessionActive(millis());
  }

  bool consumeVoiceCaptureRequest() {
    const bool requested = voiceCaptureRequested_;
    voiceCaptureRequested_ = false;
    return requested;
  }

  void setThinking(const char* reason) {
    closeWakeSession();
    setState(AssistantState::Thinking, reason);
  }

  void setSpeaking(const char* reason) {
    closeWakeSession();
    setState(AssistantState::Speaking, reason);
  }

  void setSpeakingReply(const String& reply, const char* reason) {
    closeWakeSession();
    setState(AssistantState::Speaking, reason);
    rememberReply(reply);
  }

  void finishReply(const String& reply, const char* reason) {
    closeWakeSession();
    setState(AssistantState::Idle, reason);
    rememberReply(reply);
  }

  void failReply(const String& reply, const char* reason) {
    closeWakeSession();
    setState(AssistantState::ErrorState, reason);
    rememberReply(reply);
  }

 private:
  enum class PendingCapture : uint8_t {
    None,
    NoteText
  };

  void executeLocalIntent(AssistantDecision& decision, uint32_t nowMs) {
    switch (decision.match.intent) {
      case AssistantIntent::Wake:
        pendingCapture_ = PendingCapture::None;
        openWakeSession(nowMs, "Wake phrase detected");
        decision.reply = "Listening locally.";
        break;

      case AssistantIntent::Cancel:
        pendingCapture_ = PendingCapture::None;
        if (decision.match.usedWakePrefix ||
            local_intents::stateIsBusy(state_) ||
            isWakeSessionOpen(nowMs)) {
          closeWakeSession();
          setState(AssistantState::Idle, "Cancelled by voice");
          decision.reply = "Okay, cancelled.";
        } else {
          decision.reply = "Nothing to cancel.";
        }
        break;

      case AssistantIntent::Repeat:
        if (lastReply_.length() > 0) {
          decision.reply = lastReply_;
        } else {
          decision.reply = "There is nothing to repeat yet.";
        }
        closeWakeSession();
        setState(AssistantState::Idle, "Repeated last reply");
        break;

      case AssistantIntent::Status:
        decision.reply = statusLine(nowMs);
        closeWakeSession();
        setState(AssistantState::Idle, "Reported local status");
        break;

      case AssistantIntent::StartRecording:
        if (local_intents::stateIsBusy(state_)) {
          decision.reply = "Busy right now.";
        } else {
          closeWakeSession();
          setState(AssistantState::Recording, "Local recording requested");
          decision.reply = "Recording started locally. Audio capture is the next module to wire in.";
        }
        break;

      case AssistantIntent::SaveNote:
        if (decision.match.argument.length() > 0) {
          if (store_.saveNote(decision.match.argument)) {
            closeWakeSession();
            setState(AssistantState::Idle, "Saved note locally");
            decision.reply = "Saved note locally.";
          } else {
            decision.reply = "I need note text to save.";
          }
        } else {
          pendingCapture_ = PendingCapture::NoteText;
          openWakeSession(nowMs, "Awaiting note content");
          decision.reply = "What should I save?";
        }
        break;

      case AssistantIntent::ShowToday:
        closeWakeSession();
        setState(AssistantState::Idle, "Served cached today summary");
        decision.reply = store_.todaySummary();
        break;

      case AssistantIntent::ShowTasks:
        closeWakeSession();
        setState(AssistantState::Idle, "Served cached task summary");
        decision.reply = store_.tasksSummary();
        break;

      case AssistantIntent::SyncNow:
        pendingCapture_ = PendingCapture::None;
        store_.markSync(nowMs);
        if (kAssistantEnableHaFallback) {
          closeWakeSession();
          setState(AssistantState::Syncing, "Sync requested");
          decision.action = AssistantAction::ReachOutToHa;
          decision.reply = "Local sync request prepared. Hand-off to Home Assistant is the next step.";
        } else {
          closeWakeSession();
          setState(AssistantState::Idle, "Local sync marker updated");
          decision.reply = "Marked a local sync request. HA fallback is still disabled.";
        }
        break;

      case AssistantIntent::None:
        break;
    }

    rememberReply(decision.reply);
  }

  void setState(AssistantState nextState, const char* reason) {
    state_ = nextState;
    lastStateReason_ = reason ? String(reason) : String();
  }

  void rememberReply(const String& reply) {
    if (reply.length() > 0) {
      lastReply_ = reply;
    }
  }

  bool isWakeSessionOpen(uint32_t nowMs) const {
    return wakeSessionUntilMs_ != 0 &&
           static_cast<int32_t>(wakeSessionUntilMs_ - nowMs) > 0;
  }

  void openWakeSession(uint32_t nowMs, const char* reason) {
    wakeSessionUntilMs_ = nowMs + kWakeSessionWindowMs;
    setState(AssistantState::Listening, reason);
  }

  void extendWakeSession(uint32_t nowMs) {
    wakeSessionUntilMs_ = nowMs + kWakeSessionWindowMs;
  }

  void closeWakeSession() {
    wakeSessionUntilMs_ = 0;
  }

  bool isVoiceSessionActive(uint32_t nowMs) const {
    return voiceCaptureRequested_ ||
           isWakeSessionOpen(nowMs) ||
           state_ == AssistantState::Listening;
  }

  void pollWakeSession(uint32_t nowMs) {
    if (!isWakeSessionOpen(nowMs) && state_ == AssistantState::Listening) {
      pendingCapture_ = PendingCapture::None;
      setState(AssistantState::Idle, "Voice session expired");
    }
  }

  void pollBootButton(uint32_t nowMs) {
    const bool pressedNow = digitalRead(PIN_BOOT_BUTTON) == LOW;
    if (pressedNow && !bootPressed_) {
      bootPressed_ = true;
      bootPressedAtMs_ = nowMs;
      return;
    }

    if (pressedNow && bootPressed_) {
      if (!bootActionHandled_ && (nowMs - bootPressedAtMs_) >= kBootShortPressMinMs) {
        bootActionHandled_ = true;
        if (isVoiceSessionActive(nowMs)) {
          cancelVoiceSession();
        } else {
          startVoiceSession();
        }
      }
      return;
    }

    if (!pressedNow && bootPressed_) {
      bootPressed_ = false;
      bootActionHandled_ = false;
    }
  }

  AssistantState state_ = AssistantState::Booting;
  LocalDataStore store_;
  String lastReply_;
  String lastStateReason_;
  uint32_t lastBatterySampleAtMs_ = 0;
  uint32_t wakeSessionUntilMs_ = 0;
  uint32_t bootPressedAtMs_ = 0;
  bool bootPressed_ = false;
  bool bootActionHandled_ = false;
  bool voiceCaptureRequested_ = false;
  bool batteryValid_ = false;
  float batteryVoltage_ = 0.0f;
  uint16_t batteryPercent_ = kDefaultBatteryPercent;
  PendingCapture pendingCapture_ = PendingCapture::None;
};
