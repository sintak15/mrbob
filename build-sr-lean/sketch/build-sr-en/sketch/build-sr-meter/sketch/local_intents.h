#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\build-sr-en\\sketch\\build-sr-meter\\sketch\\local_intents.h"
#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\build-sr-meter\\sketch\\local_intents.h"
#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\local_intents.h"
#pragma once

#include <Arduino.h>
#include <ctype.h>

#include "assistant_types.h"

namespace local_intents {

enum class PhraseAccess : uint8_t {
  Global,
  WakeScoped
};

struct IntentPhrase {
  AssistantIntent intent;
  const char* phrase;
  uint8_t baseScore;
  PhraseAccess access;
  bool captureArgument;
};

static constexpr IntentPhrase kWakePhrases[] = {
    {AssistantIntent::Wake, "mr bob", 100, PhraseAccess::Global, false},
    {AssistantIntent::Wake, "mister bob", 100, PhraseAccess::Global, false},
    {AssistantIntent::Wake, "hey bob", 96, PhraseAccess::Global, false},
    {AssistantIntent::Wake, "ok bob", 100, PhraseAccess::Global, false},
    {AssistantIntent::Wake, "okay bob", 98, PhraseAccess::Global, false},
};

static constexpr IntentPhrase kCancelPhrases[] = {
    {AssistantIntent::Cancel, "cancel", 100, PhraseAccess::Global, false},
    {AssistantIntent::Cancel, "stop", 98, PhraseAccess::Global, false},
    {AssistantIntent::Cancel, "nevermind", 100, PhraseAccess::Global, false},
    {AssistantIntent::Cancel, "never mind", 100, PhraseAccess::Global, false},
    {AssistantIntent::Cancel, "forget it", 90, PhraseAccess::Global, false},
};

static constexpr IntentPhrase kCommandPhrases[] = {
    {AssistantIntent::Repeat, "repeat", 85, PhraseAccess::Global, false},
    {AssistantIntent::Repeat, "repeat that", 100, PhraseAccess::Global, false},
    {AssistantIntent::Repeat, "say that again", 100, PhraseAccess::Global, false},
    {AssistantIntent::Status, "status", 82, PhraseAccess::Global, false},
    {AssistantIntent::Status, "system status", 100, PhraseAccess::Global, false},
    {AssistantIntent::Status, "wifi status", 100, PhraseAccess::Global, false},
    {AssistantIntent::Status, "battery status", 100, PhraseAccess::Global, false},
    {AssistantIntent::StartRecording, "start recording", 100, PhraseAccess::WakeScoped, false},
    {AssistantIntent::StartRecording, "record note", 98, PhraseAccess::WakeScoped, false},
    {AssistantIntent::SaveNote, "save note", 100, PhraseAccess::WakeScoped, true},
    {AssistantIntent::SaveNote, "save that note", 96, PhraseAccess::WakeScoped, true},
    {AssistantIntent::ShowToday, "show today", 100, PhraseAccess::WakeScoped, false},
    {AssistantIntent::ShowToday, "whats next", 96, PhraseAccess::WakeScoped, false},
    {AssistantIntent::ShowToday, "next event", 96, PhraseAccess::WakeScoped, false},
    {AssistantIntent::ShowTasks, "show tasks", 100, PhraseAccess::WakeScoped, false},
    {AssistantIntent::ShowTasks, "what are my tasks", 96, PhraseAccess::WakeScoped, false},
    {AssistantIntent::SyncNow, "sync now", 100, PhraseAccess::WakeScoped, false},
    {AssistantIntent::SyncNow, "refresh now", 94, PhraseAccess::WakeScoped, false},
};

inline bool stateIsBusy(AssistantState state) {
  return state == AssistantState::Listening ||
         state == AssistantState::Thinking ||
         state == AssistantState::Speaking ||
         state == AssistantState::Recording ||
         state == AssistantState::Syncing;
}

inline String normalizeTranscript(const String& text) {
  String normalized;
  normalized.reserve(text.length());

  bool lastWasSpace = true;
  for (size_t i = 0; i < text.length(); ++i) {
    const unsigned char raw = static_cast<unsigned char>(text[i]);
    if (isalnum(raw)) {
      normalized += static_cast<char>(tolower(raw));
      lastWasSpace = false;
    } else if (!lastWasSpace && normalized.length() > 0) {
      normalized += ' ';
      lastWasSpace = true;
    }
  }

  normalized.trim();
  return normalized;
}

inline bool containsWholePhrase(const String& normalized, const char* phrase) {
  const String needle(phrase);
  if (needle.length() == 0 || normalized.length() == 0) {
    return false;
  }

  int index = normalized.indexOf(needle);
  while (index >= 0) {
    const int end = index + needle.length();
    const bool leftBoundary = index == 0 || normalized[index - 1] == ' ';
    const bool rightBoundary = end == normalized.length() || normalized[end] == ' ';
    if (leftBoundary && rightBoundary) {
      return true;
    }
    index = normalized.indexOf(needle, index + 1);
  }

  return false;
}

struct WakeStripResult {
  String text;
  bool usedWakePrefix = false;
};

inline bool matchPhraseAtStart(const String& normalized, const char* phrase, String* outArgument) {
  const String needle(phrase);
  if (normalized == needle) {
    if (outArgument) {
      *outArgument = "";
    }
    return true;
  }

  if (normalized.startsWith(needle) &&
      normalized.length() > needle.length() &&
      normalized[needle.length()] == ' ') {
    if (outArgument) {
      *outArgument = normalized.substring(needle.length() + 1);
      outArgument->trim();
    }
    return true;
  }

  return false;
}

inline WakeStripResult stripWakePrefix(const String& normalized) {
  WakeStripResult result;
  result.text = normalized;

  for (const auto& wake : kWakePhrases) {
    String remainder;
    if (matchPhraseAtStart(normalized, wake.phrase, &remainder)) {
      result.text = remainder;
      result.usedWakePrefix = true;
      return result;
    }
  }
  return result;
}

inline LocalIntentMatch findBestWholePhraseMatch(const String& normalized,
                                                 const IntentPhrase* table,
                                                 size_t count) {
  LocalIntentMatch best;

  for (size_t i = 0; i < count; ++i) {
    const IntentPhrase& candidate = table[i];
    const String phrase(candidate.phrase);
    const bool exact = normalized == phrase;
    const bool wholePhrase = exact || containsWholePhrase(normalized, candidate.phrase);
    if (!wholePhrase) {
      continue;
    }

    const uint8_t score = exact
                              ? candidate.baseScore
                              : static_cast<uint8_t>(candidate.baseScore > 12
                                                         ? candidate.baseScore - 12
                                                         : candidate.baseScore);
    if (score >= best.score) {
      best.intent = candidate.intent;
      best.phrase = candidate.phrase;
      best.exact = exact;
      best.score = score;
      best.requiresWake = candidate.access == PhraseAccess::WakeScoped;
    }
  }

  return best;
}

inline LocalIntentMatch findBestCommandMatch(const String& commandText,
                                             bool wakeScopedAllowed,
                                             bool globalAllowed = true) {
  LocalIntentMatch best;

  for (size_t i = 0; i < sizeof(kCommandPhrases) / sizeof(kCommandPhrases[0]); ++i) {
    const IntentPhrase& candidate = kCommandPhrases[i];
    if (candidate.access == PhraseAccess::WakeScoped && !wakeScopedAllowed) {
      continue;
    }
    if (candidate.access == PhraseAccess::Global && !globalAllowed) {
      continue;
    }

    String argument;
    if (!matchPhraseAtStart(commandText, candidate.phrase, &argument)) {
      continue;
    }

    const bool exact = argument.length() == 0;
    if (!candidate.captureArgument && !exact) {
      continue;
    }

    const uint8_t score = exact
                              ? candidate.baseScore
                              : static_cast<uint8_t>(candidate.baseScore > 10
                                                         ? candidate.baseScore - 10
                                                         : candidate.baseScore);
    if (score >= best.score) {
      best.intent = candidate.intent;
      best.phrase = candidate.phrase;
      best.exact = exact;
      best.score = score;
      best.requiresWake = candidate.access == PhraseAccess::WakeScoped;
      best.argument = argument;
    }
  }

  return best;
}

inline LocalIntentMatch findExactWakeMatch(const String& normalized) {
  LocalIntentMatch best;
  for (size_t i = 0; i < sizeof(kWakePhrases) / sizeof(kWakePhrases[0]); ++i) {
    const IntentPhrase& candidate = kWakePhrases[i];
    if (normalized == candidate.phrase && candidate.baseScore >= best.score) {
      best.intent = candidate.intent;
      best.phrase = candidate.phrase;
      best.exact = true;
      best.score = candidate.baseScore;
    }
  }
  return best;
}

inline LocalIntentMatch matchLocalIntent(const String& transcript,
                                         AssistantState state,
                                         bool wakeSessionOpen) {
  const String normalized = normalizeTranscript(transcript);
  if (normalized.length() == 0) {
    return {};
  }
  const bool allowBareCommands = wakeSessionOpen || stateIsBusy(state);

  const WakeStripResult wakeStrip = stripWakePrefix(normalized);
  if (wakeStrip.usedWakePrefix) {
    if (wakeStrip.text.length() == 0) {
      LocalIntentMatch wakeOnly = findExactWakeMatch(normalized);
      wakeOnly.usedWakePrefix = true;
      return wakeOnly;
    }

    LocalIntentMatch wakeCancel =
        findBestWholePhraseMatch(wakeStrip.text, kCancelPhrases, sizeof(kCancelPhrases) / sizeof(kCancelPhrases[0]));
    if (wakeCancel.intent == AssistantIntent::Cancel) {
      wakeCancel.usedWakePrefix = true;
      return wakeCancel;
    }

    LocalIntentMatch wakeCommand = findBestCommandMatch(wakeStrip.text, true, true);
    if (wakeCommand.intent != AssistantIntent::None) {
      wakeCommand.usedWakePrefix = true;
      return wakeCommand;
    }
  }

  if (allowBareCommands) {
    const LocalIntentMatch cancelMatch =
        findBestWholePhraseMatch(normalized, kCancelPhrases, sizeof(kCancelPhrases) / sizeof(kCancelPhrases[0]));
    if (cancelMatch.intent == AssistantIntent::Cancel) {
      return cancelMatch;
    }

    const LocalIntentMatch sessionCommand = findBestCommandMatch(normalized, true, true);
    if (sessionCommand.intent != AssistantIntent::None) {
      return sessionCommand;
    }
  }

  if (!stateIsBusy(state)) {
    return findExactWakeMatch(normalized);
  }

  return {};
}

inline bool isWakeScopedCandidate(const String& transcript) {
  const String normalized = normalizeTranscript(transcript);
  if (normalized.length() == 0) {
    return false;
  }

  const WakeStripResult wakeStrip = stripWakePrefix(normalized);
  if (wakeStrip.usedWakePrefix) {
    return false;
  }

  const LocalIntentMatch candidate = findBestCommandMatch(normalized, true, true);
  return candidate.intent != AssistantIntent::None && candidate.requiresWake;
}

}  // namespace local_intents
