#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\build-sr-en\\sketch\\build-sr-meter\\sketch\\assistant_types.h"
#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\build-sr-meter\\sketch\\assistant_types.h"
#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\assistant_types.h"
#pragma once

#include <Arduino.h>

enum class AssistantState : uint8_t {
  Booting,
  Idle,
  Listening,
  Thinking,
  Speaking,
  Recording,
  Syncing,
  ErrorState
};

enum class AssistantIntent : uint8_t {
  None,
  Wake,
  Cancel,
  Repeat,
  Status,
  StartRecording,
  SaveNote,
  ShowToday,
  ShowTasks,
  SyncNow
};

enum class AssistantAction : uint8_t {
  None,
  HandleLocally,
  ReachOutToHa
};

struct LocalIntentMatch {
  AssistantIntent intent = AssistantIntent::None;
  const char* phrase = nullptr;
  bool exact = false;
  uint8_t score = 0;
  bool usedWakePrefix = false;
  bool requiresWake = false;
  String argument;
};

struct AssistantDecision {
  LocalIntentMatch match;
  AssistantAction action = AssistantAction::None;
  String reply;
};

inline const char* assistantStateName(AssistantState state) {
  switch (state) {
    case AssistantState::Booting:
      return "Booting";
    case AssistantState::Idle:
      return "Idle";
    case AssistantState::Listening:
      return "Listening";
    case AssistantState::Thinking:
      return "Thinking";
    case AssistantState::Speaking:
      return "Speaking";
    case AssistantState::Recording:
      return "Recording";
    case AssistantState::Syncing:
      return "Syncing";
    case AssistantState::ErrorState:
      return "Error";
  }
  return "Unknown";
}

inline const char* assistantIntentName(AssistantIntent intent) {
  switch (intent) {
    case AssistantIntent::None:
      return "None";
    case AssistantIntent::Wake:
      return "Wake";
    case AssistantIntent::Cancel:
      return "Cancel";
    case AssistantIntent::Repeat:
      return "Repeat";
    case AssistantIntent::Status:
      return "Status";
    case AssistantIntent::StartRecording:
      return "StartRecording";
    case AssistantIntent::SaveNote:
      return "SaveNote";
    case AssistantIntent::ShowToday:
      return "ShowToday";
    case AssistantIntent::ShowTasks:
      return "ShowTasks";
    case AssistantIntent::SyncNow:
      return "SyncNow";
  }
  return "Unknown";
}

inline const char* assistantActionName(AssistantAction action) {
  switch (action) {
    case AssistantAction::None:
      return "None";
    case AssistantAction::HandleLocally:
      return "HandleLocally";
    case AssistantAction::ReachOutToHa:
      return "ReachOutToHa";
  }
  return "Unknown";
}
