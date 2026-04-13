#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\build-sr-en\\sketch\\build-sr-meter\\sketch\\local_data_store.h"
#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\build-sr-meter\\sketch\\local_data_store.h"
#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\local_data_store.h"
#pragma once

#include <Arduino.h>
#include <Preferences.h>

#include "assistant_config.h"

class LocalDataStore {
 public:
  void begin() {
    prefsReady_ = prefs_.begin("mrbob", false);
    noteCount_ = prefsReady_ ? prefs_.getUInt("note_count", 0) : 0;
    lastNote_ = prefsReady_ ? prefs_.getString("last_note", "") : "";
    todaySummary_ = prefsReady_
                        ? prefs_.getString("today_cache", "No cached agenda yet.")
                        : String("No cached agenda yet.");
    tasksSummary_ = prefsReady_
                        ? prefs_.getString("tasks_cache", "No cached tasks yet.")
                        : String("No cached tasks yet.");
    lastSyncAtMs_ = prefsReady_ ? prefs_.getUInt("last_sync_s", 0) * 1000UL : 0;
  }

  bool saveNote(const String& rawText) {
    const String text = sanitize(rawText);
    if (text.length() == 0) {
      return false;
    }

    lastNote_ = text;
    noteCount_++;
    if (prefsReady_) {
      prefs_.putString("last_note", lastNote_);
      prefs_.putUInt("note_count", noteCount_);
    }
    return true;
  }

  void setTodaySummary(const String& text) {
    todaySummary_ = sanitize(text);
    if (todaySummary_.length() == 0) {
      todaySummary_ = "No cached agenda yet.";
    }
    if (prefsReady_) {
      prefs_.putString("today_cache", todaySummary_);
    }
  }

  void setTasksSummary(const String& text) {
    tasksSummary_ = sanitize(text);
    if (tasksSummary_.length() == 0) {
      tasksSummary_ = "No cached tasks yet.";
    }
    if (prefsReady_) {
      prefs_.putString("tasks_cache", tasksSummary_);
    }
  }

  void markSync(uint32_t nowMs) {
    lastSyncAtMs_ = nowMs;
    if (prefsReady_) {
      prefs_.putUInt("last_sync_s", nowMs / 1000UL);
    }
  }

  const String& todaySummary() const {
    return todaySummary_;
  }

  const String& tasksSummary() const {
    return tasksSummary_;
  }

  const String& lastNote() const {
    return lastNote_;
  }

  uint32_t noteCount() const {
    return noteCount_;
  }

  uint32_t lastSyncAtMs() const {
    return lastSyncAtMs_;
  }

 private:
  String sanitize(const String& rawText) const {
    String text = rawText;
    text.trim();
    if (text.length() > kLocalStoreTextMaxLen) {
      text = text.substring(0, kLocalStoreTextMaxLen);
      text.trim();
    }
    return text;
  }

  Preferences prefs_;
  bool prefsReady_ = false;
  uint32_t noteCount_ = 0;
  uint32_t lastSyncAtMs_ = 0;
  String lastNote_;
  String todaySummary_;
  String tasksSummary_;
};
