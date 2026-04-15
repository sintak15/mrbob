#pragma once

#include <Adafruit_GFX.h>
#include <Arduino.h>

#include "assistant_types.h"
#include "board_pins.h"
#include "direct_ili9341_gfx.h"
#include "ft6336_touch.h"

class TftDisplay {
 public:
  enum class ViewId : uint8_t {
    Launcher,
    Today,
    Tasks,
    Notes,
    Settings,
  };

  struct Panel {
    AssistantState state = AssistantState::Booting;
    String stateReason;
    String lastReply;
    bool wifiConnected = false;
    bool wifiBusy = false;
    String wifiConfiguredSsid;
    String wifiActiveSsid;
    String wifiIpAddress;
    String wifiStatusText;
    uint16_t batteryPercent = 0;
    bool batteryValid = false;
    uint32_t noteCount = 0;
    bool wakeSessionOpen = false;
    String todaySummary;
    String tasksSummary;
    String lastNote;
    uint32_t lastSyncAtMs = 0;
    uint32_t uptimeMs = 0;
  };

  enum class UiActionType : uint8_t {
    None,
    WifiConnectSaved,
    WifiDisconnect,
    VoiceToggle,
  };

  struct UiAction {
    UiActionType type = UiActionType::None;
  };

  bool begin() {
    ready_ = tft_.begin();
    if (!ready_) {
      return false;
    }

    tft_.fillScreen(kBg);
    touchReady_ = touch_.begin(
        PIN_TOUCH_SDA, PIN_TOUCH_SCL, PIN_TOUCH_RST, PIN_TOUCH_INT, 400000, false);
    firstDraw_ = true;
    viewDirty_ = true;
    return true;
  }

  void poll(const Panel& panel, uint32_t nowMs) {
    if (!ready_) {
      return;
    }

    pollTouch(nowMs);

    const bool viewChanged = firstDraw_ || viewDirty_;
    const bool topBarChanged = viewChanged ||
                               panel.state != last_.state ||
                               panel.wakeSessionOpen != last_.wakeSessionOpen ||
                               panel.wifiConnected != last_.wifiConnected ||
                               panel.batteryPercent != last_.batteryPercent ||
                               panel.batteryValid != last_.batteryValid;
    const bool contentChanged = viewChanged ||
                                panel.state != last_.state ||
                                panel.stateReason != last_.stateReason ||
                                panel.lastReply != last_.lastReply ||
                                panel.wifiBusy != last_.wifiBusy ||
                                panel.wifiConfiguredSsid != last_.wifiConfiguredSsid ||
                                panel.wifiActiveSsid != last_.wifiActiveSsid ||
                                panel.wifiIpAddress != last_.wifiIpAddress ||
                                panel.wifiStatusText != last_.wifiStatusText ||
                                panel.noteCount != last_.noteCount ||
                                panel.todaySummary != last_.todaySummary ||
                                panel.tasksSummary != last_.tasksSummary ||
                                panel.lastNote != last_.lastNote ||
                                panel.lastSyncAtMs != last_.lastSyncAtMs;
    const bool overlayWasVisible = voiceOverlayVisible(last_);
    const bool overlayIsVisible = voiceOverlayVisible(panel);
    const bool overlayChanged = viewChanged ||
                                overlayWasVisible != overlayIsVisible ||
                                panel.state != last_.state ||
                                panel.wakeSessionOpen != last_.wakeSessionOpen ||
                                panel.lastReply != last_.lastReply ||
                                panel.stateReason != last_.stateReason ||
                                (contentChanged && (overlayWasVisible || overlayIsVisible));
    const bool navChanged = viewChanged ||
                            panel.state != last_.state ||
                            panel.wakeSessionOpen != last_.wakeSessionOpen;

    if (!(topBarChanged || contentChanged || overlayChanged || navChanged)) {
      return;
    }

    if (!firstDraw_ && !viewDirty_ && (nowMs - lastDrawAtMs_) < 80) {
      return;
    }

    if (viewChanged) {
      tft_.fillScreen(kBg);
      drawTopBar(panel);
      drawCurrentView(panel, nowMs);
      if (overlayIsVisible) {
        drawVoiceOverlay(panel);
      }
      drawBottomNav(panel);
    } else {
      if (topBarChanged) {
        clearRect(kTopBand);
        drawTopBar(panel);
      }
      if (contentChanged) {
        clearRect(kContentBand);
        drawCurrentView(panel, nowMs);
      }
      if (overlayChanged) {
        clearRect(kOverlayBand);
        if (overlayIsVisible) {
          drawVoiceOverlay(panel);
        }
      }
      if (navChanged) {
        clearRect(kNavBand);
        drawBottomNav(panel);
      }
    }

    last_ = panel;
    firstDraw_ = false;
    viewDirty_ = false;
    lastDrawAtMs_ = nowMs;
  }

  ViewId currentView() const {
    return view_;
  }

  bool takeAction(UiAction& action) {
    if (!hasPendingAction_) {
      return false;
    }
    action = pendingAction_;
    pendingAction_ = UiAction();
    hasPendingAction_ = false;
    return true;
  }

 private:
  struct Rect {
    int16_t x;
    int16_t y;
    int16_t w;
    int16_t h;
  };

  static constexpr uint16_t kBg = 0xDEDB;
  static constexpr uint16_t kInk = 0x18C3;
  static constexpr uint16_t kMuted = 0x7BEF;
  static constexpr uint16_t kWhite = 0xFFFF;
  static constexpr uint16_t kNavy = 0x1A87;
  static constexpr uint16_t kPanel = 0xFF3B;
  static constexpr uint16_t kSand = 0xFF5A;
  static constexpr uint16_t kMint = 0xA6F7;
  static constexpr uint16_t kRose = 0xF2D1;
  static constexpr uint16_t kAmber = 0xFD20;
  static constexpr uint16_t kTeal = 0x4D75;
  static constexpr uint16_t kSky = 0xC67B;
  static constexpr uint16_t kSteel = 0x9D16;
  static constexpr uint16_t kError = 0xF800;

  static constexpr Rect kTopBar = {8, 8, 224, 34};
  static constexpr Rect kHero = {12, 52, 216, 62};
  static constexpr Rect kAgenda = {12, 122, 216, 54};
  static constexpr Rect kTasksPreview = {12, 184, 104, 72};
  static constexpr Rect kNotesPreview = {124, 184, 104, 72};
  static constexpr Rect kLaunchToday = {12, 122, 104, 64};
  static constexpr Rect kLaunchTasks = {124, 122, 104, 64};
  static constexpr Rect kLaunchNotes = {12, 192, 104, 64};
  static constexpr Rect kLaunchSettings = {124, 192, 104, 64};
  static constexpr Rect kContentCard = {12, 52, 216, 204};
  static constexpr Rect kSettingsConnect = {12, 204, 104, 50};
  static constexpr Rect kSettingsDisconnect = {124, 204, 104, 50};
  static constexpr Rect kVoiceOverlay = {12, 196, 216, 64};
  static constexpr Rect kTopBand = {0, 0, 240, 44};
  static constexpr Rect kContentBand = {0, 44, 240, 220};
  static constexpr Rect kOverlayBand = {8, 192, 224, 72};
  static constexpr Rect kNavBand = {0, 264, 240, 56};

  static constexpr Rect kNavHome = {8, 278, 40, 32};
  static constexpr Rect kNavTasks = {52, 278, 40, 32};
  static constexpr Rect kNavVoice = {96, 272, 48, 42};
  static constexpr Rect kNavNotes = {148, 278, 40, 32};
  static constexpr Rect kNavSettings = {192, 278, 40, 32};

  static uint16_t stateColor(AssistantState state) {
    switch (state) {
      case AssistantState::Idle:
        return kTeal;
      case AssistantState::Listening:
        return kAmber;
      case AssistantState::Thinking:
        return kSky;
      case AssistantState::Speaking:
        return kMint;
      case AssistantState::Recording:
        return kRose;
      case AssistantState::Syncing:
        return kSteel;
      case AssistantState::ErrorState:
        return kError;
      case AssistantState::Booting:
      default:
        return kMuted;
    }
  }

  static String ageString(uint32_t ageMs) {
    if (ageMs < 1000) {
      return "just now";
    }
    const uint32_t seconds = ageMs / 1000;
    if (seconds < 60) {
      return String(seconds) + "s ago";
    }
    const uint32_t minutes = seconds / 60;
    if (minutes < 60) {
      return String(minutes) + "m ago";
    }
    const uint32_t hours = minutes / 60;
    return String(hours) + "h ago";
  }

  static String snippet(const String& text, size_t limit) {
    String clipped = text;
    clipped.replace('\n', ' ');
    clipped.trim();
    if (clipped.length() <= limit) {
      return clipped;
    }
    clipped = clipped.substring(0, limit);
    clipped.trim();
    return clipped + "...";
  }

  static bool voiceOverlayVisible(const Panel& panel) {
    return panel.wakeSessionOpen ||
           panel.state == AssistantState::Listening ||
           panel.state == AssistantState::Thinking ||
           panel.state == AssistantState::Speaking;
  }

  static String voiceTitle(const Panel& panel) {
    if (panel.wakeSessionOpen || panel.state == AssistantState::Listening) {
      return "LISTENING NOW";
    }
    switch (panel.state) {
      case AssistantState::Thinking:
        return "THINKING";
      case AssistantState::Speaking:
        return "SPEAKING";
      case AssistantState::ErrorState:
        return "VOICE ERROR";
      case AssistantState::Idle:
        return "VOICE READY";
      default:
        return String(assistantStateName(panel.state));
    }
  }

  static String voiceSubtitle(const Panel& panel) {
    if (panel.wakeSessionOpen || panel.state == AssistantState::Listening) {
      return "Speak now. Press BOOT again to stop.";
    }
    if (panel.state == AssistantState::Thinking) {
      return "Working on your request...";
    }
    if (panel.state == AssistantState::Speaking && panel.lastReply.length() > 0) {
      return snippet(panel.lastReply, 52);
    }
    if (panel.lastReply.length() > 0) {
      return String("Last reply: ") + snippet(panel.lastReply, 40);
    }
    return "Tap Voice or press BOOT to talk.";
  }

  bool hit(const Rect& rect, const TouchPoint& point) const {
    return point.x >= rect.x && point.x < (rect.x + rect.w) &&
           point.y >= rect.y && point.y < (rect.y + rect.h);
  }

  void queueAction(UiActionType type) {
    pendingAction_.type = type;
    hasPendingAction_ = true;
  }

  void switchView(ViewId view) {
    if (view_ == view) {
      return;
    }
    view_ = view;
    viewDirty_ = true;
  }

  void pollTouch(uint32_t nowMs) {
    if (!touchReady_) {
      return;
    }

    TouchPoint point{};
    const bool pressed = touch_.readPoint(point);
    if (!pressed) {
      touchActive_ = false;
      return;
    }
    if (touchActive_) {
      return;
    }
    if ((nowMs - lastTouchAtMs_) < 160) {
      return;
    }

    touchActive_ = true;
    lastTouchAtMs_ = nowMs;
    handleTap(point);
  }

  void handleTap(const TouchPoint& point) {
    if (hit(kNavHome, point)) {
      switchView(ViewId::Launcher);
      return;
    }
    if (hit(kNavTasks, point)) {
      switchView(ViewId::Tasks);
      return;
    }
    if (hit(kNavVoice, point)) {
      queueAction(UiActionType::VoiceToggle);
      return;
    }
    if (hit(kNavNotes, point)) {
      switchView(ViewId::Notes);
      return;
    }
    if (hit(kNavSettings, point)) {
      switchView(ViewId::Settings);
      return;
    }

    if (view_ == ViewId::Settings) {
      if (hit(kSettingsConnect, point)) {
        queueAction(UiActionType::WifiConnectSaved);
      } else if (hit(kSettingsDisconnect, point)) {
        queueAction(UiActionType::WifiDisconnect);
      }
    } else if (view_ == ViewId::Launcher) {
      if (hit(kHero, point)) {
        queueAction(UiActionType::VoiceToggle);
      } else if (hit(kLaunchToday, point)) {
        switchView(ViewId::Today);
      } else if (hit(kLaunchTasks, point)) {
        switchView(ViewId::Tasks);
      } else if (hit(kLaunchNotes, point)) {
        switchView(ViewId::Notes);
      } else if (hit(kLaunchSettings, point)) {
        switchView(ViewId::Settings);
      }
    }
  }

  void drawCurrentView(const Panel& panel, uint32_t nowMs) {
    switch (view_) {
      case ViewId::Launcher:
        drawLauncher(panel, nowMs);
        break;
      case ViewId::Today:
        drawToday(panel, nowMs);
        break;
      case ViewId::Tasks:
        drawTasks(panel, nowMs);
        break;
      case ViewId::Notes:
        drawNotes(panel);
        break;
      case ViewId::Settings:
        drawSettings(panel);
        break;
    }
  }

  void clearRect(const Rect& rect) {
    tft_.fillRect(rect.x, rect.y, rect.w, rect.h, kBg);
  }

  void drawTopBar(const Panel& panel) {
    tft_.fillRoundRect(kTopBar.x, kTopBar.y, kTopBar.w, kTopBar.h, 10, kNavy);
    drawText(kTopBar.x + 12, kTopBar.y + 11, String(viewTitle()), 2, kWhite, kNavy);

    const uint16_t badgeColor = stateColor(panel.state);
    tft_.fillRoundRect(132, 14, 46, 20, 8, badgeColor);
    drawText(140, 20, shortStateLabel(panel), 1, kInk, badgeColor);

    tft_.fillCircle(187, 24, 5, panel.wifiConnected ? kMint : kMuted);
    drawText(196, 20,
             panel.batteryValid ? (String(panel.batteryPercent) + "%") : String("bat?"),
             1, kWhite, kNavy);
  }

  const char* viewTitle() const {
    switch (view_) {
      case ViewId::Launcher:
        return "Menu";
      case ViewId::Today:
        return "Today";
      case ViewId::Tasks:
        return "Tasks";
      case ViewId::Notes:
        return "Notes";
      case ViewId::Settings:
      default:
        return "Settings";
    }
  }

  String shortStateLabel(const Panel& panel) const {
    if (panel.wakeSessionOpen || panel.state == AssistantState::Listening) {
      return "LIVE";
    }
    switch (panel.state) {
      case AssistantState::Idle:
        return "OK";
      case AssistantState::Thinking:
        return "THNK";
      case AssistantState::Speaking:
        return "TALK";
      case AssistantState::Recording:
        return "REC";
      case AssistantState::Syncing:
        return "SYNC";
      case AssistantState::ErrorState:
        return "ERR";
      case AssistantState::Booting:
      default:
        return "BOOT";
    }
  }

  void drawCard(const Rect& rect, uint16_t fill, const String& title, const String& subtitle) {
    tft_.fillRoundRect(rect.x, rect.y, rect.w, rect.h, 12, fill);
    tft_.drawRoundRect(rect.x, rect.y, rect.w, rect.h, 12, kWhite);
    drawText(rect.x + 10, rect.y + 10, title, 2, kInk, fill);
    drawWrappedText(rect.x + 10, rect.y + 34, rect.w - 18, 1, subtitle, kInk, fill, 3);
  }

  void drawVoiceHero(const Panel& panel) {
    const bool live = voiceOverlayVisible(panel);
    const uint16_t fill = live ? stateColor(panel.state) : kNavy;
    const uint16_t ink = kWhite;
    const String title = live ? voiceTitle(panel) : String("Voice");
    String subtitle = live ? voiceSubtitle(panel) : String("Tap here or press BOOT to talk.");
    if (!live && panel.lastReply.length() > 0) {
      subtitle = String("Last: ") + snippet(panel.lastReply, 42);
    }
    if (!live && panel.stateReason.length() > 0 &&
        panel.state != AssistantState::Idle &&
        panel.state != AssistantState::Booting) {
      subtitle = snippet(panel.stateReason, 48);
    }

    tft_.fillRoundRect(kHero.x, kHero.y, kHero.w, kHero.h, 12, fill);
    tft_.drawRoundRect(kHero.x, kHero.y, kHero.w, kHero.h, 12, kWhite);
    drawText(kHero.x + 10, kHero.y + 10, title, 2, ink, fill);
    drawWrappedText(kHero.x + 10, kHero.y + 34, kHero.w - 18, 1, subtitle, ink, fill, 3);
  }

  void drawLauncher(const Panel& panel, uint32_t nowMs) {
    drawVoiceHero(panel);

    String todayText = panel.todaySummary.length() > 0 ? snippet(panel.todaySummary, 34)
                                                       : String("No local agenda yet.");
    if (panel.lastSyncAtMs > 0 && nowMs >= panel.lastSyncAtMs) {
      todayText += "  ";
      todayText += ageString(nowMs - panel.lastSyncAtMs);
    }
    drawCard(kLaunchToday, kSand, "Today", todayText);
    drawCard(kLaunchTasks, kMint, "Tasks",
             panel.tasksSummary.length() > 0 ? snippet(panel.tasksSummary, 34)
                                             : String("No cached tasks."));
    drawCard(kLaunchNotes, kRose, "Notes",
             panel.lastNote.length() > 0 ? snippet(panel.lastNote, 30)
                                         : String("No recent note."));
    drawCard(kLaunchSettings, kPanel, "Prefs",
             panel.wifiStatusText.length() > 0 ? snippet(panel.wifiStatusText, 32)
                                               : String("Wi-Fi and device"));
  }

  void drawToday(const Panel& panel, uint32_t nowMs) {
    const uint16_t heroFill = panel.state == AssistantState::Idle ? kWhite : stateColor(panel.state);
    const String heroTitle = panel.state == AssistantState::Idle ? String("Ready")
                                                                 : String(assistantStateName(panel.state));
    String heroBody = panel.stateReason.length() > 0 ? snippet(panel.stateReason, 48)
                                                     : String("Organizer mode. Voice stays one tap away.");
    if (panel.lastReply.length() > 0 && panel.state == AssistantState::Idle) {
      heroBody = String("Last: ") + snippet(panel.lastReply, 40);
    }
    drawCard(kHero, heroFill, heroTitle, heroBody);

    String agendaBody = panel.todaySummary.length() > 0
                            ? snippet(panel.todaySummary, 74)
                            : String("Nothing scheduled locally yet.");
    if (panel.lastSyncAtMs > 0 && nowMs >= panel.lastSyncAtMs) {
      agendaBody += "  Synced ";
      agendaBody += ageString(nowMs - panel.lastSyncAtMs);
    }
    drawCard(kAgenda, kSand, "Agenda", agendaBody);

    drawCard(kTasksPreview, kMint, "Tasks",
             panel.tasksSummary.length() > 0 ? snippet(panel.tasksSummary, 36)
                                             : String("No cached tasks."));
    drawCard(kNotesPreview, kRose, "Notes",
             panel.lastNote.length() > 0 ? snippet(panel.lastNote, 34)
                                         : String("No recent note."));
  }

  void drawTasks(const Panel& panel, uint32_t nowMs) {
    drawCard(kContentCard, kMint, "Task List",
             panel.tasksSummary.length() > 0 ? panel.tasksSummary : String("Nothing cached yet."));
    const String footer = panel.lastSyncAtMs > 0 && nowMs >= panel.lastSyncAtMs
                              ? (String("Last sync ") + ageString(nowMs - panel.lastSyncAtMs))
                              : String("Use voice or sync to refresh tasks.");
    drawText(22, 236, footer, 1, kInk, kMint);
  }

  void drawNotes(const Panel& panel) {
    drawCard(kContentCard, kRose, "Notes",
             panel.lastNote.length() > 0 ? panel.lastNote : String("No note saved yet."));
    drawText(22, 220, String("Saved notes: ") + panel.noteCount, 1, kInk, kRose);
    drawText(22, 236, "Try: save note buy batteries", 1, kInk, kRose);
  }

  void drawSettings(const Panel& panel) {
    drawCard(kContentCard, kPanel, "Settings",
             panel.wifiStatusText.length() > 0 ? panel.wifiStatusText : String("Wi-Fi ready."));
    drawText(22, 162, String("Saved: ") + snippet(panel.wifiConfiguredSsid, 22), 1, kInk, kPanel);
    drawText(22, 178, String("Active: ") + snippet(panel.wifiActiveSsid, 22), 1, kInk, kPanel);
    if (panel.wifiIpAddress.length() > 0) {
      drawText(22, 194, String("IP: ") + panel.wifiIpAddress, 1, kInk, kPanel);
    }

    drawCard(kSettingsConnect, kMint, "Join", "Use saved Wi-Fi");
    drawCard(kSettingsDisconnect, kSand, "Drop", "Disconnect now");
  }

  void drawVoiceOverlay(const Panel& panel) {
    const uint16_t fill = stateColor(panel.state);
    tft_.fillRoundRect(kVoiceOverlay.x, kVoiceOverlay.y, kVoiceOverlay.w, kVoiceOverlay.h, 14, fill);
    tft_.drawRoundRect(kVoiceOverlay.x, kVoiceOverlay.y, kVoiceOverlay.w, kVoiceOverlay.h, 14, kWhite);
    drawText(kVoiceOverlay.x + 12, kVoiceOverlay.y + 12, voiceTitle(panel), 2, kInk, fill);
    drawWrappedText(kVoiceOverlay.x + 12, kVoiceOverlay.y + 34, kVoiceOverlay.w - 24, 1,
                    voiceSubtitle(panel), kInk, fill, 2);
  }

  void drawNavButton(const Rect& rect,
                     const String& label,
                     bool active,
                     uint16_t fill,
                     uint16_t ink) {
    const uint16_t bg = active ? fill : kWhite;
    const uint16_t border = active ? fill : kMuted;
    tft_.fillRoundRect(rect.x, rect.y, rect.w, rect.h, 10, bg);
    tft_.drawRoundRect(rect.x, rect.y, rect.w, rect.h, 10, border);
    drawText(rect.x + 6, rect.y + 11, label, 1, ink, bg);
  }

  void drawBottomNav(const Panel& panel) {
    drawNavButton(kNavHome, "Menu", view_ == ViewId::Launcher, kSand, kInk);
    drawNavButton(kNavTasks, "Tasks", view_ == ViewId::Tasks, kMint, kInk);
    drawNavButton(kNavNotes, "Notes", view_ == ViewId::Notes, kRose, kInk);
    drawNavButton(kNavSettings, "Prefs", view_ == ViewId::Settings, kPanel, kInk);

    const bool live = voiceOverlayVisible(panel);
    const uint16_t voiceFill = live ? stateColor(panel.state) : kNavy;
    tft_.fillRoundRect(kNavVoice.x, kNavVoice.y, kNavVoice.w, kNavVoice.h, 14, voiceFill);
    tft_.drawRoundRect(kNavVoice.x, kNavVoice.y, kNavVoice.w, kNavVoice.h, 14, kWhite);
    drawText(kNavVoice.x + 8, kNavVoice.y + 10, live ? "Stop" : "Voice", 1, kWhite, voiceFill);
    drawText(kNavVoice.x + 10, kNavVoice.y + 22, live ? "live" : "ready", 1, kWhite, voiceFill);
  }

  void drawText(int16_t x,
                int16_t y,
                const String& text,
                uint8_t size,
                uint16_t fg,
                uint16_t bg) {
    tft_.setTextSize(size);
    tft_.setTextColor(fg, bg);
    tft_.setCursor(x, y);
    tft_.print(text);
  }

  void drawWrappedText(int16_t x,
                       int16_t y,
                       int16_t maxWidth,
                       uint8_t size,
                       const String& text,
                       uint16_t fg,
                       uint16_t bg,
                       uint8_t maxLines) {
    const int16_t charW = 6 * size;
    const int16_t lineH = 8 * size + 4;
    const int16_t maxChars = maxWidth / charW;
    if (maxChars <= 0) {
      return;
    }

    String word;
    String line;
    int16_t cursorY = y;
    uint8_t lines = 0;

    for (size_t i = 0; i <= text.length(); ++i) {
      const char c = i < text.length() ? text[i] : ' ';
      if (c == ' ' || c == '\n' || i == text.length()) {
        if (word.length() > 0) {
          const String candidate = line.length() > 0 ? (line + " " + word) : word;
          if (candidate.length() <= maxChars) {
            line = candidate;
          } else {
            if (line.length() > 0) {
              drawText(x, cursorY, line, size, fg, bg);
              cursorY += lineH;
              lines++;
            }
            line = word;
          }
          word = "";
        }
        if (c == '\n' && line.length() > 0) {
          drawText(x, cursorY, line, size, fg, bg);
          cursorY += lineH;
          lines++;
          line = "";
        }
        if (lines >= maxLines) {
          return;
        }
      } else {
        word += c;
      }
    }

    if (line.length() > 0 && lines < maxLines) {
      drawText(x, cursorY, line, size, fg, bg);
    }
  }

  DirectIli9341Gfx tft_;
  Ft6336Touch touch_;
  Panel last_;
  UiAction pendingAction_;
  ViewId view_ = ViewId::Launcher;
  bool ready_ = false;
  bool touchReady_ = false;
  bool firstDraw_ = true;
  bool viewDirty_ = true;
  bool touchActive_ = false;
  bool hasPendingAction_ = false;
  uint32_t lastTouchAtMs_ = 0;
  uint32_t lastDrawAtMs_ = 0;
};
