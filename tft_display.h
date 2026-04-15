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

    const bool changed = firstDraw_ || viewDirty_ ||
                         panel.state != last_.state ||
                         panel.stateReason != last_.stateReason ||
                         panel.lastReply != last_.lastReply ||
                         panel.wifiConnected != last_.wifiConnected ||
                         panel.wifiBusy != last_.wifiBusy ||
                         panel.wifiConfiguredSsid != last_.wifiConfiguredSsid ||
                         panel.wifiActiveSsid != last_.wifiActiveSsid ||
                         panel.wifiIpAddress != last_.wifiIpAddress ||
                         panel.wifiStatusText != last_.wifiStatusText ||
                         panel.batteryPercent != last_.batteryPercent ||
                         panel.batteryValid != last_.batteryValid ||
                         panel.noteCount != last_.noteCount ||
                         panel.wakeSessionOpen != last_.wakeSessionOpen ||
                         panel.todaySummary != last_.todaySummary ||
                         panel.tasksSummary != last_.tasksSummary ||
                         panel.lastNote != last_.lastNote ||
                         panel.lastSyncAtMs != last_.lastSyncAtMs;
    if (!changed) {
      return;
    }

    if (!firstDraw_ && !viewDirty_ && (nowMs - lastDrawAtMs_) < 80) {
      return;
    }

    last_ = panel;
    firstDraw_ = false;
    viewDirty_ = false;
    lastDrawAtMs_ = nowMs;
    draw(panel, nowMs);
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

  static constexpr int16_t kScreenW = 240;
  static constexpr int16_t kScreenH = 320;

  static constexpr uint16_t kBg = 0xE73C;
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

  static constexpr Rect kBackButton = {12, 12, 58, 24};
  static constexpr Rect kTodayCard = {12, 58, 102, 76};
  static constexpr Rect kTasksCard = {126, 58, 102, 76};
  static constexpr Rect kNotesCard = {12, 146, 102, 76};
  static constexpr Rect kSettingsCard = {126, 146, 102, 76};
  static constexpr Rect kVoiceBanner = {12, 228, 216, 52};
  static constexpr Rect kWifiConnectButton = {12, 258, 102, 44};
  static constexpr Rect kWifiDisconnectButton = {126, 258, 102, 44};

  static uint16_t stateColor(AssistantState state) {
    switch (state) {
      case AssistantState::Idle:
        return kTeal;
      case AssistantState::Listening:
        return kAmber;
      case AssistantState::Thinking:
        return 0xB4DA;
      case AssistantState::Speaking:
        return kMint;
      case AssistantState::Recording:
        return 0xD986;
      case AssistantState::Syncing:
        return 0x8C71;
      case AssistantState::ErrorState:
        return 0xF800;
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

  static String stateBadgeLabel(const Panel& panel) {
    if (panel.wakeSessionOpen || panel.state == AssistantState::Listening) {
      return "LISTEN";
    }
    switch (panel.state) {
      case AssistantState::Idle:
        return "READY";
      case AssistantState::Thinking:
        return "THINK";
      case AssistantState::Speaking:
        return "SPEAK";
      case AssistantState::Recording:
        return "REC";
      case AssistantState::Syncing:
        return "SYNC";
      case AssistantState::ErrorState:
        return "ERROR";
      case AssistantState::Booting:
      default:
        return "BOOT";
    }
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
    if ((nowMs - lastTouchAtMs_) < 180) {
      return;
    }

    touchActive_ = true;
    lastTouchAtMs_ = nowMs;
    handleTap(point);
  }

  void handleTap(const TouchPoint& point) {
    if (view_ != ViewId::Launcher && hit(kBackButton, point)) {
      switchView(ViewId::Launcher);
      return;
    }

    if (view_ == ViewId::Launcher) {
      if (hit(kTodayCard, point)) {
        switchView(ViewId::Today);
      } else if (hit(kTasksCard, point)) {
        switchView(ViewId::Tasks);
      } else if (hit(kNotesCard, point)) {
        switchView(ViewId::Notes);
      } else if (hit(kSettingsCard, point)) {
        switchView(ViewId::Settings);
      }
      return;
    }

    if (view_ == ViewId::Settings) {
      if (hit(kWifiConnectButton, point)) {
        queueAction(UiActionType::WifiConnectSaved);
      } else if (hit(kWifiDisconnectButton, point)) {
        queueAction(UiActionType::WifiDisconnect);
      }
    }
  }

  void draw(const Panel& panel, uint32_t nowMs) {
    tft_.fillScreen(kBg);
    drawHeader(panel);

    switch (view_) {
      case ViewId::Launcher:
        drawLauncher(panel, nowMs);
        break;
      case ViewId::Today:
        drawTextPage(panel.todaySummary, panel, nowMs);
        break;
      case ViewId::Tasks:
        drawTextPage(panel.tasksSummary, panel, nowMs);
        break;
      case ViewId::Notes:
        drawNotes(panel);
        break;
      case ViewId::Settings:
        drawSettings(panel);
        break;
    }
  }

  void drawHeader(const Panel& panel) {
    tft_.fillRoundRect(8, 8, 224, 34, 10, kNavy);
    drawText(18, 18, view_ == ViewId::Launcher ? "MrBob" : String(viewTitle()), 2, kWhite, kNavy);

    const uint16_t pillColor = panel.wakeSessionOpen ? stateColor(AssistantState::Listening)
                                                     : stateColor(panel.state);
    tft_.fillRoundRect(138, 14, 62, 20, 8, pillColor);
    drawText(145, 20,
             stateBadgeLabel(panel),
             1, kInk, pillColor);

    tft_.fillCircle(206, 24, 5, panel.wifiConnected ? kMint : kMuted);
    drawText(214, 20,
             panel.batteryValid ? (String(panel.batteryPercent) + "%") : String("bat?"),
             1, kWhite, kNavy);
  }

  const char* viewTitle() const {
    switch (view_) {
      case ViewId::Today:
        return "Today";
      case ViewId::Tasks:
        return "Tasks";
      case ViewId::Notes:
        return "Notes";
      case ViewId::Settings:
        return "Settings";
      case ViewId::Launcher:
      default:
        return "MrBob";
    }
  }

  void drawCard(const Rect& rect, uint16_t fill, const String& title, const String& subtitle) {
    tft_.fillRoundRect(rect.x, rect.y, rect.w, rect.h, 12, fill);
    tft_.drawRoundRect(rect.x, rect.y, rect.w, rect.h, 12, kWhite);
    drawText(rect.x + 10, rect.y + 10, title, 2, kInk, fill);
    drawWrappedText(rect.x + 10, rect.y + 36, rect.w - 18, 1, subtitle, kInk, fill, 2);
  }

  void drawLauncher(const Panel& panel, uint32_t nowMs) {
    drawCard(kTodayCard, kSand, "Today", snippet(panel.todaySummary, 36));
    drawCard(kTasksCard, kMint, "Tasks", snippet(panel.tasksSummary, 36));
    drawCard(kNotesCard, kRose, "Notes",
             String(panel.noteCount) + " saved  " + snippet(panel.lastNote, 18));
    drawCard(kSettingsCard, kPanel, "Settings",
             panel.wifiStatusText.length() > 0 ? snippet(panel.wifiStatusText, 34)
                                               : String("Wi-Fi and device"));

    drawVoiceBanner(panel);
    drawText(12, 292, String("Up ") + ageString(nowMs), 1, kMuted, kBg);
  }

  void drawBackButton() {
    tft_.fillRoundRect(kBackButton.x, kBackButton.y, kBackButton.w, kBackButton.h, 8, kPanel);
    tft_.drawRoundRect(kBackButton.x, kBackButton.y, kBackButton.w, kBackButton.h, 8, kWhite);
    drawText(kBackButton.x + 11, kBackButton.y + 8, "Menu", 1, kInk, kPanel);
  }

  void drawTextPage(const String& body, const Panel& panel, uint32_t nowMs) {
    drawBackButton();

    tft_.fillRoundRect(10, 48, 220, 260, 12, kPanel);
    if (panel.lastSyncAtMs > 0 && nowMs >= panel.lastSyncAtMs) {
      drawText(20, 60, String("Last sync ") + ageString(nowMs - panel.lastSyncAtMs), 1, kMuted, kPanel);
    } else {
      drawText(20, 60, "Local cache", 1, kMuted, kPanel);
    }

    drawWrappedText(20, 84, 200, 1, body.length() > 0 ? body : String("Nothing here yet."),
                    kInk, kPanel, 13);
  }

  void drawNotes(const Panel& panel) {
    drawBackButton();

    tft_.fillRoundRect(10, 48, 220, 260, 12, kRose);
    drawText(20, 60, String("Saved notes: ") + panel.noteCount, 1, kInk, kRose);
    drawText(20, 76, "Use BOOT voice, then say:", 1, kInk, kRose);
    drawText(20, 92, "\"save note buy milk\"", 1, kInk, kRose);
    drawWrappedText(20, 120, 200, 1,
                    panel.lastNote.length() > 0 ? panel.lastNote : String("No note saved yet."),
                    kInk, kRose, 10);
  }

  void drawSettings(const Panel& panel) {
    drawBackButton();

    tft_.fillRoundRect(10, 48, 220, 200, 12, kPanel);
    drawText(20, 60, panel.wifiConnected ? "Wi-Fi connected" : "Wi-Fi offline", 1, kInk, kPanel);
    drawText(20, 78, String("Saved: ") + snippet(panel.wifiConfiguredSsid, 18), 1, kInk, kPanel);
    drawText(20, 96, String("Active: ") + snippet(panel.wifiActiveSsid, 18), 1, kInk, kPanel);
    if (panel.wifiIpAddress.length() > 0) {
      drawText(20, 114, String("IP: ") + panel.wifiIpAddress, 1, kInk, kPanel);
    }
    drawWrappedText(20, 140, 200, 1, panel.wifiStatusText, kMuted, kPanel, 4);

    drawCard(kWifiConnectButton, kMint, "Join", "Use saved Wi-Fi");
    drawCard(kWifiDisconnectButton, kSand, "Drop", "Disconnect now");
  }

  void drawVoiceBanner(const Panel& panel) {
    const bool listening = panel.wakeSessionOpen || panel.state == AssistantState::Listening;
    const bool busyVoice = panel.state == AssistantState::Thinking || panel.state == AssistantState::Speaking;
    const uint16_t fill = listening ? kAmber : (busyVoice ? kMint : kWhite);
    const uint16_t border = listening ? 0xC2C0 : (busyVoice ? kTeal : kMuted);
    const uint16_t fg = listening ? kInk : kInk;
    const String title = listening ? String("LISTENING NOW")
                                   : (busyVoice ? String(assistantStateName(panel.state))
                                                : String("VOICE READY"));

    String subtitle;
    if (listening) {
      subtitle = "Press BOOT again to stop.";
    } else if (panel.lastReply.length() > 0) {
      subtitle = String("Last: ") + snippet(panel.lastReply, 26);
    } else {
      subtitle = "Press BOOT to start listening.";
    }

    tft_.fillRoundRect(kVoiceBanner.x, kVoiceBanner.y, kVoiceBanner.w, kVoiceBanner.h, 12, fill);
    tft_.drawRoundRect(kVoiceBanner.x, kVoiceBanner.y, kVoiceBanner.w, kVoiceBanner.h, 12, border);
    drawText(kVoiceBanner.x + 12, kVoiceBanner.y + 10, title, 2, fg, fill);
    drawWrappedText(kVoiceBanner.x + 12, kVoiceBanner.y + 30, kVoiceBanner.w - 24, 1,
                    subtitle, fg, fill, 2);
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
            drawText(x, cursorY, line, size, fg, bg);
            cursorY += lineH;
            lines++;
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
