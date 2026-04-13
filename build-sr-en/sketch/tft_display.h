#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\tft_display.h"
#pragma once

#include <Arduino.h>
#include <TFT_eSPI.h>

#include "assistant_types.h"
#include "board_pins.h"

// Layout (320 x 240, landscape rotation):
//   y=  0..35  Header: state color bar with state name + wifi + battery
//   y= 36..203 Reply area: black bg, word-wrapped last reply
//   y=204..239 Footer: dark bg, note count + session status

class TftDisplay {
 public:
  struct Panel {
    AssistantState state     = AssistantState::Booting;
    String         lastReply;
    bool           wifiConnected  = false;
    uint16_t       batteryPercent = 0;
    bool           batteryValid   = false;
    uint32_t       noteCount      = 0;
    bool           wakeSessionOpen = false;
  };

  bool begin() {
    pinMode(PIN_TFT_BL, OUTPUT);
    digitalWrite(PIN_TFT_BL, HIGH);

    tft_.init();
    tft_.setRotation(1);  // landscape, USB on left
    Serial.printf("[TFT] driver init done: w=%d h=%d cs=%d dc=%d mosi=%d sclk=%d\n",
                  tft_.width(), tft_.height(),
                  TFT_CS, TFT_DC, TFT_MOSI, TFT_SCLK);
    tft_.fillScreen(TFT_BLACK);
    ready_ = true;
    return true;
  }

  // Call every loop. Redraws only when content changes; throttled to kMinRedrawMs.
  void poll(const Panel& panel, uint32_t nowMs) {
    if (!ready_) {
      return;
    }

    const bool stateChanged = panel.state != last_.state;
    const bool replyChanged = panel.lastReply != last_.lastReply;
    const bool metaChanged  = panel.wifiConnected    != last_.wifiConnected  ||
                              panel.batteryPercent   != last_.batteryPercent ||
                              panel.batteryValid     != last_.batteryValid   ||
                              panel.noteCount        != last_.noteCount      ||
                              panel.wakeSessionOpen  != last_.wakeSessionOpen;

    const bool anything = firstDraw_ || stateChanged || replyChanged || metaChanged;
    if (!anything) {
      return;
    }
    if (!firstDraw_ && (nowMs - lastRedrawMs_) < kMinRedrawMs) {
      return;
    }

    lastRedrawMs_ = nowMs;
    firstDraw_    = false;
    last_         = panel;

    drawHeader(panel);
    drawReply(panel);
    drawFooter(panel);
  }

 private:
  static constexpr uint32_t kMinRedrawMs = 200;

  // ── layout constants ────────────────────────────────────────────────────────
  static constexpr int kHdrY  = 0;
  static constexpr int kHdrH  = 36;
  static constexpr int kBodyY = kHdrH;
  static constexpr int kFtrH  = 36;
  static constexpr int kFtrY  = 240 - kFtrH;
  static constexpr int kBodyH = kFtrY - kBodyY;
  static constexpr int kW     = 320;

  // ── colors ───────────────────────────────────────────────────────────────────
  static constexpr uint16_t kColBlack   = TFT_BLACK;
  static constexpr uint16_t kColWhite   = TFT_WHITE;
  static constexpr uint16_t kColDark    = 0x1082;  // #101010
  static constexpr uint16_t kColGreen   = 0x07E0;
  static constexpr uint16_t kColGray    = 0x7BEF;
  static constexpr uint16_t kColRed     = TFT_RED;
  static constexpr uint16_t kColYellow  = TFT_YELLOW;

  static uint16_t stateColor(AssistantState s) {
    switch (s) {
      case AssistantState::Booting:    return 0x4208;  // #404040
      case AssistantState::Idle:       return 0x2104;  // #202020
      case AssistantState::Listening:  return 0x001F;  // blue
      case AssistantState::Thinking:   return 0x8C00;  // amber
      case AssistantState::Speaking:   return 0x0410;  // teal
      case AssistantState::Recording:  return 0x9800;  // dark red
      case AssistantState::Syncing:    return 0x4010;  // purple
      case AssistantState::ErrorState: return TFT_RED;
    }
    return 0x2104;
  }

  // ── draw header ──────────────────────────────────────────────────────────────
  void drawHeader(const Panel& p) {
    const uint16_t bg = stateColor(p.state);
    tft_.fillRect(0, kHdrY, kW, kHdrH, bg);

    // State name (Font 4, left-aligned, vertically centred)
    tft_.setTextFont(4);
    tft_.setTextColor(kColWhite, bg);
    tft_.setTextDatum(ML_DATUM);
    tft_.drawString(assistantStateName(p.state), 8, kHdrY + kHdrH / 2);

    // Battery (Font 2, right side)
    tft_.setTextFont(2);
    tft_.setTextDatum(MR_DATUM);
    String batStr;
    if (p.batteryValid) {
      batStr = String(p.batteryPercent) + "%";
      tft_.setTextColor(p.batteryPercent < 20 ? kColRed : kColWhite, bg);
    } else {
      batStr = "bat?";
      tft_.setTextColor(kColGray, bg);
    }
    tft_.drawString(batStr, kW - 6, kHdrY + kHdrH / 2);

    // WiFi dot
    const uint16_t wifiCol = p.wifiConnected ? kColGreen : kColGray;
    const int wifiX = kW - 6 - tft_.textWidth(batStr) - 14;
    tft_.fillCircle(wifiX, kHdrY + kHdrH / 2, 5, wifiCol);
  }

  // ── draw reply area ──────────────────────────────────────────────────────────
  void drawReply(const Panel& p) {
    tft_.fillRect(0, kBodyY, kW, kBodyH, kColBlack);

    if (p.lastReply.length() == 0) {
      return;
    }

    tft_.setTextFont(2);
    tft_.setTextColor(kColWhite, kColBlack);

    const int lineH   = 18;
    const int marginX = 8;
    const int maxW    = kW - marginX * 2;
    const int maxLines = kBodyH / lineH;

    int curY = kBodyY + 6;
    int lines = 0;

    // Simple word-wrap: split on spaces, build lines that fit in maxW.
    String word;
    String line;
    const String& text = p.lastReply;
    for (size_t i = 0; i <= text.length() && lines < maxLines; ++i) {
      const char c = (i < text.length()) ? text[i] : ' ';
      if (c == ' ' || c == '\n' || i == text.length()) {
        if (word.length() == 0) {
          continue;
        }
        const String candidate = line.length() > 0 ? (line + ' ' + word) : word;
        if (tft_.textWidth(candidate) <= maxW) {
          line = candidate;
        } else {
          if (line.length() > 0) {
            tft_.drawString(line, marginX, curY);
            curY += lineH;
            lines++;
          }
          line = word;
        }
        word = "";
        if (c == '\n' && line.length() > 0) {
          tft_.drawString(line, marginX, curY);
          curY += lineH;
          lines++;
          line = "";
        }
      } else {
        word += c;
      }
    }
    if (line.length() > 0 && lines < maxLines) {
      tft_.drawString(line, marginX, curY);
    }
  }

  // ── draw footer ──────────────────────────────────────────────────────────────
  void drawFooter(const Panel& p) {
    tft_.fillRect(0, kFtrY, kW, kFtrH, kColDark);

    tft_.setTextFont(2);
    tft_.setTextColor(kColGray, kColDark);
    tft_.setTextDatum(ML_DATUM);
    tft_.drawString(String("Notes: ") + p.noteCount, 8, kFtrY + kFtrH / 2);

    tft_.setTextDatum(MR_DATUM);
    const char* sessionStr = p.wakeSessionOpen ? "Session: OPEN" : "Session: closed";
    tft_.setTextColor(p.wakeSessionOpen ? kColWhite : kColGray, kColDark);
    tft_.drawString(sessionStr, kW - 8, kFtrY + kFtrH / 2);
  }

  TFT_eSPI tft_;
  Panel    last_;
  bool     ready_       = false;
  bool     firstDraw_   = true;
  uint32_t lastRedrawMs_ = 0;
};
