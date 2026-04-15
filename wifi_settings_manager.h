#pragma once

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>

#include "assistant_config.h"
#if __has_include("secrets.h")
#include "secrets.h"
#endif

#ifndef WIFI_SSID
#define WIFI_SSID ""
#endif

#ifndef WIFI_PASSWORD
#define WIFI_PASSWORD ""
#endif

class WifiSettingsManager {
 public:
  void begin(uint32_t nowMs = 0) {
    WiFi.mode(WIFI_STA);
    WiFi.persistent(false);
    WiFi.setAutoReconnect(true);
    WiFi.setSleep(false);

    prefsReady_ = prefs_.begin("mrbob_cfg", false);
    const String explicitSsid = sanitize(String(WIFI_SSID), 32);
    const String explicitPassword = sanitize(String(WIFI_PASSWORD), 64);
    const bool hasExplicitWifi = explicitSsid.length() > 0;

    configuredSsid_ = sanitize(
        prefsReady_ ? prefs_.getString("wifi_ssid", hasExplicitWifi ? explicitSsid : String(kDefaultWifiSsid))
                    : (hasExplicitWifi ? explicitSsid : String(kDefaultWifiSsid)),
        32);
    configuredPassword_ = sanitize(
        prefsReady_ ? prefs_.getString("wifi_pwd", hasExplicitWifi ? explicitPassword : String(kDefaultWifiPassword))
                    : (hasExplicitWifi ? explicitPassword : String(kDefaultWifiPassword)),
        64);

    // Explicit project credentials should win over any stale saved values so the
    // board can recover without manual UI cleanup.
    if (hasExplicitWifi &&
        (configuredSsid_ != explicitSsid || configuredPassword_ != explicitPassword)) {
      configuredSsid_ = explicitSsid;
      configuredPassword_ = explicitPassword;
      persist();
    }

    if (configuredSsid_.length() > 0) {
      startConnect(configuredSsid_, configuredPassword_, nowMs, false);
    } else {
      statusText_ = "Set Wi-Fi credentials";
    }
  }

  void poll(uint32_t nowMs) {
    const wl_status_t wifiStatus = WiFi.status();

    if (connecting_) {
      if (wifiStatus == WL_CONNECTED) {
        connecting_ = false;
        statusText_ = String("Connected to ") + WiFi.SSID();
        return;
      }

      if (connectDeadlineAtMs_ != 0 && static_cast<int32_t>(connectDeadlineAtMs_ - nowMs) <= 0) {
        connecting_ = false;
        WiFi.disconnect(false, false);
        statusText_ = String("Connect timed out: ") + pendingSsid_;
        retryAtMs_ = nowMs + 5000;
        pendingSsid_ = "";
        return;
      }

      statusText_ = String("Connecting to ") + pendingSsid_;
      return;
    }

    if (wifiStatus == WL_CONNECTED) {
      statusText_ = String("Connected to ") + WiFi.SSID();
      return;
    }

    if (configuredSsid_.length() == 0) {
      statusText_ = "Wi-Fi not configured";
    } else {
      statusText_ = String("Saved network: ") + configuredSsid_;
      if (retryAtMs_ != 0 && static_cast<int32_t>(retryAtMs_ - nowMs) <= 0) {
        retryAtMs_ = 0;
        startConnect(configuredSsid_, configuredPassword_, nowMs, true);
      }
    }
  }

  void saveAndConnect(const String& ssid, const String& password, uint32_t nowMs) {
    configuredSsid_ = sanitize(ssid, 32);
    configuredPassword_ = sanitize(password, 64);
    persist();

    if (configuredSsid_.length() == 0) {
      connecting_ = false;
      WiFi.disconnect(false, false);
      statusText_ = "SSID required";
      return;
    }

    startConnect(configuredSsid_, configuredPassword_, nowMs, true);
  }

  void connectSaved(uint32_t nowMs) {
    if (configuredSsid_.length() == 0) {
      statusText_ = "No saved Wi-Fi yet";
      return;
    }
    startConnect(configuredSsid_, configuredPassword_, nowMs, true);
  }

  void disconnect() {
    connecting_ = false;
    pendingSsid_ = "";
    connectDeadlineAtMs_ = 0;
    WiFi.disconnect(false, false);
    statusText_ = "Disconnected";
  }

  void forget() {
    disconnect();
    configuredSsid_ = "";
    configuredPassword_ = "";
    if (prefsReady_) {
      prefs_.remove("wifi_ssid");
      prefs_.remove("wifi_pwd");
    }
    statusText_ = "Saved Wi-Fi cleared";
  }

  bool isConnected() const {
    return WiFi.status() == WL_CONNECTED;
  }

  bool isBusy() const {
    return connecting_;
  }

  const String& configuredSsid() const {
    return configuredSsid_;
  }

  String activeSsid() const {
    if (WiFi.status() == WL_CONNECTED) {
      return WiFi.SSID();
    }
    if (connecting_ && pendingSsid_.length() > 0) {
      return pendingSsid_;
    }
    return configuredSsid_;
  }

  String ipAddress() const {
    if (WiFi.status() != WL_CONNECTED) {
      return String();
    }
    return WiFi.localIP().toString();
  }

  const String& statusText() const {
    return statusText_;
  }

 private:
  static String sanitize(const String& raw, size_t maxLen) {
    String text = raw;
    text.trim();
    if (text.length() > maxLen) {
      text = text.substring(0, maxLen);
      text.trim();
    }
    return text;
  }

  void persist() {
    if (!prefsReady_) {
      return;
    }
    prefs_.putString("wifi_ssid", configuredSsid_);
    prefs_.putString("wifi_pwd", configuredPassword_);
  }

  void startConnect(const String& ssid, const String& password, uint32_t nowMs, bool forceRestart) {
    if (ssid.length() == 0) {
      statusText_ = "SSID required";
      return;
    }

    if (WiFi.status() == WL_CONNECTED && WiFi.SSID() == ssid && !forceRestart) {
      statusText_ = String("Connected to ") + ssid;
      connecting_ = false;
      pendingSsid_ = "";
      connectDeadlineAtMs_ = 0;
      return;
    }

    WiFi.disconnect(false, false);
    WiFi.begin(ssid.c_str(), password.c_str());
    connecting_ = true;
    pendingSsid_ = ssid;
    connectDeadlineAtMs_ = nowMs + kWifiConnectTimeoutMs;
    retryAtMs_ = 0;
    statusText_ = String("Connecting to ") + ssid;
  }

  Preferences prefs_;
  bool prefsReady_ = false;
  bool connecting_ = false;
  uint32_t connectDeadlineAtMs_ = 0;
  uint32_t retryAtMs_ = 0;
  String configuredSsid_;
  String configuredPassword_;
  String pendingSsid_;
  String statusText_ = "Wi-Fi boot";
};
