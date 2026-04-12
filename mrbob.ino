
#include "tft_espi_local_setup.h"

#include <Arduino.h>
#include <ArduinoJson.h>
#include <FS.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <SD_MMC.h>
#include <TFT_eSPI.h>
#include <lvgl.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <Wire.h>
#include <esp_heap_caps.h>
#include <cstring>
#include <math.h>
#include <stdlib.h>
#include <time.h>

#include "board_pins.h"
#include "es8311_codec.h"
#include "ft6336_touch.h"
#include "secrets.example.h"
#if __has_include("secrets.h")
#include "secrets.h"
#endif
#include "i2s_mic_capture.h"

#define ASSISTANT_HAS_LOCAL_SR 1

enum class AssistantState {
  Booting,
  ConnectingWiFi,
  Idle,
  Listening,
  Transcribing,
  Thinking,
  Speaking,
  Error
};

static const uint16_t SCREEN_WIDTH = 240;
static const uint16_t SCREEN_HEIGHT = 320;

#ifndef ASSISTANT_CAPTURE_MAX_SECONDS
#define ASSISTANT_CAPTURE_MAX_SECONDS 18
#endif

#ifndef ASSISTANT_HANDSFREE_CAPTURE_MAX_SECONDS
#define ASSISTANT_HANDSFREE_CAPTURE_MAX_SECONDS 8
#endif

#ifndef ASSISTANT_VAD_START_RMS
#define ASSISTANT_VAD_START_RMS 0.012f
#endif

#ifndef ASSISTANT_VAD_STOP_RMS
#define ASSISTANT_VAD_STOP_RMS 0.007f
#endif

#ifndef ASSISTANT_VAD_TRAILING_SILENCE_MS
#define ASSISTANT_VAD_TRAILING_SILENCE_MS 900
#endif

#ifndef ASSISTANT_VAD_MAX_WAIT_MS
#define ASSISTANT_VAD_MAX_WAIT_MS 2200
#endif

#ifndef ASSISTANT_VAD_MIN_SPEECH_MS
#define ASSISTANT_VAD_MIN_SPEECH_MS 280
#endif

#ifndef ASSISTANT_VAD_PREROLL_MS
#define ASSISTANT_VAD_PREROLL_MS 260
#endif

#ifndef ASSISTANT_HANDSFREE_VAD_TRAILING_SILENCE_MS
#define ASSISTANT_HANDSFREE_VAD_TRAILING_SILENCE_MS 520
#endif

#ifndef ASSISTANT_HANDSFREE_VAD_MAX_WAIT_MS
#define ASSISTANT_HANDSFREE_VAD_MAX_WAIT_MS 1400
#endif

#ifndef ASSISTANT_HANDSFREE_VAD_MIN_SPEECH_MS
#define ASSISTANT_HANDSFREE_VAD_MIN_SPEECH_MS 220
#endif

#ifndef ASSISTANT_HANDSFREE_VAD_PREROLL_MS
#define ASSISTANT_HANDSFREE_VAD_PREROLL_MS 200
#endif

#ifndef ASSISTANT_BUSY_STATE_TIMEOUT_MS
#define ASSISTANT_BUSY_STATE_TIMEOUT_MS 120000
#endif

#ifndef ASSISTANT_WATCHDOG_MAX_STRIKES
#define ASSISTANT_WATCHDOG_MAX_STRIKES 3
#endif

#ifndef ASSISTANT_LOW_HEAP_THRESHOLD_BYTES
#define ASSISTANT_LOW_HEAP_THRESHOLD_BYTES 7000
#endif

#ifndef ASSISTANT_STT_UPLOAD_MAX_SECONDS
#define ASSISTANT_STT_UPLOAD_MAX_SECONDS 4
#endif

#ifndef ASSISTANT_STT_UPLOAD_MAX_SECONDS_HANDSFREE
#define ASSISTANT_STT_UPLOAD_MAX_SECONDS_HANDSFREE 3
#endif

#ifndef ASSISTANT_STT_MAX_RETRIES
#define ASSISTANT_STT_MAX_RETRIES 0
#endif

#ifndef ASSISTANT_STT_TRIM_FRAME_MS
#define ASSISTANT_STT_TRIM_FRAME_MS 20
#endif

#ifndef ASSISTANT_STT_TRIM_MIN_RMS
#define ASSISTANT_STT_TRIM_MIN_RMS 0.008f
#endif

#ifndef ASSISTANT_STT_TRIM_NOISE_MULTIPLIER
#define ASSISTANT_STT_TRIM_NOISE_MULTIPLIER 1.35f
#endif

#ifndef ASSISTANT_STT_TRIM_TRAILING_SILENCE_MS
#define ASSISTANT_STT_TRIM_TRAILING_SILENCE_MS 180
#endif

#ifndef ASSISTANT_STAGE_TIMEOUT_TRANSCRIBING_MS
#define ASSISTANT_STAGE_TIMEOUT_TRANSCRIBING_MS 30000
#endif

#ifndef ASSISTANT_UI_TAB_SWITCH_ANIM
#define ASSISTANT_UI_TAB_SWITCH_ANIM 0
#endif

#ifndef ASSISTANT_LOCAL_WAKE_RETRY_BACKOFF_MS
#define ASSISTANT_LOCAL_WAKE_RETRY_BACKOFF_MS 1200
#endif

#ifndef ASSISTANT_SD_RECORD_ENABLED
#define ASSISTANT_SD_RECORD_ENABLED 0
#endif

#ifndef ASSISTANT_SD_TRANSCRIBE_DEFERRED
#define ASSISTANT_SD_TRANSCRIBE_DEFERRED 0
#endif

#ifndef ASSISTANT_SD_AUTO_TRANSCRIBE_WHEN_ONLINE
#define ASSISTANT_SD_AUTO_TRANSCRIBE_WHEN_ONLINE 1
#endif

#ifndef ASSISTANT_LOCAL_WAKE_MIN_TRIGGER_RMS
#define ASSISTANT_LOCAL_WAKE_MIN_TRIGGER_RMS 0.014f
#endif

#ifndef ASSISTANT_LOCAL_WAKE_MIN_TRIGGER_PEAK
#define ASSISTANT_LOCAL_WAKE_MIN_TRIGGER_PEAK 0.050f
#endif

#ifndef ASSISTANT_LOCAL_WAKE_NOISE_RMS_MULTIPLIER
#define ASSISTANT_LOCAL_WAKE_NOISE_RMS_MULTIPLIER 2.4f
#endif

#ifndef ASSISTANT_LOCAL_WAKE_NOISE_PEAK_MULTIPLIER
#define ASSISTANT_LOCAL_WAKE_NOISE_PEAK_MULTIPLIER 2.1f
#endif

#ifndef ASSISTANT_LOCAL_WAKE_NOISE_FLOOR_ALPHA
#define ASSISTANT_LOCAL_WAKE_NOISE_FLOOR_ALPHA 0.035f
#endif

#ifndef ASSISTANT_LOCAL_WAKE_NOISE_FLOOR_MAX_RISE
#define ASSISTANT_LOCAL_WAKE_NOISE_FLOOR_MAX_RISE 1.30f
#endif

#ifndef ASSISTANT_LOCAL_WAKE_HEALTH_RAWPK_MIN
#define ASSISTANT_LOCAL_WAKE_HEALTH_RAWPK_MIN 0.0038f
#endif

#ifndef ASSISTANT_LOCAL_WAKE_HEALTH_RAWPK_STREAK
#define ASSISTANT_LOCAL_WAKE_HEALTH_RAWPK_STREAK 4
#endif

#ifndef ASSISTANT_LOCAL_WAKE_HEALTH_RAWPK_RECOVER_COOLDOWN_MS
#define ASSISTANT_LOCAL_WAKE_HEALTH_RAWPK_RECOVER_COOLDOWN_MS 18000
#endif

#ifndef ASSISTANT_LOCAL_WAKE_ACCEPT_WAKEWORD_EVENTS
#define ASSISTANT_LOCAL_WAKE_ACCEPT_WAKEWORD_EVENTS 1
#endif

#ifndef ASSISTANT_VAD_NOISE_MULTIPLIER
#define ASSISTANT_VAD_NOISE_MULTIPLIER 2.6f
#endif

#ifndef ASSISTANT_TFT_INVERT_COLORS
#define ASSISTANT_TFT_INVERT_COLORS 1
#endif

#ifndef ASSISTANT_PHYSICAL_INPUT_ENABLED
#define ASSISTANT_PHYSICAL_INPUT_ENABLED 1
#endif

#ifndef ASSISTANT_MANUAL_TEXT_INPUT_ENABLED
#define ASSISTANT_MANUAL_TEXT_INPUT_ENABLED 0
#endif

#ifndef ASSISTANT_NOTES_SECTION_ENABLED
#define ASSISTANT_NOTES_SECTION_ENABLED 0
#endif

#ifndef ASSISTANT_TOUCH_SWAP_XY
#define ASSISTANT_TOUCH_SWAP_XY 0
#endif

#ifndef ASSISTANT_TOUCH_FLIP_X
#define ASSISTANT_TOUCH_FLIP_X 0
#endif

#ifndef ASSISTANT_TOUCH_FLIP_Y_PORTRAIT
#define ASSISTANT_TOUCH_FLIP_Y_PORTRAIT 0
#endif

#ifndef ASSISTANT_TOUCH_FLIP_Y_LANDSCAPE
#define ASSISTANT_TOUCH_FLIP_Y_LANDSCAPE 0
#endif

static const uint32_t CAPTURE_SAMPLE_RATE = 16000;
static const uint16_t CAPTURE_SECONDS = 4;
static const size_t CAPTURE_SAMPLES = CAPTURE_SAMPLE_RATE * CAPTURE_SECONDS;
static const float CAPTURE_MIN_RMS = 0.010f;
static const float CAPTURE_MIN_PEAK = 0.030f;

static const uint16_t STT_CONNECT_TIMEOUT_MS = 7000;
static const uint16_t STT_IO_TIMEOUT_MS = 14000;
static const uint8_t STT_MAX_RETRIES = ASSISTANT_STT_MAX_RETRIES;
static const uint16_t TTS_STREAM_READ_TIMEOUT_MS = 120;
static const uint16_t TTS_STREAM_IDLE_EOF_MS = 700;
static const size_t TTS_RAW_HTTP_MAX_WAV_BYTES = 512 * 1024;
static const uint32_t SD_TRANSCRIBE_POLL_MS = 1200;
static const uint32_t SD_TRANSCRIBE_RETRY_MAX_MS = 60000;
static const uint32_t STAGE_TIMEOUT_LISTENING_MS = 30000;
static const uint32_t STAGE_TIMEOUT_TRANSCRIBING_MS = ASSISTANT_STAGE_TIMEOUT_TRANSCRIBING_MS;
static const uint32_t STAGE_TIMEOUT_THINKING_MS = 25000;
#ifndef ASSISTANT_STAGE_TIMEOUT_SPEAKING_MS
#define ASSISTANT_STAGE_TIMEOUT_SPEAKING_MS 28000
#endif
static const uint32_t STAGE_TIMEOUT_SPEAKING_MS = ASSISTANT_STAGE_TIMEOUT_SPEAKING_MS;
static const uint16_t AUDIO_RECOVERY_SETTLE_MS = 20;

static const uint32_t WIFI_POLL_INTERVAL_MS = 700;
static const uint32_t WIFI_RETRY_BASE_MS = 2000;
static const uint32_t WIFI_RETRY_MAX_MS = 60000;
static const uint32_t WIFI_CONNECT_TIMEOUT_MS = 12000;
static const uint8_t WIFI_AUTH_WARN_STREAK = 3;
#ifndef ASSISTANT_LOCAL_WAKE_COOLDOWN_MS
#define ASSISTANT_LOCAL_WAKE_COOLDOWN_MS 1800
#endif
static const uint32_t LOCAL_WAKE_COOLDOWN_MS = ASSISTANT_LOCAL_WAKE_COOLDOWN_MS;
static const uint32_t HANDSFREE_VAD_POLL_INTERVAL_MS = 120;
#ifndef ASSISTANT_HANDSFREE_VAD_COOLDOWN_MS
#define ASSISTANT_HANDSFREE_VAD_COOLDOWN_MS 2600
#endif
static const uint32_t HANDSFREE_VAD_COOLDOWN_MS = ASSISTANT_HANDSFREE_VAD_COOLDOWN_MS;
static const uint32_t RUNTIME_HEALTH_POLL_MS = 1000;
static const uint32_t WATCHDOG_STRIKE_WINDOW_MS = 8UL * 60UL * 1000UL;
static const uint16_t UI_STATUS_BAR_HEIGHT = 34;
static const uint16_t UI_NAV_BAR_HEIGHT = 40;
static const uint16_t UI_CONTENT_HEIGHT = SCREEN_HEIGHT - UI_STATUS_BAR_HEIGHT - UI_NAV_BAR_HEIGHT;
static const uint16_t UI_WIFI_KEYBOARD_HEIGHT = 132;
static const uint8_t UI_WIFI_SCAN_RESULT_MAX = 3;
static const uint8_t UI_NAV_HISTORY_MAX = 16;
static const uint16_t UI_TAB_INDEX_LAUNCHER = 0;
static const uint16_t UI_TAB_INDEX_TODO = 1;
static const uint16_t UI_TAB_INDEX_CALENDAR = 2;
static const uint16_t UI_TAB_INDEX_NOTES = 3;
static const uint16_t UI_TAB_INDEX_CONFIG = 4;
static const uint16_t UI_TAB_INDEX_ASSISTANT = 5;
static const uint16_t UI_TAB_INDEX_CONTROLS = 6;
static const uint16_t UI_TAB_INDEX_DIAGNOSTICS = 7;
static const uint16_t UI_TAB_INDEX_LOGS = 8;
static const uint16_t UI_TAB_INDEX_RECORDER = 9;
static const uint16_t UI_TAB_COUNT = 10;
static const size_t NOTES_MAX_CHARS = 1600;

#if ASSISTANT_HAS_LOCAL_SR
#include <esp32-hal-sr.h>
enum : int {
  SR_CMD_WAKE_BOB = 1,
  SR_CMD_CANCEL = 2,
  SR_CMD_REPEAT = 3,
  SR_CMD_STATUS = 4,
};
static const sr_cmd_t kLocalWakeCommands[] = {
    {SR_CMD_WAKE_BOB, "mister bob", "MgSTk BnB"},
    {SR_CMD_WAKE_BOB, "mr bob", "MgSTk BnB"},
    {SR_CMD_WAKE_BOB, "hey bob", "hd BnB"},
};
static const sr_mode_t LOCAL_WAKE_SR_MODE = SR_MODE_COMMAND;
#endif

enum class CaptureRequestSource : uint8_t {
  Unknown = 0,
  Boot = 1,
  Vad = 2,
  Wake = 3,
};

static TFT_eSPI tft = TFT_eSPI(SCREEN_WIDTH, SCREEN_HEIGHT);
static lv_disp_draw_buf_t lvDrawBuf;
static lv_color_t* lvDrawPixels = nullptr;
static uint32_t lvFlushCount = 0;
static Ft6336Touch touch;
static bool touchReady = false;
static bool uiReady = false;
static lv_obj_t* uiTabview = nullptr;
static lv_obj_t* uiStatusBar = nullptr;
static lv_obj_t* uiBottomNavBar = nullptr;
static lv_obj_t* uiLabelStatusTime = nullptr;
static lv_obj_t* uiLabelStatusBattery = nullptr;
static lv_obj_t* uiLabelStatusWifi = nullptr;
static lv_obj_t* uiLabelStatusSync = nullptr;
static lv_obj_t* uiLabelStatusVoice = nullptr;
static lv_obj_t* uiBtnNavHome = nullptr;
static lv_obj_t* uiBtnNavBack = nullptr;
static lv_obj_t* uiLauncherMainGrid = nullptr;
static lv_obj_t* uiLabelLauncherState = nullptr;
static lv_obj_t* uiLabelLauncherWifi = nullptr;
static lv_obj_t* uiLabelLauncherHint = nullptr;
static lv_obj_t* uiBtnLauncherTalk = nullptr;
static lv_obj_t* uiLabelLauncherTalk = nullptr;
static lv_obj_t* uiLabelTodoStatus = nullptr;
static lv_obj_t* uiLabelTodoItems = nullptr;
static lv_obj_t* uiLabelCalendarStatus = nullptr;
static lv_obj_t* uiLabelCalendarItems = nullptr;
static lv_obj_t* uiLabelNotesStatus = nullptr;
static lv_obj_t* uiLabelNotesItems = nullptr;
static lv_obj_t* uiNotesPanel = nullptr;
static lv_obj_t* uiTaNotesEditor = nullptr;
static lv_obj_t* uiKbNotesEditor = nullptr;
static lv_obj_t* uiBtnNotesNew = nullptr;
static lv_obj_t* uiBtnNotesSave = nullptr;
static lv_obj_t* uiBtnNotesKeyboard = nullptr;
static lv_obj_t* uiBtnNotesClear = nullptr;
static lv_obj_t* uiLabelAssistantState = nullptr;
static lv_obj_t* uiLabelAssistantDetail = nullptr;
static lv_obj_t* uiLabelAssistantWifi = nullptr;
static lv_obj_t* uiLabelAssistantMic = nullptr;
static lv_obj_t* uiLabelAssistantHint = nullptr;
static lv_obj_t* uiLabelAssistantYou = nullptr;
static lv_obj_t* uiLabelAssistantReply = nullptr;
static lv_obj_t* uiLabelControlsStatus = nullptr;
static lv_obj_t* uiBtnControlCapture = nullptr;
static lv_obj_t* uiLabelControlCapture = nullptr;
static lv_obj_t* uiBtnControlRepeat = nullptr;
static lv_obj_t* uiBtnControlWifi = nullptr;
static lv_obj_t* uiBtnControlRecover = nullptr;
static lv_obj_t* uiBtnConfigRecordSd = nullptr;
static lv_obj_t* uiLabelConfigRecordSd = nullptr;
static lv_obj_t* uiConfigWifiOverlay = nullptr;
static lv_obj_t* uiLabelConfigWifiStatus = nullptr;
static lv_obj_t* uiTaConfigWifiSsid = nullptr;
static lv_obj_t* uiTaConfigWifiPassword = nullptr;
static lv_obj_t* uiKbConfigWifi = nullptr;
static lv_obj_t* uiBtnConfigWifiScan = nullptr;
static lv_obj_t* uiPanelConfigWifiApList = nullptr;
static lv_obj_t* uiBtnConfigWifiApList[UI_WIFI_SCAN_RESULT_MAX] = {nullptr};
static lv_obj_t* uiLabelConfigWifiApList[UI_WIFI_SCAN_RESULT_MAX] = {nullptr};
static lv_obj_t* uiBtnRecorderToggle = nullptr;
static lv_obj_t* uiLabelRecorderToggle = nullptr;
static lv_obj_t* uiLabelRecorderStatus = nullptr;
static lv_obj_t* uiLabelRecorderSelected = nullptr;
static lv_obj_t* uiLabelRecorderList = nullptr;
static lv_obj_t* uiBtnRecorderPrev = nullptr;
static lv_obj_t* uiBtnRecorderNext = nullptr;
static lv_obj_t* uiBtnRecorderRefresh = nullptr;
static lv_obj_t* uiBtnRecorderTranscribe = nullptr;
static lv_obj_t* uiLabelDiagnosticsRun = nullptr;
static lv_obj_t* uiLabelDiagnosticsStageA = nullptr;
static lv_obj_t* uiLabelDiagnosticsStageB = nullptr;
static lv_obj_t* uiLabelDiagnosticsMic = nullptr;
static lv_obj_t* uiLabelDiagnosticsRuntime = nullptr;
static lv_obj_t* uiBtnDiagnosticsTouchMap = nullptr;
static lv_obj_t* uiLabelDiagnosticsTouchMap = nullptr;
static lv_obj_t* uiTaTranscript = nullptr;
static lv_obj_t* uiTaReply = nullptr;
static bool uiActionCapture = false;
static bool uiActionRepeat = false;
static bool uiActionWifiRetry = false;
static bool uiActionRecoverAudio = false;
static bool uiActionRefreshTodo = false;
static bool uiActionRefreshCalendar = false;
static bool uiActionNotesAddTranscript = false;
static bool uiActionNotesAddReply = false;
static bool uiActionNotesClear = false;
static bool uiActionNotesNew = false;
static bool uiActionNotesSave = false;
static bool uiActionNotesToggleKeyboard = false;
static bool uiActionNotesVoiceCapture = false;
static bool uiActionRecordToSd = false;
static bool uiActionRecorderToggle = false;
static bool uiActionRecorderPrevFile = false;
static bool uiActionRecorderNextFile = false;
static bool uiActionRecorderRefresh = false;
static bool uiActionRecorderTranscribe = false;
static bool uiActionTouchCycleMap = false;
static bool uiActionConfigWifiOpen = false;
static bool uiActionConfigWifiClose = false;
static bool uiActionConfigWifiSave = false;
static bool uiActionConfigWifiConnect = false;
static bool uiActionConfigWifiForget = false;
static bool uiActionConfigWifiScan = false;
static int8_t uiActionConfigWifiSelectAp = -1;
static bool uiConfigWifiVisible = false;
static bool uiConfigWifiKeyboardVisible = false;
static uint16_t uiCurrentTabIndex = UI_TAB_INDEX_LAUNCHER;
static uint16_t uiNavHistory[UI_NAV_HISTORY_MAX] = {0};
static uint8_t uiNavHistoryDepth = 0;
static bool uiSyncTodoInProgress = false;
static bool uiSyncCalendarInProgress = false;
static uint32_t uiLastSyncCompletedAtMs = 0;
static uint32_t uiBatteryLastSampleAtMs = 0;
static bool uiBatteryValid = false;
static uint16_t uiBatteryPercent = 0;
static float uiBatteryVoltage = 0.0f;
static Es8311Codec codec;
static I2SMicCapture micCapture;

static AssistantState state = AssistantState::Booting;
static String stateDetail = "Starting";

static bool audioReady = false;
static bool sdReady = false;
static bool captureRequested = false;
static volatile bool cycleCancelRequested = false;
static CaptureRequestSource captureSource = CaptureRequestSource::Unknown;
static bool handsFreeEnabled = false;
static bool localWakeEnabled = false;
static bool localWakeReady = false;
static bool localWakePaused = false;
static uint32_t localWakeNextStartAtMs = 0;
static volatile bool localWakeStartInProgress = false;
static volatile bool localWakeStopRequested = false;
static volatile bool localWakeTriggerPending = false;
static volatile uint32_t localWakeTriggerAtMs = 0;
static volatile int localWakeCommandId = -1;
static volatile int localWakePhraseId = -1;
static volatile float localWakeTriggerRms = 0.0f;
static volatile float localWakeTriggerPeak = 0.0f;
static uint8_t handsFreeVadActiveFrames = 0;
static uint32_t handsFreeCooldownUntilMs = 0;
static uint32_t handsFreeVadLastPollMs = 0;
static uint32_t handsFreeArmAtMs = 0;
static float handsFreeNoiseRms = 0.0f;
static CaptureMetrics handsFreeLastLevel;
static uint32_t handsFreeLastLevelMs = 0;
static volatile float localWakeLiveRms = 0.0f;
static volatile float localWakeLivePeak = 0.0f;
static volatile uint32_t localWakeLiveUpdatedMs = 0;
static volatile uint32_t localWakeFillOkCount = 0;
static volatile uint32_t localWakeFillFailCount = 0;
static uint32_t localWakeHealthLastPollMs = 0;
static uint32_t localWakeLastOkObserved = 0;
static uint32_t localWakeLastOkAdvanceMs = 0;
static uint32_t localWakeLastRearmMs = 0;
static uint8_t localWakeLowRawPeakStreak = 0;
static uint32_t localWakeLastMicRecoverMs = 0;
static float localWakeNoiseFloorRms = 0.0f;
static float localWakeNoiseFloorPeak = 0.0f;
static uint8_t localWakeSuppressBurstCount = 0;
static uint32_t localWakeSuppressLastAtMs = 0;

static bool bootPressed = false;
static uint32_t bootLastTriggerMs = 0;
static uint32_t bootPressedAtMs = 0;
static bool bootLongPressHandled = false;

static String configuredSsid;
static String configuredPassword;
static String reconnectSsid;
static String reconnectPassword;
static uint8_t wifiLastDisconnectReason = 0;
static uint32_t wifiLastDisconnectAtMs = 0;
static uint32_t wifiLastScanAtMs = 0;
static uint8_t wifiAuthFailureStreak = 0;
static uint8_t wifiConnectTargetRotate = 0;
static bool wifiProfileFromPrefs = false;
static bool wifiFallbackToSecretsAttempted = false;
static String uiWifiScanSsid[UI_WIFI_SCAN_RESULT_MAX];
static int32_t uiWifiScanRssi[UI_WIFI_SCAN_RESULT_MAX] = {0};
static bool uiWifiScanSecure[UI_WIFI_SCAN_RESULT_MAX] = {false};
static uint8_t uiWifiScanCount = 0;

static bool wifiReconnectPending = false;
static uint8_t wifiReconnectFailures = 0;
static uint32_t wifiNextRetryAtMs = 0;
static uint32_t wifiLastPollMs = 0;
static wl_status_t wifiLastStatus = WL_IDLE_STATUS;
static bool haAuthValidated = false;
static uint32_t haAuthValidatedAtMs = 0;
static uint32_t sdCaptureIndex = 0;
static String lastSdCapturePath;
static String pendingSdTranscribePath;
static uint8_t sdTranscribeFailCount = 0;
static uint32_t sdTranscribeNextAttemptAtMs = 0;
static uint32_t sdTranscribeLastPollMs = 0;

static const uint8_t SD_RECORDER_FILE_MAX = 24;
static const uint8_t SD_RECORDER_PATH_MAX = 52;
static char sdRecorderFiles[SD_RECORDER_FILE_MAX][SD_RECORDER_PATH_MAX] = {{0}};
static uint8_t sdRecorderFileCount = 0;
static int16_t sdRecorderSelected = -1;
static bool sdRecorderListDirty = true;
static bool sdRecorderActive = false;
static bool sdRecorderStopRequested = false;
static bool sdRecorderWakeWasPaused = false;
static File sdRecorderFile;
static String sdRecorderPath;
static uint32_t sdRecorderDataBytes = 0;
static uint32_t sdRecorderStartedAtMs = 0;
static uint32_t sdRecorderLastUiAtMs = 0;

static String lastTranscript;
static String lastReply;
static String todoListText = "Set HA_TODO_ENTITY_ID in secrets.h";
static String calendarText = "Set HA_CALENDAR_ENTITY_ID in secrets.h";
static String notesText;
static String notesActivePath;
static uint32_t notesFileIndex = 0;
static bool notesKeyboardVisible = false;
static bool notesManualLandscapeMode = false;
static bool notesVoiceCaptureAppendPending = false;
static bool touchSwapXY = (ASSISTANT_TOUCH_SWAP_XY != 0);
static bool touchFlipX = (ASSISTANT_TOUCH_FLIP_X != 0);
static bool touchFlipYPortrait = (ASSISTANT_TOUCH_FLIP_Y_PORTRAIT != 0);
static bool touchFlipYLandscape = (ASSISTANT_TOUCH_FLIP_Y_LANDSCAPE != 0);

static bool uiDirty = true;
static uint32_t lastUiDrawMs = 0;
static uint32_t lvTickLastMs = 0;
static uint32_t touchDebugLastLogMs = 0;
static uint16_t touchDebugLastX = 0xFFFF;
static uint16_t touchDebugLastY = 0xFFFF;
static uint32_t touchDebugPressCount = 0;
static uint32_t touchDebugReadCalls = 0;
static uint32_t touchDebugLastStatsMs = 0;
static uint16_t touchRawMinX = 0xFFFF;
static uint16_t touchRawMinY = 0xFFFF;
static uint16_t touchRawMaxX = 0;
static uint16_t touchRawMaxY = 0;
static uint16_t touchRawSamples = 0;
static bool touchAutoAxisChecked = false;

static int16_t* captureBuffer = nullptr;
static size_t captureBufferCapacity = 0;
static bool captureBufferInPsram = false;
static size_t lastCaptureSamples = 0;
static uint32_t lastCaptureMs = 0;
static float lastCaptureRms = 0.0f;
static float lastCapturePeak = 0.0f;
static String haConversationId;
static uint32_t stateEnteredAtMs = 0;
static uint32_t lastHealthPollMs = 0;
static uint32_t watchdogWindowStartMs = 0;
static uint8_t watchdogStrikeCount = 0;
static uint8_t lowHeapConsecutive = 0;
static float listeningFrameRms = 0.0f;
static float listeningFramePeak = 0.0f;
static uint32_t listeningCapturedMs = 0;
static uint32_t lastWakeStatsLogMs = 0;
static bool listeningSpeechStarted = false;
static uint32_t listeningUiLastRefreshMs = 0;
static uint32_t successfulCycleCount = 0;
static uint32_t errorStateCount = 0;
static uint32_t lastCycleTotalMs = 0;
static uint32_t lastCycleListeningMs = 0;
static uint32_t lastCycleSttMs = 0;
static uint32_t lastCycleThinkingMs = 0;
static uint32_t lastCycleTtsUrlMs = 0;
static uint32_t lastCyclePlaybackMs = 0;
static String lastCycleResult = "(none)";

String clipText(const String& text, size_t maxLen) {
  if (text.length() <= maxLen) {
    return text;
  }
  if (maxLen < 4) {
    return text.substring(0, maxLen);
  }
  return text.substring(0, maxLen - 3) + "...";
}

String tailText(const String& text, size_t maxLen) {
  if (text.length() <= maxLen) {
    return text;
  }
  if (maxLen < 4) {
    return text.substring(text.length() - maxLen);
  }
  return "..." + text.substring(text.length() - (maxLen - 3));
}

void logMemoryStats(const char* phase) {
  const size_t internalFree = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
  const size_t internalLargest = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
  Serial.println(
      String("[MEM] ") + phase +
      " | int_free=" + internalFree +
      " int_largest=" + internalLargest);

  if (psramFound()) {
    const size_t psramTotal = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
    const size_t psramFree = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    const size_t psramLargest = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);
    Serial.println(
        String("[MEM] ") + phase +
        " | psram_free=" + psramFree +
        " psram_largest=" + psramLargest +
        " psram_total=" + psramTotal);
  }
}

String trimmedConfig(const char* value) {
  String out(value ? value : "");
  out.trim();
  return out;
}

String normalizedAccessTokenValue() {
  String token = trimmedConfig(HA_ACCESS_TOKEN);
  if (token.length() >= 7) {
    String prefix = token.substring(0, 7);
    prefix.toLowerCase();
    if (prefix == "bearer ") {
      token.remove(0, 7);
    }
  }
  token.trim();
  return token;
}

String authHeaderValue() {
  const String token = normalizedAccessTokenValue();
  if (token.length() == 0) {
    return "";
  }
  return String("Bearer ") + token;
}

void invalidateHaAuthProbeCache() {
  haAuthValidated = false;
  haAuthValidatedAtMs = 0;
}

const char* stateName(AssistantState s) {
  switch (s) {
    case AssistantState::Booting:
      return "Booting";
    case AssistantState::ConnectingWiFi:
      return "Connecting Wi-Fi";
    case AssistantState::Idle:
      return "Idle";
    case AssistantState::Listening:
      return "Listening";
    case AssistantState::Transcribing:
      return "Transcribing";
    case AssistantState::Thinking:
      return "Thinking";
    case AssistantState::Speaking:
      return "Speaking";
    case AssistantState::Error:
      return "Error";
  }
  return "Unknown";
}

String formatMsCompact(uint32_t ms) {
  if (ms == 0) {
    return "-";
  }
  if (ms >= 10000) {
    return String(ms / 1000) + "s";
  }
  return String(ms / 1000.0f, 1) + "s";
}

void updateLiveMicStatsFromPcm16(const int16_t* samples, size_t sampleCount) {
  if (!samples || sampleCount == 0) {
    return;
  }

  uint32_t peak = 0;
  double sumSq = 0.0;
  for (size_t i = 0; i < sampleCount; ++i) {
    const int32_t v = static_cast<int32_t>(samples[i]);
    const uint32_t absV = static_cast<uint32_t>(v < 0 ? -v : v);
    if (absV > peak) {
      peak = absV;
    }
    sumSq += static_cast<double>(v) * static_cast<double>(v);
  }

  localWakeLiveRms = static_cast<float>(sqrt(sumSq / static_cast<double>(sampleCount)) / 32768.0);
  localWakeLivePeak = static_cast<float>(peak) / 32768.0f;
  localWakeLiveUpdatedMs = millis();
}

bool isSpeechyFrame(
    const int16_t* samples,
    size_t start,
    size_t end,
    float rmsThreshold,
    float peakThreshold) {
  if (!samples || end <= start) {
    return false;
  }
  double sumSq = 0.0;
  uint32_t peak = 0;
  const size_t count = end - start;
  for (size_t i = start; i < end; ++i) {
    const int32_t s = static_cast<int32_t>(samples[i]);
    const uint32_t absS = static_cast<uint32_t>(s < 0 ? -s : s);
    if (absS > peak) {
      peak = absS;
    }
    sumSq += static_cast<double>(s) * static_cast<double>(s);
  }

  const float rmsNorm =
      static_cast<float>(sqrt(sumSq / static_cast<double>(count)) / 32768.0);
  const float peakNorm = static_cast<float>(peak) / 32768.0f;
  return rmsNorm >= rmsThreshold || peakNorm >= peakThreshold;
}

size_t trimTrailingSilenceForStt(const int16_t* samples, size_t sampleCount) {
  if (!samples || sampleCount == 0) {
    return sampleCount;
  }

  size_t frameSamples =
      (static_cast<size_t>(CAPTURE_SAMPLE_RATE) * ASSISTANT_STT_TRIM_FRAME_MS) /
      1000;
  if (frameSamples < 80) {
    frameSamples = 80;
  }
  if (sampleCount < frameSamples * 2) {
    return sampleCount;
  }

  float rmsThreshold = ASSISTANT_STT_TRIM_MIN_RMS;
  const float adaptive = handsFreeNoiseRms * ASSISTANT_STT_TRIM_NOISE_MULTIPLIER;
  if (adaptive > rmsThreshold) {
    rmsThreshold = adaptive;
  }
  if (rmsThreshold < 0.0035f) {
    rmsThreshold = 0.0035f;
  }
  const float peakThreshold = rmsThreshold * 3.0f;

  size_t lastSpeechEnd = sampleCount;
  bool foundSpeech = false;
  size_t frameEnd = sampleCount;
  while (frameEnd >= frameSamples) {
    const size_t frameStart = frameEnd - frameSamples;
    if (isSpeechyFrame(samples, frameStart, frameEnd, rmsThreshold, peakThreshold)) {
      lastSpeechEnd = frameEnd;
      foundSpeech = true;
      break;
    }
    if (frameStart == 0) {
      break;
    }
    frameEnd = frameStart;
  }

  if (!foundSpeech || lastSpeechEnd >= sampleCount) {
    return sampleCount;
  }

  size_t trailingPadSamples =
      (static_cast<size_t>(CAPTURE_SAMPLE_RATE) *
       ASSISTANT_STT_TRIM_TRAILING_SILENCE_MS) /
      1000;
  if (trailingPadSamples < frameSamples) {
    trailingPadSamples = frameSamples;
  }

  size_t trimmedCount = lastSpeechEnd + trailingPadSamples;
  if (trimmedCount > sampleCount) {
    trimmedCount = sampleCount;
  }
  const size_t minimumUploadSamples = CAPTURE_SAMPLE_RATE / 2;
  if (trimmedCount < minimumUploadSamples) {
    trimmedCount = minimumUploadSamples;
  }
  return trimmedCount;
}

void writeWavHeader(uint8_t* header, size_t dataBytes, uint32_t sampleRate);

void uiUpdateStatus(uint32_t nowMs);
bool stateBusy();
bool homeAssistantStt(const int16_t* samples, size_t sampleCount, String& outText, String& outError);
void refreshSdRecorderFileList(bool preserveSelection);
void uiSetRecorderStatus(const String& text);
void uiShowNotesKeyboard(bool show);
void uiBeginNewNoteDraft(bool showKeyboard);
void appendNoteEntry(const char* source, const String& text);
void uiShowConfigWifiSubmenu(bool show);
void uiSetConfigWifiStatus(const String& text);
void uiRenderConfigWifiApList();
void uiSetConfigWifiKeyboardVisible(bool show, lv_obj_t* target);
void registerWifiEventDebugHandlers();
void maybeLogWifiScan(const String& targetSsid, bool force);
bool pauseLocalWakeEngine();
void resumeLocalWakeEngine();
bool isWifiAuthFailureReason(uint8_t reasonCode);
String formatMacAddress(const uint8_t* macAddr, size_t macLen);
bool selectWifiConnectTarget(const String& targetSsid, uint8_t* outBssid, int32_t& outChannel, int32_t& outRssi);
bool isSsidVisibleNow(const String& targetSsid);

void drawScreen(bool force) {
  const uint32_t nowMs = millis();
  uint32_t minRefreshMs = state == AssistantState::Listening ? 95 : 340;
  if (uiCurrentTabIndex == UI_TAB_INDEX_DIAGNOSTICS) {
    minRefreshMs = 260;
  }

  if (uiReady) {
#if !LV_TICK_CUSTOM
    if (lvTickLastMs == 0) {
      lvTickLastMs = nowMs;
    } else {
      const uint32_t elapsed = nowMs - lvTickLastMs;
      if (elapsed > 0) {
        lv_tick_inc(elapsed);
        lvTickLastMs = nowMs;
      }
    }
#endif
    if (force || uiDirty || (nowMs - lastUiDrawMs) >= minRefreshMs) {
      uiUpdateStatus(nowMs);
      uiDirty = false;
      lastUiDrawMs = nowMs;
    }
    lv_timer_handler();
    return;
  }

  if (!force && !uiDirty && (nowMs - lastUiDrawMs) < 450) {
    return;
  }
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextDatum(TL_DATUM);
  tft.drawString("UI offline", 8, 8, 2);
  tft.drawString(String("State: ") + stateName(state), 8, 30, 2);
  tft.drawString(clipText(stateDetail, 40), 8, 52, 2);
  uiDirty = false;
  lastUiDrawMs = nowMs;
}

lv_color_t uiStateColor(AssistantState s) {
  switch (s) {
    case AssistantState::Booting:
      return lv_color_hex(0x93C5FD);
    case AssistantState::ConnectingWiFi:
      return lv_color_hex(0x60A5FA);
    case AssistantState::Idle:
      return lv_color_hex(0x34D399);
    case AssistantState::Listening:
      return lv_color_hex(0xF59E0B);
    case AssistantState::Transcribing:
      return lv_color_hex(0xFBBF24);
    case AssistantState::Thinking:
      return lv_color_hex(0xC4B5FD);
    case AssistantState::Speaking:
      return lv_color_hex(0x2DD4BF);
    case AssistantState::Error:
      return lv_color_hex(0xF87171);
  }
  return lv_color_hex(0xE5E7EB);
}

const char* uiStateHint(AssistantState s) {
  switch (s) {
    case AssistantState::Booting:
      return "Starting up display, audio, and network";
    case AssistantState::ConnectingWiFi:
      return "Connecting to Wi-Fi";
    case AssistantState::Idle:
      return "Tap Talk, or press BOOT to speak";
    case AssistantState::Listening:
      return "Listening now. Tap Stop to cancel";
    case AssistantState::Transcribing:
      return "Turning speech into text";
    case AssistantState::Thinking:
      return "Thinking about your request";
    case AssistantState::Speaking:
      return "Speaking. Tap Stop to cancel";
    case AssistantState::Error:
      return "Check connection or audio, then try Talk again";
  }
  return "";
}

TouchPoint mapTouchToRotation0(const TouchPoint& raw) {
  int portraitX = raw.x;
  int portraitY = raw.y;

  if (touchSwapXY) {
    const int tmp = portraitX;
    portraitX = portraitY;
    portraitY = tmp;
  }

  if (touchFlipX) {
    portraitX = static_cast<int>(SCREEN_WIDTH) - 1 - portraitX;
  }

  // Keep touch-axis polarity consistent between portrait and notes-landscape.
  // A separate landscape Y flip on this panel tends to invert keyboard mode.
  const bool flipY = touchFlipYPortrait;
  if (flipY) {
    portraitY = static_cast<int>(SCREEN_HEIGHT) - 1 - portraitY;
  }

  if (portraitX < 0) {
    portraitX = 0;
  }
  if (portraitX >= SCREEN_WIDTH) {
    portraitX = SCREEN_WIDTH - 1;
  }
  if (portraitY < 0) {
    portraitY = 0;
  }
  if (portraitY >= SCREEN_HEIGHT) {
    portraitY = SCREEN_HEIGHT - 1;
  }

  int mappedX = portraitX;
  int mappedY = portraitY;
  lv_disp_t* disp = lv_disp_get_default();
  lv_disp_rot_t dispRot = LV_DISP_ROT_NONE;
  if (disp) {
    dispRot = lv_disp_get_rotation(disp);
  }
  switch (dispRot) {
    case LV_DISP_ROT_90:
      mappedX = portraitY;
      mappedY = static_cast<int>(SCREEN_WIDTH) - 1 - portraitX;
      break;
    case LV_DISP_ROT_180:
      mappedX = static_cast<int>(SCREEN_WIDTH) - 1 - portraitX;
      mappedY = static_cast<int>(SCREEN_HEIGHT) - 1 - portraitY;
      break;
    case LV_DISP_ROT_270:
      mappedX = static_cast<int>(SCREEN_HEIGHT) - 1 - portraitY;
      mappedY = portraitX;
      break;
    case LV_DISP_ROT_NONE:
    default:
      break;
  }

  int maxX = static_cast<int>(SCREEN_WIDTH) - 1;
  int maxY = static_cast<int>(SCREEN_HEIGHT) - 1;
  if (disp) {
    const lv_coord_t dispW = lv_disp_get_hor_res(disp);
    const lv_coord_t dispH = lv_disp_get_ver_res(disp);
    if (dispW > 0) {
      maxX = static_cast<int>(dispW) - 1;
    }
    if (dispH > 0) {
      maxY = static_cast<int>(dispH) - 1;
    }
  }

  if (mappedX < 0) {
    mappedX = 0;
  }
  if (mappedX > maxX) {
    mappedX = maxX;
  }
  if (mappedY < 0) {
    mappedY = 0;
  }
  if (mappedY > maxY) {
    mappedY = maxY;
  }
  return {
      static_cast<uint16_t>(mappedX),
      static_cast<uint16_t>(mappedY),
  };
}

uint8_t touchMapProfile() {
  return touchSwapXY ? 1 : 0;
}

void applyTouchMapProfile(uint8_t profile) {
  touchSwapXY = (profile & 0x01) != 0;
  // Keep flips fixed; only auto-calibrate axis swap.
  touchFlipX = false;
  touchFlipYPortrait = false;
  touchFlipYLandscape = false;
}

uint8_t cycleTouchMapProfile() {
  touchSwapXY = !touchSwapXY;
  touchFlipX = false;
  touchFlipYPortrait = false;
  touchFlipYLandscape = false;
  saveTouchConfig();
  return touchMapProfile();
}

String touchMapProfileText() {
  String text = String("Touch Map ") + String(touchMapProfile() + 1) + "/2";
  text += touchSwapXY ? " (swap)" : " (normal)";
  return text;
}

void lvglFlushCb(lv_disp_drv_t* disp, const lv_area_t* area, lv_color_t* color_p) {
  const uint16_t w = static_cast<uint16_t>(area->x2 - area->x1 + 1);
  const uint16_t h = static_cast<uint16_t>(area->y2 - area->y1 + 1);
  ++lvFlushCount;
  if (lvFlushCount == 1) {
    Serial.println("[UI] first LVGL flush");
  }

  tft.startWrite();
  tft.setAddrWindow(area->x1, area->y1, w, h);
  tft.pushColors(reinterpret_cast<uint16_t*>(&color_p->full), static_cast<uint32_t>(w) * h, true);
  tft.endWrite();

  lv_disp_flush_ready(disp);
}

void lvglTouchReadCb(lv_indev_drv_t* drv, lv_indev_data_t* data) {
  (void)drv;
#if ASSISTANT_PHYSICAL_INPUT_ENABLED == 0
  data->state = LV_INDEV_STATE_REL;
  return;
#endif
  touchDebugReadCalls++;
  if (!touchReady) {
    data->state = LV_INDEV_STATE_REL;
    return;
  }

  TouchPoint raw{};
  if (!touch.readPoint(raw)) {
    data->state = LV_INDEV_STATE_REL;
    return;
  }

  if (raw.x < touchRawMinX) {
    touchRawMinX = raw.x;
  }
  if (raw.y < touchRawMinY) {
    touchRawMinY = raw.y;
  }
  if (raw.x > touchRawMaxX) {
    touchRawMaxX = raw.x;
  }
  if (raw.y > touchRawMaxY) {
    touchRawMaxY = raw.y;
  }
  if (touchRawSamples < 0xFFFF) {
    touchRawSamples++;
  }

  if (!touchAutoAxisChecked && touchRawSamples >= 18) {
    const uint16_t widthGuard = static_cast<uint16_t>(SCREEN_WIDTH + 8);
    const bool rawXLooksWide = touchRawMaxX > widthGuard;
    const bool rawYLooksWide = touchRawMaxY > widthGuard;
    const uint16_t rawRangeX = touchRawMaxX >= touchRawMinX ? (touchRawMaxX - touchRawMinX) : 0;
    const uint16_t rawRangeY = touchRawMaxY >= touchRawMinY ? (touchRawMaxY - touchRawMinY) : 0;
    const bool rangeSuggestsSwapOn = rawRangeX > static_cast<uint16_t>(rawRangeY + 28);
    const bool rangeSuggestsSwapOff = rawRangeY > static_cast<uint16_t>(rawRangeX + 28);
    const bool shouldEnableSwap =
        !touchSwapXY &&
        ((rawXLooksWide && !rawYLooksWide) || rangeSuggestsSwapOn);
    const bool shouldDisableSwap =
        touchSwapXY &&
        ((rawYLooksWide && !rawXLooksWide) || rangeSuggestsSwapOff);
    if (shouldEnableSwap) {
      touchSwapXY = true;
      saveTouchConfig();
      Serial.println(
          String("[TOUCH] auto-axis swap enabled rawX[") + touchRawMinX + "," + touchRawMaxX +
          "] rawY[" + touchRawMinY + "," + touchRawMaxY + "]");
    } else if (shouldDisableSwap) {
      touchSwapXY = false;
      saveTouchConfig();
      Serial.println(
          String("[TOUCH] auto-axis swap disabled rawX[") + touchRawMinX + "," + touchRawMaxX +
          "] rawY[" + touchRawMinY + "," + touchRawMaxY + "]");
    } else {
      Serial.println(
          String("[TOUCH] auto-axis check rawX[") + touchRawMinX + "," + touchRawMaxX +
          "] rawY[" + touchRawMinY + "," + touchRawMaxY +
          "] rangeX=" + rawRangeX +
          " rangeY=" + rawRangeY);
    }
    touchAutoAxisChecked = true;
  }

  const TouchPoint mapped = mapTouchToRotation0(raw);
  data->state = LV_INDEV_STATE_PR;
  data->point.x = mapped.x;
  data->point.y = mapped.y;

  const uint32_t nowMs = millis();
  const int dx = static_cast<int>(mapped.x) - static_cast<int>(touchDebugLastX);
  const int dy = static_cast<int>(mapped.y) - static_cast<int>(touchDebugLastY);
  const bool moved = (dx > 3 || dx < -3 || dy > 3 || dy < -3);
  if ((nowMs - touchDebugLastLogMs) >= 180 || moved) {
    touchDebugLastLogMs = nowMs;
    touchDebugLastX = mapped.x;
    touchDebugLastY = mapped.y;
    touchDebugPressCount++;
    Serial.println(
        String("[TOUCH] raw=") + raw.x + "," + raw.y +
        " map=" + mapped.x + "," + mapped.y +
        " p=" + (touchMapProfile() + 1) +
        " count=" + touchDebugPressCount);
  }
}

void uiSetControlsStatus(const String& text) {
  if (uiLabelControlsStatus) {
    lv_label_set_text(uiLabelControlsStatus, clipText(text, 70).c_str());
  }
  uiDirty = true;
}

void uiSetTodoStatus(const String& text) {
  if (uiLabelTodoStatus) {
    lv_label_set_text(uiLabelTodoStatus, clipText(text, 64).c_str());
  }
  uiDirty = true;
}

void uiSetTodoItems(const String& text) {
  todoListText = clipText(text, 820);
  if (uiLabelTodoItems) {
    lv_label_set_text(uiLabelTodoItems, todoListText.c_str());
  }
  uiDirty = true;
}

void uiSetCalendarStatus(const String& text) {
  if (uiLabelCalendarStatus) {
    lv_label_set_text(uiLabelCalendarStatus, clipText(text, 64).c_str());
  }
  uiDirty = true;
}

void uiSetCalendarItems(const String& text) {
  calendarText = clipText(text, 820);
  if (uiLabelCalendarItems) {
    lv_label_set_text(uiLabelCalendarItems, calendarText.c_str());
  }
  uiDirty = true;
}

void uiSetNotesStatus(const String& text) {
  if (uiLabelNotesStatus) {
    lv_label_set_text(uiLabelNotesStatus, clipText(text, 64).c_str());
  }
  uiDirty = true;
}

void uiSetNotesItems(const String& text) {
  if (uiLabelNotesItems) {
    lv_label_set_text(uiLabelNotesItems, clipText(text, 120).c_str());
  }
  uiDirty = true;
}

void uiSetConfigWifiStatus(const String& text) {
  if (uiLabelConfigWifiStatus) {
    lv_label_set_text(uiLabelConfigWifiStatus, clipText(text, 80).c_str());
  }
  uiDirty = true;
}

String uiFormatConfigWifiApLabel(uint8_t index) {
  if (index >= uiWifiScanCount) {
    return "";
  }
  String line = clipText(uiWifiScanSsid[index], 18);
  line += "  ";
  line += String(uiWifiScanRssi[index]);
  line += "dBm ";
  line += uiWifiScanSecure[index] ? "lock" : "open";
  return line;
}

void uiRenderConfigWifiApList() {
  if (!uiBtnConfigWifiScan || !uiPanelConfigWifiApList) {
    return;
  }

  if (uiConfigWifiKeyboardVisible) {
    lv_obj_add_flag(uiBtnConfigWifiScan, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(uiPanelConfigWifiApList, LV_OBJ_FLAG_HIDDEN);
    uiDirty = true;
    return;
  }

  lv_obj_clear_flag(uiBtnConfigWifiScan, LV_OBJ_FLAG_HIDDEN);
  lv_obj_clear_flag(uiPanelConfigWifiApList, LV_OBJ_FLAG_HIDDEN);

  for (uint8_t i = 0; i < UI_WIFI_SCAN_RESULT_MAX; ++i) {
    if (!uiBtnConfigWifiApList[i] || !uiLabelConfigWifiApList[i]) {
      continue;
    }

    if (i < uiWifiScanCount) {
      const String rowText = uiFormatConfigWifiApLabel(i);
      lv_label_set_text(uiLabelConfigWifiApList[i], rowText.c_str());
      lv_obj_clear_state(uiBtnConfigWifiApList[i], LV_STATE_DISABLED);
      lv_obj_clear_flag(uiBtnConfigWifiApList[i], LV_OBJ_FLAG_HIDDEN);
    } else if (i == 0) {
      lv_label_set_text(uiLabelConfigWifiApList[i], "No APs yet. Tap Scan APs.");
      lv_obj_add_state(uiBtnConfigWifiApList[i], LV_STATE_DISABLED);
      lv_obj_clear_flag(uiBtnConfigWifiApList[i], LV_OBJ_FLAG_HIDDEN);
    } else {
      lv_obj_add_flag(uiBtnConfigWifiApList[i], LV_OBJ_FLAG_HIDDEN);
    }
  }
  uiDirty = true;
}

void uiSetConfigWifiKeyboardVisible(bool show, lv_obj_t* target) {
  if (show) {
    if (!target) {
      target = uiTaConfigWifiSsid;
    }
    if (uiKbConfigWifi) {
      lv_keyboard_set_textarea(uiKbConfigWifi, target);
      lv_obj_clear_flag(uiKbConfigWifi, LV_OBJ_FLAG_HIDDEN);
    }
    uiConfigWifiKeyboardVisible = true;
  } else {
    if (uiKbConfigWifi) {
      lv_keyboard_set_textarea(uiKbConfigWifi, nullptr);
      lv_obj_add_flag(uiKbConfigWifi, LV_OBJ_FLAG_HIDDEN);
    }
    uiConfigWifiKeyboardVisible = false;
  }
  uiRenderConfigWifiApList();
  uiDirty = true;
}

void uiShowConfigWifiSubmenu(bool show) {
  if (!uiConfigWifiOverlay) {
    return;
  }
  if (show) {
    if (uiTaConfigWifiSsid) {
      lv_textarea_set_text(uiTaConfigWifiSsid, configuredSsid.c_str());
    }
    if (uiTaConfigWifiPassword) {
      lv_textarea_set_text(uiTaConfigWifiPassword, configuredPassword.c_str());
    }
    if (WiFi.status() == WL_CONNECTED) {
      uiSetConfigWifiStatus(String("Connected: ") + WiFi.SSID());
    } else if (configuredSsid.length() > 0) {
      uiSetConfigWifiStatus(String("Saved: ") + configuredSsid);
    } else {
      uiSetConfigWifiStatus("Scan APs or enter Wi-Fi SSID and password");
    }
    uiSetConfigWifiKeyboardVisible(false, nullptr);
    lv_obj_clear_flag(uiConfigWifiOverlay, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(uiConfigWifiOverlay);
    uiConfigWifiVisible = true;
  } else {
    uiSetConfigWifiKeyboardVisible(false, nullptr);
    lv_obj_add_flag(uiConfigWifiOverlay, LV_OBJ_FLAG_HIDDEN);
    uiConfigWifiVisible = false;
  }
  uiDirty = true;
}

void uiPushNavHistory(uint16_t tabIndex) {
  if (tabIndex >= UI_TAB_COUNT) {
    return;
  }
  if (uiNavHistoryDepth > 0 && uiNavHistory[uiNavHistoryDepth - 1] == tabIndex) {
    return;
  }
  if (uiNavHistoryDepth >= UI_NAV_HISTORY_MAX) {
    memmove(
        uiNavHistory,
        uiNavHistory + 1,
        (UI_NAV_HISTORY_MAX - 1) * sizeof(uiNavHistory[0]));
    uiNavHistoryDepth = UI_NAV_HISTORY_MAX - 1;
  }
  uiNavHistory[uiNavHistoryDepth++] = tabIndex;
}

uint16_t uiPopNavHistory(uint16_t fallbackTab) {
  while (uiNavHistoryDepth > 0) {
    const uint16_t prev = uiNavHistory[--uiNavHistoryDepth];
    if (prev < UI_TAB_COUNT) {
      return prev;
    }
  }
  return fallbackTab;
}

void uiNavigateToTab(uint16_t tabIndex, bool pushHistory, lv_anim_enable_t anim) {
  if (!uiTabview || tabIndex >= UI_TAB_COUNT) {
    return;
  }
#if ASSISTANT_NOTES_SECTION_ENABLED == 0
  if (tabIndex == UI_TAB_INDEX_NOTES) {
    tabIndex = UI_TAB_INDEX_RECORDER;
  }
#endif
  if (uiCurrentTabIndex == UI_TAB_INDEX_NOTES &&
      tabIndex != UI_TAB_INDEX_NOTES &&
      notesKeyboardVisible) {
    uiShowNotesKeyboard(false);
  }
  if (tabIndex == uiCurrentTabIndex) {
    return;
  }
  if (pushHistory) {
    uiPushNavHistory(uiCurrentTabIndex);
  }

  lv_anim_enable_t effectiveAnim = anim;
  if (ASSISTANT_UI_TAB_SWITCH_ANIM == 0 || stateBusy()) {
    effectiveAnim = LV_ANIM_OFF;
  } else {
    const size_t intFree = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    if (intFree < 100 * 1024) {
      effectiveAnim = LV_ANIM_OFF;
    }
  }

  uiCurrentTabIndex = tabIndex;
  lv_tabview_set_act(uiTabview, tabIndex, effectiveAnim);
  uiDirty = true;
}

void uiNavHomeButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_PRESSED) {
    return;
  }
  uiNavigateToTab(UI_TAB_INDEX_LAUNCHER, true, LV_ANIM_ON);
}

void uiNavBackButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_PRESSED) {
    return;
  }
  if (uiConfigWifiVisible) {
    uiShowConfigWifiSubmenu(false);
    return;
  }
  const uint16_t previousTab = uiPopNavHistory(UI_TAB_INDEX_LAUNCHER);
  uiNavigateToTab(previousTab, false, LV_ANIM_ON);
}

void uiOpenLauncherTabEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED && uiTabview) {
    uiNavigateToTab(UI_TAB_INDEX_LAUNCHER, true, LV_ANIM_ON);
  }
}

void uiOpenTodoTabEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED && uiTabview) {
    uiNavigateToTab(UI_TAB_INDEX_TODO, true, LV_ANIM_ON);
    uiActionRefreshTodo = true;
    uiSetTodoStatus("Refreshing...");
  }
}

void uiOpenCalendarTabEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED && uiTabview) {
    uiNavigateToTab(UI_TAB_INDEX_CALENDAR, true, LV_ANIM_ON);
    uiActionRefreshCalendar = true;
    uiSetCalendarStatus("Refreshing...");
  }
}

void uiOpenNotesTabEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED && uiTabview) {
#if ASSISTANT_NOTES_SECTION_ENABLED
    uiNavigateToTab(UI_TAB_INDEX_NOTES, true, LV_ANIM_ON);
#else
    uiNavigateToTab(UI_TAB_INDEX_RECORDER, true, LV_ANIM_ON);
    uiActionRecorderRefresh = true;
    uiSetRecorderStatus("Notes removed; use Transcribe");
#endif
  }
}

void uiOpenConfigTabEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED && uiTabview) {
    uiNavigateToTab(UI_TAB_INDEX_CONFIG, true, LV_ANIM_ON);
  }
}

void uiOpenAssistantTabEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED && uiTabview) {
    uiNavigateToTab(UI_TAB_INDEX_ASSISTANT, true, LV_ANIM_ON);
  }
}

void uiOpenControlsTabEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED && uiTabview) {
    uiNavigateToTab(UI_TAB_INDEX_CONTROLS, true, LV_ANIM_ON);
  }
}

void uiOpenDiagnosticsTabEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED && uiTabview) {
    uiNavigateToTab(UI_TAB_INDEX_DIAGNOSTICS, true, LV_ANIM_ON);
  }
}

void uiOpenLogsTabEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED && uiTabview) {
    uiNavigateToTab(UI_TAB_INDEX_LOGS, true, LV_ANIM_ON);
  }
}

void uiOpenConfigWifiSubmenuEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
    uiActionConfigWifiOpen = true;
  }
}

void uiCloseConfigWifiSubmenuEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
    uiActionConfigWifiClose = true;
  }
}

void uiSaveConfigWifiButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
    uiActionConfigWifiSave = true;
  }
}

void uiConnectConfigWifiButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
    uiActionConfigWifiConnect = true;
  }
}

void uiForgetConfigWifiButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
    uiActionConfigWifiForget = true;
  }
}

void uiScanConfigWifiButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
    uiActionConfigWifiScan = true;
  }
}

void uiSelectConfigWifiApEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED) {
    return;
  }
  const uintptr_t indexRaw = reinterpret_cast<uintptr_t>(lv_event_get_user_data(e));
  if (indexRaw < UI_WIFI_SCAN_RESULT_MAX) {
    uiActionConfigWifiSelectAp = static_cast<int8_t>(indexRaw);
  }
}

void uiConfigWifiFieldEventCb(lv_event_t* e) {
  const lv_event_code_t code = lv_event_get_code(e);
  if (code != LV_EVENT_FOCUSED && code != LV_EVENT_CLICKED) {
    return;
  }
  lv_obj_t* target = lv_event_get_target(e);
  uiSetConfigWifiKeyboardVisible(true, target);
}

void uiConfigWifiKeyboardEventCb(lv_event_t* e) {
  const lv_event_code_t code = lv_event_get_code(e);
  if (code == LV_EVENT_READY || code == LV_EVENT_CANCEL) {
    uiSetConfigWifiKeyboardVisible(false, nullptr);
  }
}

void uiCaptureButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED) {
    return;
  }
  if (stateBusy()) {
    cycleCancelRequested = true;
    uiSetControlsStatus("Stop requested");
  } else {
    uiActionCapture = true;
    uiSetControlsStatus("Talk requested");
  }
}

void uiRepeatButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED) {
    return;
  }
  uiActionRepeat = true;
  uiSetControlsStatus("Say Again requested");
}

void uiWifiRetryButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED) {
    return;
  }
  uiActionWifiRetry = true;
  uiSetControlsStatus("Reconnect requested");
}

void uiRecoverAudioButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED) {
    return;
  }
  uiActionRecoverAudio = true;
  uiSetControlsStatus("Fix Audio requested");
}

void uiRecordSdButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED) {
    return;
  }
  uiNavigateToTab(UI_TAB_INDEX_RECORDER, true, LV_ANIM_ON);
}

void uiOpenTranscribeManagerEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED && uiTabview) {
    uiNavigateToTab(UI_TAB_INDEX_RECORDER, true, LV_ANIM_ON);
    uiActionRecorderRefresh = true;
    uiSetRecorderStatus("Select WAV, then tap STT");
  }
}

void uiNotesNewButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
    uiActionNotesNew = true;
  }
}

void uiNotesSaveButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
    uiActionNotesSave = true;
  }
}

void uiNotesKeyboardButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
#if ASSISTANT_MANUAL_TEXT_INPUT_ENABLED
    uiActionNotesToggleKeyboard = true;
#else
    uiActionNotesVoiceCapture = true;
#endif
  }
}

void uiNotesKeyboardEventCb(lv_event_t* e) {
  const lv_event_code_t code = lv_event_get_code(e);
  if (code == LV_EVENT_READY || code == LV_EVENT_CANCEL) {
    uiShowNotesKeyboard(false);
  }
}

void uiNotesEditorChangedEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_VALUE_CHANGED && uiTaNotesEditor) {
    notesText = String(lv_textarea_get_text(uiTaNotesEditor));
    uiDirty = true;
  }
}

void uiRecorderToggleButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
    uiActionRecorderToggle = true;
  }
}

void uiRecorderPrevButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
    uiActionRecorderPrevFile = true;
  }
}

void uiRecorderNextButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
    uiActionRecorderNextFile = true;
  }
}

void uiRecorderRefreshButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
    uiActionRecorderRefresh = true;
  }
}

void uiRecorderTranscribeButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
    uiActionRecorderTranscribe = true;
  }
}

void uiRefreshTodoButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED) {
    return;
  }
  uiActionRefreshTodo = true;
  uiSetTodoStatus("Refreshing...");
}

void uiRefreshCalendarButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED) {
    return;
  }
  uiActionRefreshCalendar = true;
  uiSetCalendarStatus("Refreshing...");
}

void uiNotesAddTranscriptButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED) {
    return;
  }
  uiActionNotesAddTranscript = true;
}

void uiNotesAddReplyButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED) {
    return;
  }
  uiActionNotesAddReply = true;
}

void uiNotesClearButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED) {
    return;
  }
  uiActionNotesAddReply = true;
}

void uiTouchCycleMapButtonEventCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED) {
    return;
  }
  uiActionTouchCycleMap = true;
}

void uiStylePanel(lv_obj_t* panel, uint32_t bgColor, uint32_t borderColor) {
  (void)bgColor;
  (void)borderColor;
  // Match the auditor-inspired black + dark-surface foundation.
  const uint32_t themedBg = 0x000000;
  const uint32_t themedBorder = 0x222222;
  const lv_style_selector_t s = LV_PART_MAIN | LV_STATE_DEFAULT;
  lv_obj_set_style_bg_color(panel, lv_color_hex(themedBg), s);
  lv_obj_set_style_bg_grad_color(panel, lv_color_hex(themedBg), s);
  lv_obj_set_style_bg_grad_dir(panel, LV_GRAD_DIR_NONE, s);
  lv_obj_set_style_bg_opa(panel, LV_OPA_COVER, s);
  lv_obj_set_style_border_width(panel, 1, s);
  lv_obj_set_style_border_color(panel, lv_color_hex(themedBorder), s);
  lv_obj_set_style_border_opa(panel, LV_OPA_COVER, s);
  lv_obj_set_style_radius(panel, 6, s);
  lv_obj_set_style_shadow_width(panel, 0, s);
}

void uiStyleLauncherButton(lv_obj_t* button, uint32_t borderColor, uint32_t bgColor) {
  const lv_style_selector_t sDefault = LV_PART_MAIN | LV_STATE_DEFAULT;
  const lv_style_selector_t sPressed = LV_PART_MAIN | LV_STATE_PRESSED;
  const lv_style_selector_t sFocused = LV_PART_MAIN | LV_STATE_FOCUSED;
  const lv_style_selector_t sChecked = LV_PART_MAIN | LV_STATE_CHECKED;
  const lv_style_selector_t sDisabled = LV_PART_MAIN | LV_STATE_DISABLED;
  const lv_color_t bg = lv_color_hex(bgColor);
  const lv_color_t border = lv_color_hex(borderColor);

  lv_obj_set_style_radius(button, 6, sDefault);
  lv_obj_set_style_border_width(button, 1, sDefault);
  lv_obj_set_style_border_color(button, border, sDefault);
  lv_obj_set_style_border_opa(button, LV_OPA_COVER, sDefault);
  lv_obj_set_style_shadow_width(button, 0, sDefault);
  lv_obj_set_style_outline_width(button, 0, sDefault);
  lv_obj_set_style_pad_all(button, 4, sDefault);
  lv_obj_set_style_text_color(button, lv_color_hex(0xCCCCCC), sDefault);
  lv_obj_set_style_bg_color(button, bg, sDefault);
  lv_obj_set_style_bg_grad_color(button, bg, sDefault);
  lv_obj_set_style_bg_grad_dir(button, LV_GRAD_DIR_NONE, sDefault);
  lv_obj_set_style_bg_opa(button, LV_OPA_COVER, sDefault);

  lv_obj_set_style_bg_color(button, bg, sPressed);
  lv_obj_set_style_bg_grad_color(button, bg, sPressed);
  lv_obj_set_style_bg_grad_dir(button, LV_GRAD_DIR_NONE, sPressed);
  lv_obj_set_style_bg_opa(button, LV_OPA_COVER, sPressed);
  lv_obj_set_style_border_color(button, border, sPressed);

  lv_obj_set_style_bg_color(button, bg, sFocused);
  lv_obj_set_style_bg_grad_color(button, bg, sFocused);
  lv_obj_set_style_bg_grad_dir(button, LV_GRAD_DIR_NONE, sFocused);
  lv_obj_set_style_bg_opa(button, LV_OPA_COVER, sFocused);

  lv_obj_set_style_bg_color(button, bg, sChecked);
  lv_obj_set_style_bg_grad_color(button, bg, sChecked);
  lv_obj_set_style_bg_grad_dir(button, LV_GRAD_DIR_NONE, sChecked);
  lv_obj_set_style_bg_opa(button, LV_OPA_COVER, sChecked);

  lv_obj_set_style_bg_color(button, bg, sDisabled);
  lv_obj_set_style_bg_grad_color(button, bg, sDisabled);
  lv_obj_set_style_bg_grad_dir(button, LV_GRAD_DIR_NONE, sDisabled);
  lv_obj_set_style_bg_opa(button, LV_OPA_80, sDisabled);
}

lv_obj_t* uiCreateLauncherTile(
    lv_obj_t* parent,
    const char* iconText,
    const char* titleText,
    uint8_t col,
    uint8_t row,
    lv_event_cb_t eventCb,
    uint32_t accentColor) {
  lv_obj_t* tile = lv_btn_create(parent);
  lv_obj_set_grid_cell(
      tile,
      LV_GRID_ALIGN_STRETCH,
      col,
      1,
      LV_GRID_ALIGN_STRETCH,
      row,
      1);
  uiStyleLauncherButton(tile, accentColor, 0x181818);
  lv_obj_set_layout(tile, LV_LAYOUT_FLEX);
  lv_obj_set_flex_flow(tile, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_flex_align(
      tile,
      LV_FLEX_ALIGN_CENTER,
      LV_FLEX_ALIGN_CENTER,
      LV_FLEX_ALIGN_CENTER);
  lv_obj_set_style_pad_row(tile, 2, LV_PART_MAIN);
  lv_obj_add_event_cb(tile, eventCb, LV_EVENT_CLICKED, nullptr);

  lv_obj_t* iconLabel = lv_label_create(tile);
  lv_label_set_text(iconLabel, iconText);
  lv_obj_set_style_text_color(iconLabel, lv_color_hex(accentColor), LV_PART_MAIN);

  lv_obj_t* titleLabel = lv_label_create(tile);
  lv_label_set_text(titleLabel, titleText);
  lv_obj_set_style_text_color(titleLabel, lv_color_hex(0xCCCCCC), LV_PART_MAIN);
  return tile;
}

void uiApplyTalkButtonVisual(lv_obj_t* button, lv_obj_t* label, bool stopMode) {
  if (!button) {
    return;
  }
  if (stopMode) {
    uiStyleLauncherButton(button, 0xFF4444, 0x300000);
    if (label) {
      lv_label_set_text(label, "Stop");
    }
  } else {
    uiStyleLauncherButton(button, 0x00AAFF, 0x001A30);
    if (label) {
      lv_label_set_text(label, "Talk");
    }
  }
}

void uiRefreshNotesPathLabel() {
  if (!uiLabelNotesItems) {
    return;
  }
  if (notesActivePath.length() == 0) {
    lv_label_set_text(uiLabelNotesItems, "File: (new note, unsaved)");
  } else {
    lv_label_set_text(uiLabelNotesItems, clipText(String("File: ") + notesActivePath, 62).c_str());
  }
}

void uiSetNotesManualLandscapeMode(bool enable) {
  if (notesManualLandscapeMode == enable) {
    return;
  }

  lv_disp_t* disp = lv_disp_get_default();
  if (enable) {
    tft.setRotation(1);
    if (disp) {
      lv_disp_set_rotation(disp, LV_DISP_ROT_90);
    }
    if (uiStatusBar) {
      lv_obj_add_flag(uiStatusBar, LV_OBJ_FLAG_HIDDEN);
    }
    if (uiBottomNavBar) {
      lv_obj_add_flag(uiBottomNavBar, LV_OBJ_FLAG_HIDDEN);
    }
    if (uiTabview) {
      lv_coord_t dispW = SCREEN_HEIGHT;
      lv_coord_t dispH = SCREEN_WIDTH;
      if (disp) {
        dispW = lv_disp_get_hor_res(disp);
        dispH = lv_disp_get_ver_res(disp);
      }
      lv_obj_set_size(uiTabview, dispW, dispH);
      lv_obj_align(uiTabview, LV_ALIGN_TOP_LEFT, 0, 0);
    }
  } else {
    tft.setRotation(0);
    if (disp) {
      lv_disp_set_rotation(disp, LV_DISP_ROT_NONE);
    }
    if (uiStatusBar) {
      lv_obj_clear_flag(uiStatusBar, LV_OBJ_FLAG_HIDDEN);
    }
    if (uiBottomNavBar) {
      lv_obj_clear_flag(uiBottomNavBar, LV_OBJ_FLAG_HIDDEN);
    }
    if (uiTabview) {
      lv_obj_set_size(uiTabview, SCREEN_WIDTH, UI_CONTENT_HEIGHT);
      lv_obj_align(uiTabview, LV_ALIGN_TOP_MID, 0, UI_STATUS_BAR_HEIGHT);
    }
  }
  notesManualLandscapeMode = enable;
}

void uiLayoutNotesEditorForMode() {
  if (!uiNotesPanel || !uiTaNotesEditor) {
    return;
  }

  if (notesManualLandscapeMode) {
    lv_coord_t panelW = lv_disp_get_hor_res(nullptr) - 8;
    lv_coord_t panelH = lv_disp_get_ver_res(nullptr) - 8;
    if (panelW < 180) {
      panelW = 180;
    }
    if (panelH < 120) {
      panelH = 120;
    }
    lv_obj_set_size(uiNotesPanel, panelW, panelH);
    lv_obj_align(uiNotesPanel, LV_ALIGN_TOP_MID, 0, 4);

    const lv_coord_t btnH = 36;
    const lv_coord_t btnGap = 6;
    const lv_coord_t contentW = lv_obj_get_content_width(uiNotesPanel);
    lv_coord_t btnW = (contentW - (btnGap * 3)) / 4;
    if (btnW < 52) {
      btnW = 52;
    }
    const lv_coord_t btnX2 = (btnW + btnGap) * 2;
    const lv_coord_t btnX3 = (btnW + btnGap) * 3;

    if (uiBtnNotesNew) {
      lv_obj_set_size(uiBtnNotesNew, btnW, btnH);
      lv_obj_align(uiBtnNotesNew, LV_ALIGN_TOP_LEFT, 0, 0);
    }
    if (uiBtnNotesSave) {
      lv_obj_set_size(uiBtnNotesSave, btnW, btnH);
      lv_obj_align(uiBtnNotesSave, LV_ALIGN_TOP_LEFT, btnW + btnGap, 0);
    }
    if (uiBtnNotesKeyboard) {
      lv_obj_set_size(uiBtnNotesKeyboard, btnW, btnH);
      lv_obj_align(uiBtnNotesKeyboard, LV_ALIGN_TOP_LEFT, btnX2, 0);
    }
    if (uiBtnNotesClear) {
      lv_obj_set_size(uiBtnNotesClear, btnW, btnH);
      lv_obj_align(uiBtnNotesClear, LV_ALIGN_TOP_LEFT, btnX3, 0);
    }

    if (uiLabelNotesStatus) {
      lv_obj_set_width(uiLabelNotesStatus, contentW);
      lv_obj_align(uiLabelNotesStatus, LV_ALIGN_TOP_LEFT, 0, 44);
    }
    if (uiLabelNotesItems) {
      lv_obj_set_width(uiLabelNotesItems, contentW);
      lv_obj_align(uiLabelNotesItems, LV_ALIGN_TOP_LEFT, 0, 66);
    }

    const lv_coord_t taTop = 92;
    const bool keyboardVisible =
        uiKbNotesEditor &&
        notesKeyboardVisible &&
        !lv_obj_has_flag(uiKbNotesEditor, LV_OBJ_FLAG_HIDDEN);
    lv_coord_t keyboardHeight = 0;
    if (uiKbNotesEditor) {
      if (keyboardVisible) {
        keyboardHeight = 132;
        lv_obj_set_size(uiKbNotesEditor, panelW - 12, keyboardHeight);
        lv_obj_align(uiKbNotesEditor, LV_ALIGN_BOTTOM_MID, 0, 0);
      } else {
        lv_obj_set_size(uiKbNotesEditor, panelW - 12, 96);
        lv_obj_align(uiKbNotesEditor, LV_ALIGN_BOTTOM_MID, 0, 0);
      }
    }

    lv_coord_t taHeight = panelH - taTop - 8;
    if (keyboardHeight > 0) {
      taHeight -= (keyboardHeight + 6);
    }
    if (taHeight < 40) {
      taHeight = 40;
    }
    lv_obj_set_size(uiTaNotesEditor, contentW, taHeight);
    lv_obj_align(uiTaNotesEditor, LV_ALIGN_TOP_LEFT, 0, taTop);
    return;
  }

  const lv_coord_t notesBtnH = 34;
  const lv_coord_t notesBtnGap = 4;
  lv_obj_set_size(uiNotesPanel, SCREEN_WIDTH - 12, UI_CONTENT_HEIGHT - 46);
  lv_obj_align(uiNotesPanel, LV_ALIGN_TOP_MID, 0, 40);
  const lv_coord_t contentW = lv_obj_get_content_width(uiNotesPanel);
  const lv_coord_t notesBtnW = (contentW - (notesBtnGap * 3)) / 4;
  const lv_coord_t btnX2 = (notesBtnW + notesBtnGap) * 2;
  const lv_coord_t btnX3 = (notesBtnW + notesBtnGap) * 3;

  if (uiBtnNotesNew) {
    lv_obj_set_size(uiBtnNotesNew, notesBtnW, notesBtnH);
    lv_obj_align(uiBtnNotesNew, LV_ALIGN_TOP_LEFT, 0, 0);
  }
  if (uiBtnNotesSave) {
    lv_obj_set_size(uiBtnNotesSave, notesBtnW, notesBtnH);
    lv_obj_align(uiBtnNotesSave, LV_ALIGN_TOP_LEFT, notesBtnW + notesBtnGap, 0);
  }
  if (uiBtnNotesKeyboard) {
    lv_obj_set_size(uiBtnNotesKeyboard, notesBtnW, notesBtnH);
    lv_obj_align(uiBtnNotesKeyboard, LV_ALIGN_TOP_LEFT, btnX2, 0);
  }
  if (uiBtnNotesClear) {
    lv_obj_set_size(uiBtnNotesClear, notesBtnW, notesBtnH);
    lv_obj_align(uiBtnNotesClear, LV_ALIGN_TOP_LEFT, btnX3, 0);
  }
  if (uiLabelNotesStatus) {
    lv_obj_set_width(uiLabelNotesStatus, contentW);
    lv_obj_align(uiLabelNotesStatus, LV_ALIGN_TOP_LEFT, 0, 40);
  }
  if (uiLabelNotesItems) {
    lv_obj_set_width(uiLabelNotesItems, contentW);
    lv_obj_align(uiLabelNotesItems, LV_ALIGN_TOP_LEFT, 0, 60);
  }
  lv_obj_set_size(uiTaNotesEditor, contentW, notesKeyboardVisible ? 50 : 96);
  lv_obj_align(uiTaNotesEditor, LV_ALIGN_TOP_LEFT, 0, 82);

  if (uiKbNotesEditor) {
    lv_obj_set_size(uiKbNotesEditor, contentW, 82);
    lv_obj_align(uiKbNotesEditor, LV_ALIGN_BOTTOM_MID, 0, 0);
  }
}

void uiShowNotesKeyboard(bool show) {
  if (!uiNotesPanel || !uiTaNotesEditor) {
    return;
  }

#if ASSISTANT_MANUAL_TEXT_INPUT_ENABLED == 0
  if (uiKbNotesEditor) {
    lv_keyboard_set_textarea(uiKbNotesEditor, nullptr);
    lv_obj_add_flag(uiKbNotesEditor, LV_OBJ_FLAG_HIDDEN);
  }
  notesKeyboardVisible = false;
  uiSetNotesManualLandscapeMode(false);
  if (show) {
    uiSetNotesStatus("Manual typing disabled; use voice");
  }
  uiLayoutNotesEditorForMode();
  uiDirty = true;
  return;
#endif

  if (show) {
    uiSetNotesManualLandscapeMode(true);

    if (!uiKbNotesEditor) {
      uiKbNotesEditor = lv_keyboard_create(uiNotesPanel);
      lv_obj_set_style_bg_color(uiKbNotesEditor, lv_color_hex(0x000000), LV_PART_MAIN);
      lv_obj_set_style_text_color(uiKbNotesEditor, lv_color_hex(0xEAF2FF), LV_PART_MAIN);
      lv_keyboard_set_mode(uiKbNotesEditor, LV_KEYBOARD_MODE_TEXT_LOWER);
      lv_obj_add_event_cb(uiKbNotesEditor, uiNotesKeyboardEventCb, LV_EVENT_ALL, nullptr);
      uiStyleLauncherButton(uiKbNotesEditor, 0x2A6683, 0x0D1828);
    }

    if (!uiKbNotesEditor) {
      notesKeyboardVisible = false;
      uiSetNotesManualLandscapeMode(false);
      uiSetNotesStatus("Keyboard unavailable");
      uiLayoutNotesEditorForMode();
      uiDirty = true;
      return;
    }

    lv_keyboard_set_textarea(uiKbNotesEditor, uiTaNotesEditor);
    lv_obj_clear_flag(uiKbNotesEditor, LV_OBJ_FLAG_HIDDEN);
    notesKeyboardVisible = true;
    uiSetNotesStatus("Typing mode");
  } else {
    if (uiKbNotesEditor) {
      lv_keyboard_set_textarea(uiKbNotesEditor, nullptr);
      lv_obj_add_flag(uiKbNotesEditor, LV_OBJ_FLAG_HIDDEN);
    }
    notesKeyboardVisible = false;
    uiSetNotesManualLandscapeMode(false);
    uiSetNotesStatus("Notes ready");
  }

  uiLayoutNotesEditorForMode();
  uiDirty = true;
}

void uiBeginNewNoteDraft(bool showKeyboard) {
  notesActivePath = "";
  notesText = "";
  if (uiTaNotesEditor) {
    lv_textarea_set_text(uiTaNotesEditor, "");
  }
  uiRefreshNotesPathLabel();
  uiSetNotesStatus("New note");
  if (showKeyboard) {
    uiShowNotesKeyboard(true);
  }
}

void uiBuildSubmenuHeader(lv_obj_t* tab, const char* title) {
  lv_obj_t* nav = lv_obj_create(tab);
  lv_obj_set_size(nav, SCREEN_WIDTH, 34);
  lv_obj_align(nav, LV_ALIGN_TOP_MID, 0, 0);
  lv_obj_set_style_bg_color(nav, lv_color_hex(0x000000), LV_PART_MAIN);
  lv_obj_set_style_bg_grad_color(nav, lv_color_hex(0x000000), LV_PART_MAIN);
  lv_obj_set_style_bg_grad_dir(nav, LV_GRAD_DIR_NONE, LV_PART_MAIN);
  lv_obj_set_style_bg_opa(nav, LV_OPA_COVER, LV_PART_MAIN);
  lv_obj_set_style_border_width(nav, 0, LV_PART_MAIN);
  lv_obj_set_style_radius(nav, 0, LV_PART_MAIN);
  lv_obj_set_style_pad_all(nav, 0, LV_PART_MAIN);
  lv_obj_set_scrollbar_mode(nav, LV_SCROLLBAR_MODE_OFF);
  lv_obj_clear_flag(nav, LV_OBJ_FLAG_SCROLLABLE);

  lv_obj_t* titleLabel = lv_label_create(nav);
  lv_label_set_text(titleLabel, title);
  lv_obj_set_style_text_color(titleLabel, lv_color_hex(0xAAAAAA), LV_PART_MAIN);
  lv_obj_align(titleLabel, LV_ALIGN_CENTER, 0, 0);
}

void buildUi() {
  const auto uiForceSolidBg = [](lv_obj_t* obj, uint32_t bgColor) {
    if (!obj) {
      return;
    }
    const lv_style_selector_t s = LV_PART_MAIN | LV_STATE_DEFAULT;
    lv_obj_set_style_bg_color(obj, lv_color_hex(bgColor), s);
    lv_obj_set_style_bg_grad_color(obj, lv_color_hex(bgColor), s);
    lv_obj_set_style_bg_grad_dir(obj, LV_GRAD_DIR_NONE, s);
    lv_obj_set_style_bg_opa(obj, LV_OPA_COVER, s);
  };

  lv_obj_t* scr = lv_scr_act();
  lv_obj_set_style_bg_color(scr, lv_color_hex(0x000000), LV_PART_MAIN);
  lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, LV_PART_MAIN);
  lv_obj_set_style_text_color(scr, lv_color_hex(0xDEE5F0), LV_PART_MAIN);
  uiForceSolidBg(scr, 0x000000);

  uiTabview = lv_tabview_create(scr, LV_DIR_TOP, 0);
  lv_obj_set_size(uiTabview, SCREEN_WIDTH, UI_CONTENT_HEIGHT);
  lv_obj_align(uiTabview, LV_ALIGN_TOP_MID, 0, UI_STATUS_BAR_HEIGHT);
  lv_obj_set_style_bg_color(uiTabview, lv_color_hex(0x000000), LV_PART_MAIN);
  lv_obj_set_style_border_width(uiTabview, 0, LV_PART_MAIN);
  lv_obj_set_style_pad_all(uiTabview, 0, LV_PART_MAIN);
  uiForceSolidBg(uiTabview, 0x000000);

  lv_obj_t* tabBtns = lv_tabview_get_tab_btns(uiTabview);
  if (tabBtns) {
    lv_obj_add_flag(tabBtns, LV_OBJ_FLAG_HIDDEN);
    lv_obj_set_size(tabBtns, 1, 1);
  }
  lv_obj_t* tabContent = lv_tabview_get_content(uiTabview);
  if (tabContent) {
    // Keep tab switching button-driven only; disable user swipe between tabs.
    lv_obj_clear_flag(tabContent, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_clear_flag(tabContent, LV_OBJ_FLAG_SCROLL_CHAIN_HOR);
    lv_obj_clear_flag(tabContent, LV_OBJ_FLAG_SCROLL_ELASTIC);
    lv_obj_clear_flag(tabContent, LV_OBJ_FLAG_SCROLL_MOMENTUM);
    lv_obj_set_scroll_dir(tabContent, LV_DIR_NONE);
    lv_obj_set_scrollbar_mode(tabContent, LV_SCROLLBAR_MODE_OFF);
  }

  lv_obj_t* tabLauncher = lv_tabview_add_tab(uiTabview, "Launcher");
  lv_obj_t* tabTodo = lv_tabview_add_tab(uiTabview, "To-Do");
  lv_obj_t* tabCalendar = lv_tabview_add_tab(uiTabview, "Calendar");
  lv_obj_t* tabNotes = lv_tabview_add_tab(uiTabview, "Notes");
  lv_obj_t* tabConfig = lv_tabview_add_tab(uiTabview, "Tools");
  lv_obj_t* tabAssistant = lv_tabview_add_tab(uiTabview, "Assistant");
  lv_obj_t* tabControls = lv_tabview_add_tab(uiTabview, "Actions");
  lv_obj_t* tabDiagnostics = lv_tabview_add_tab(uiTabview, "System");
  lv_obj_t* tabLogs = lv_tabview_add_tab(uiTabview, "History");
  lv_obj_t* tabRecorder = lv_tabview_add_tab(uiTabview, "Recorder");
  lv_obj_t* tabs[UI_TAB_COUNT] = {
      tabLauncher,
      tabTodo,
      tabCalendar,
      tabNotes,
      tabConfig,
      tabAssistant,
      tabControls,
      tabDiagnostics,
      tabLogs,
      tabRecorder,
  };
  for (uint16_t i = 0; i < UI_TAB_COUNT; ++i) {
    lv_obj_set_scrollbar_mode(tabs[i], LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_style_pad_all(tabs[i], 0, LV_PART_MAIN);
    lv_obj_set_style_bg_color(tabs[i], lv_color_hex(0x000000), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(tabs[i], LV_OPA_COVER, LV_PART_MAIN);
    uiForceSolidBg(tabs[i], 0x000000);
  }

  uiStatusBar = lv_obj_create(scr);
  lv_obj_set_size(uiStatusBar, SCREEN_WIDTH, UI_STATUS_BAR_HEIGHT);
  lv_obj_align(uiStatusBar, LV_ALIGN_TOP_MID, 0, 0);
  lv_obj_set_style_bg_color(uiStatusBar, lv_color_hex(0x000000), LV_PART_MAIN);
  lv_obj_set_style_bg_opa(uiStatusBar, LV_OPA_COVER, LV_PART_MAIN);
  lv_obj_set_style_border_width(uiStatusBar, 0, LV_PART_MAIN);
  lv_obj_set_style_radius(uiStatusBar, 0, LV_PART_MAIN);
  lv_obj_set_style_pad_all(uiStatusBar, 0, LV_PART_MAIN);
  lv_obj_set_scrollbar_mode(uiStatusBar, LV_SCROLLBAR_MODE_OFF);
  lv_obj_clear_flag(uiStatusBar, LV_OBJ_FLAG_SCROLLABLE);
  uiForceSolidBg(uiStatusBar, 0x000000);

  uiLabelStatusTime = lv_label_create(uiStatusBar);
  lv_label_set_text(uiLabelStatusTime, "--:--");
  lv_obj_set_style_text_color(uiLabelStatusTime, lv_color_hex(0xB6DFFF), LV_PART_MAIN);
  lv_obj_align(uiLabelStatusTime, LV_ALIGN_LEFT_MID, 8, 0);

  const lv_coord_t statusRightPad = 8;
  const lv_coord_t statusGap = 10;

  uiLabelStatusVoice = lv_label_create(uiStatusBar);
  lv_label_set_text(uiLabelStatusVoice, LV_SYMBOL_AUDIO);
  lv_obj_set_style_text_color(uiLabelStatusVoice, lv_color_hex(0x94A3B8), LV_PART_MAIN);
  lv_obj_align(uiLabelStatusVoice, LV_ALIGN_RIGHT_MID, -statusRightPad, 0);

  uiLabelStatusSync = lv_label_create(uiStatusBar);
  lv_label_set_text(uiLabelStatusSync, LV_SYMBOL_REFRESH);
  lv_obj_set_style_text_color(uiLabelStatusSync, lv_color_hex(0x94A3B8), LV_PART_MAIN);
  lv_obj_align_to(
      uiLabelStatusSync,
      uiLabelStatusVoice,
      LV_ALIGN_OUT_LEFT_MID,
      -statusGap,
      0);

  uiLabelStatusWifi = lv_label_create(uiStatusBar);
  lv_label_set_text(uiLabelStatusWifi, LV_SYMBOL_WIFI);
  lv_obj_set_style_text_color(uiLabelStatusWifi, lv_color_hex(0xFCA5A5), LV_PART_MAIN);
  lv_obj_align_to(
      uiLabelStatusWifi,
      uiLabelStatusSync,
      LV_ALIGN_OUT_LEFT_MID,
      -statusGap,
      0);

  uiLabelStatusBattery = lv_label_create(uiStatusBar);
  lv_label_set_text(uiLabelStatusBattery, LV_SYMBOL_BATTERY_EMPTY);
  lv_obj_set_style_text_color(uiLabelStatusBattery, lv_color_hex(0x94A3B8), LV_PART_MAIN);
  lv_obj_align_to(
      uiLabelStatusBattery,
      uiLabelStatusWifi,
      LV_ALIGN_OUT_LEFT_MID,
      -statusGap,
      0);

  uiBottomNavBar = lv_obj_create(scr);
  lv_obj_set_size(uiBottomNavBar, SCREEN_WIDTH, UI_NAV_BAR_HEIGHT);
  lv_obj_align(uiBottomNavBar, LV_ALIGN_BOTTOM_MID, 0, 0);
  lv_obj_set_style_bg_color(uiBottomNavBar, lv_color_hex(0x000000), LV_PART_MAIN);
  lv_obj_set_style_bg_opa(uiBottomNavBar, LV_OPA_COVER, LV_PART_MAIN);
  lv_obj_set_style_border_width(uiBottomNavBar, 1, LV_PART_MAIN);
  lv_obj_set_style_border_color(uiBottomNavBar, lv_color_hex(0x1F1F1F), LV_PART_MAIN);
  lv_obj_set_style_radius(uiBottomNavBar, 0, LV_PART_MAIN);
  lv_obj_set_style_pad_all(uiBottomNavBar, 0, LV_PART_MAIN);
  lv_obj_set_scrollbar_mode(uiBottomNavBar, LV_SCROLLBAR_MODE_OFF);
  lv_obj_clear_flag(uiBottomNavBar, LV_OBJ_FLAG_SCROLLABLE);
  uiForceSolidBg(uiBottomNavBar, 0x000000);

  const lv_coord_t navBtnWidth = (SCREEN_WIDTH - 22) / 2;
  uiBtnNavHome = lv_btn_create(uiBottomNavBar);
  lv_obj_set_size(uiBtnNavHome, navBtnWidth, 34);
  lv_obj_align(uiBtnNavHome, LV_ALIGN_LEFT_MID, 6, 0);
  uiStyleLauncherButton(uiBtnNavHome, 0x333333, 0x1E1E1E);
  lv_obj_add_event_cb(uiBtnNavHome, uiNavHomeButtonEventCb, LV_EVENT_PRESSED, nullptr);
  lv_obj_t* homeLabel = lv_label_create(uiBtnNavHome);
  lv_label_set_text(homeLabel, "Home");
  lv_obj_center(homeLabel);

  uiBtnNavBack = lv_btn_create(uiBottomNavBar);
  lv_obj_set_size(uiBtnNavBack, navBtnWidth, 34);
  lv_obj_align(uiBtnNavBack, LV_ALIGN_RIGHT_MID, -6, 0);
  uiStyleLauncherButton(uiBtnNavBack, 0x333333, 0x1E1E1E);
  lv_obj_add_event_cb(uiBtnNavBack, uiNavBackButtonEventCb, LV_EVENT_PRESSED, nullptr);
  lv_obj_t* backLabel = lv_label_create(uiBtnNavBack);
  lv_label_set_text(backLabel, "Back");
  lv_obj_center(backLabel);

  // Launcher with grouped submenu categories.
  lv_obj_t* launcherRoot = lv_obj_create(tabLauncher);
  lv_obj_set_size(launcherRoot, SCREEN_WIDTH, UI_CONTENT_HEIGHT);
  lv_obj_align(launcherRoot, LV_ALIGN_TOP_MID, 0, 0);
  lv_obj_set_style_bg_color(launcherRoot, lv_color_hex(0x000000), LV_PART_MAIN);
  lv_obj_set_style_bg_opa(launcherRoot, LV_OPA_COVER, LV_PART_MAIN);
  lv_obj_set_style_border_width(launcherRoot, 0, LV_PART_MAIN);
  lv_obj_set_style_radius(launcherRoot, 0, LV_PART_MAIN);
  lv_obj_set_style_pad_all(launcherRoot, 6, LV_PART_MAIN);
  lv_obj_set_scrollbar_mode(launcherRoot, LV_SCROLLBAR_MODE_OFF);
  lv_obj_clear_flag(launcherRoot, LV_OBJ_FLAG_SCROLLABLE);
  uiForceSolidBg(launcherRoot, 0x000000);

  uiLauncherMainGrid = lv_obj_create(launcherRoot);
  lv_obj_set_size(uiLauncherMainGrid, SCREEN_WIDTH - 12, UI_CONTENT_HEIGHT - 12);
  lv_obj_align(uiLauncherMainGrid, LV_ALIGN_TOP_MID, 0, 0);
  lv_obj_set_style_bg_opa(uiLauncherMainGrid, LV_OPA_TRANSP, LV_PART_MAIN);
  lv_obj_set_style_border_width(uiLauncherMainGrid, 0, LV_PART_MAIN);
  lv_obj_set_style_radius(uiLauncherMainGrid, 0, LV_PART_MAIN);
  lv_obj_set_style_pad_all(uiLauncherMainGrid, 0, LV_PART_MAIN);
  lv_obj_set_style_pad_row(uiLauncherMainGrid, 6, LV_PART_MAIN);
  lv_obj_set_style_pad_column(uiLauncherMainGrid, 6, LV_PART_MAIN);
  lv_obj_set_scrollbar_mode(uiLauncherMainGrid, LV_SCROLLBAR_MODE_OFF);
  lv_obj_clear_flag(uiLauncherMainGrid, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_set_layout(uiLauncherMainGrid, LV_LAYOUT_GRID);
  static lv_coord_t launcherMainCols[] = {
      LV_GRID_FR(1),
      LV_GRID_FR(1),
      LV_GRID_TEMPLATE_LAST};
  static lv_coord_t launcherMainRows[] = {
      LV_GRID_FR(1),
      LV_GRID_FR(1),
      LV_GRID_FR(1),
      LV_GRID_TEMPLATE_LAST};
  lv_obj_set_grid_dsc_array(uiLauncherMainGrid, launcherMainCols, launcherMainRows);

  // Launcher first screen: core daily destinations plus quick system access.
  uiBtnLauncherTalk = nullptr;
  uiLabelLauncherTalk = nullptr;

  uiCreateLauncherTile(
      uiLauncherMainGrid,
#if ASSISTANT_NOTES_SECTION_ENABLED
      LV_SYMBOL_EDIT,
      "Notes",
      0,
      0,
      uiOpenNotesTabEventCb,
      0x00B5FF);
#else
      LV_SYMBOL_FILE,
      "Transcribe",
      0,
      0,
      uiOpenTranscribeManagerEventCb,
      0x00B5FF);
#endif
  uiCreateLauncherTile(
      uiLauncherMainGrid,
      LV_SYMBOL_BELL,
      "Calendar",
      1,
      0,
      uiOpenCalendarTabEventCb,
      0x2D6A50);
  uiCreateLauncherTile(
      uiLauncherMainGrid,
      LV_SYMBOL_FILE,
      "To-Do\nList",
      0,
      1,
      uiOpenTodoTabEventCb,
      0x3D8DBC);
  uiCreateLauncherTile(
      uiLauncherMainGrid,
      LV_SYMBOL_AUDIO,
      "Voice\nAssistant",
      1,
      1,
      uiOpenAssistantTabEventCb,
      0x4EA7DB);
  uiCreateLauncherTile(
      uiLauncherMainGrid,
      LV_SYMBOL_SETTINGS,
      "Settings",
      0,
      2,
      uiOpenConfigTabEventCb,
      0xAFAFAF);
  uiCreateLauncherTile(
      uiLauncherMainGrid,
      LV_SYMBOL_WARNING,
      "System\nInfo",
      1,
      2,
      uiOpenDiagnosticsTabEventCb,
      0xFFAA00);

  uiLabelLauncherState = nullptr;
  uiLabelLauncherWifi = nullptr;
  uiLabelLauncherHint = nullptr;

  uiBuildSubmenuHeader(tabTodo, "To-Do");
  lv_obj_t* todoPanel = lv_obj_create(tabTodo);
  lv_obj_set_size(todoPanel, SCREEN_WIDTH - 12, UI_CONTENT_HEIGHT - 46);
  lv_obj_align(todoPanel, LV_ALIGN_TOP_MID, 0, 40);
  uiStylePanel(todoPanel, 0x060B12, 0x173047);
  lv_obj_set_style_pad_all(todoPanel, 8, LV_PART_MAIN);
  lv_obj_set_scrollbar_mode(todoPanel, LV_SCROLLBAR_MODE_OFF);
  lv_obj_clear_flag(todoPanel, LV_OBJ_FLAG_SCROLLABLE);

  lv_obj_t* todoRefreshBtn = lv_btn_create(todoPanel);
  lv_obj_set_size(todoRefreshBtn, 78, 30);
  lv_obj_align(todoRefreshBtn, LV_ALIGN_TOP_RIGHT, 0, 0);
  uiStyleLauncherButton(todoRefreshBtn, 0x2A6683, 0x09131E);
  lv_obj_add_event_cb(todoRefreshBtn, uiRefreshTodoButtonEventCb, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* todoRefreshLabel = lv_label_create(todoRefreshBtn);
  lv_label_set_text(todoRefreshLabel, "Refresh");
  lv_obj_center(todoRefreshLabel);

  uiLabelTodoStatus = lv_label_create(todoPanel);
  lv_label_set_text(uiLabelTodoStatus, "To-Do ready");
  lv_obj_set_width(uiLabelTodoStatus, SCREEN_WIDTH - 120);
  lv_obj_align(uiLabelTodoStatus, LV_ALIGN_TOP_LEFT, 0, 4);
  lv_label_set_long_mode(uiLabelTodoStatus, LV_LABEL_LONG_DOT);
  lv_obj_set_style_text_color(uiLabelTodoStatus, lv_color_hex(0x93C5FD), LV_PART_MAIN);

  uiLabelTodoItems = lv_label_create(todoPanel);
  lv_label_set_text(uiLabelTodoItems, todoListText.c_str());
  lv_label_set_long_mode(uiLabelTodoItems, LV_LABEL_LONG_WRAP);
  lv_obj_set_width(uiLabelTodoItems, SCREEN_WIDTH - 30);
  lv_obj_align(uiLabelTodoItems, LV_ALIGN_TOP_LEFT, 0, 40);
  lv_obj_set_style_text_color(uiLabelTodoItems, lv_color_hex(0xE2E8F0), LV_PART_MAIN);

  uiBuildSubmenuHeader(tabCalendar, "Calendar");
  lv_obj_t* calendarPanel = lv_obj_create(tabCalendar);
  lv_obj_set_size(calendarPanel, SCREEN_WIDTH - 12, UI_CONTENT_HEIGHT - 46);
  lv_obj_align(calendarPanel, LV_ALIGN_TOP_MID, 0, 40);
  uiStylePanel(calendarPanel, 0x070C11, 0x1D3224);
  lv_obj_set_style_pad_all(calendarPanel, 8, LV_PART_MAIN);
  lv_obj_set_scrollbar_mode(calendarPanel, LV_SCROLLBAR_MODE_OFF);
  lv_obj_clear_flag(calendarPanel, LV_OBJ_FLAG_SCROLLABLE);

  lv_obj_t* calendarRefreshBtn = lv_btn_create(calendarPanel);
  lv_obj_set_size(calendarRefreshBtn, 78, 30);
  lv_obj_align(calendarRefreshBtn, LV_ALIGN_TOP_RIGHT, 0, 0);
  uiStyleLauncherButton(calendarRefreshBtn, 0x2D6A50, 0x0A1612);
  lv_obj_add_event_cb(calendarRefreshBtn, uiRefreshCalendarButtonEventCb, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* calendarRefreshLabel = lv_label_create(calendarRefreshBtn);
  lv_label_set_text(calendarRefreshLabel, "Refresh");
  lv_obj_center(calendarRefreshLabel);

  uiLabelCalendarStatus = lv_label_create(calendarPanel);
  lv_label_set_text(uiLabelCalendarStatus, "Calendar ready");
  lv_obj_set_width(uiLabelCalendarStatus, SCREEN_WIDTH - 120);
  lv_obj_align(uiLabelCalendarStatus, LV_ALIGN_TOP_LEFT, 0, 4);
  lv_label_set_long_mode(uiLabelCalendarStatus, LV_LABEL_LONG_DOT);
  lv_obj_set_style_text_color(uiLabelCalendarStatus, lv_color_hex(0x86EFAC), LV_PART_MAIN);

  uiLabelCalendarItems = lv_label_create(calendarPanel);
  lv_label_set_text(uiLabelCalendarItems, calendarText.c_str());
  lv_label_set_long_mode(uiLabelCalendarItems, LV_LABEL_LONG_WRAP);
  lv_obj_set_width(uiLabelCalendarItems, SCREEN_WIDTH - 30);
  lv_obj_align(uiLabelCalendarItems, LV_ALIGN_TOP_LEFT, 0, 40);
  lv_obj_set_style_text_color(uiLabelCalendarItems, lv_color_hex(0xE2E8F0), LV_PART_MAIN);

#if ASSISTANT_NOTES_SECTION_ENABLED
  uiBuildSubmenuHeader(tabNotes, "Notes");
  uiNotesPanel = lv_obj_create(tabNotes);
  lv_obj_set_size(uiNotesPanel, SCREEN_WIDTH - 12, UI_CONTENT_HEIGHT - 46);
  lv_obj_align(uiNotesPanel, LV_ALIGN_TOP_MID, 0, 40);
  uiStylePanel(uiNotesPanel, 0x0D0A10, 0x2C2530);
  lv_obj_set_style_pad_all(uiNotesPanel, 8, LV_PART_MAIN);
  lv_obj_set_scrollbar_mode(uiNotesPanel, LV_SCROLLBAR_MODE_OFF);
  lv_obj_clear_flag(uiNotesPanel, LV_OBJ_FLAG_SCROLLABLE);

  const lv_coord_t notesBtnH = 34;
  const lv_coord_t notesBtnGap = 4;
  const lv_coord_t notesContentW = lv_obj_get_content_width(uiNotesPanel);
  const lv_coord_t notesBtnW = (notesContentW - (notesBtnGap * 3)) / 4;
  const lv_coord_t notesBtnX2 = (notesBtnW + notesBtnGap) * 2;
  const lv_coord_t notesBtnX3 = (notesBtnW + notesBtnGap) * 3;

  uiBtnNotesNew = lv_btn_create(uiNotesPanel);
  lv_obj_set_size(uiBtnNotesNew, notesBtnW, notesBtnH);
  lv_obj_align(uiBtnNotesNew, LV_ALIGN_TOP_LEFT, 0, 0);
  uiStyleLauncherButton(uiBtnNotesNew, 0x2A6683, 0x09131E);
  lv_obj_add_event_cb(uiBtnNotesNew, uiNotesNewButtonEventCb, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* notesNewLabel = lv_label_create(uiBtnNotesNew);
  lv_label_set_text(notesNewLabel, "New");
  lv_obj_center(notesNewLabel);

  uiBtnNotesSave = lv_btn_create(uiNotesPanel);
  lv_obj_set_size(uiBtnNotesSave, notesBtnW, notesBtnH);
  lv_obj_align(uiBtnNotesSave, LV_ALIGN_TOP_LEFT, notesBtnW + notesBtnGap, 0);
  uiStyleLauncherButton(uiBtnNotesSave, 0x2D6A50, 0x0A1612);
  lv_obj_add_event_cb(uiBtnNotesSave, uiNotesSaveButtonEventCb, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* notesSaveLabel = lv_label_create(uiBtnNotesSave);
  lv_label_set_text(notesSaveLabel, "Save");
  lv_obj_center(notesSaveLabel);

  uiBtnNotesKeyboard = lv_btn_create(uiNotesPanel);
  lv_obj_set_size(uiBtnNotesKeyboard, notesBtnW, notesBtnH);
  lv_obj_align(uiBtnNotesKeyboard, LV_ALIGN_TOP_LEFT, notesBtnX2, 0);
  uiStyleLauncherButton(uiBtnNotesKeyboard, 0x4EA7DB, 0x09131E);
  lv_obj_add_event_cb(uiBtnNotesKeyboard, uiNotesKeyboardButtonEventCb, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* notesTypeLabel = lv_label_create(uiBtnNotesKeyboard);
#if ASSISTANT_MANUAL_TEXT_INPUT_ENABLED
  lv_label_set_text(notesTypeLabel, "Keys");
#else
  lv_label_set_text(notesTypeLabel, "Talk");
#endif
  lv_obj_center(notesTypeLabel);

  uiBtnNotesClear = lv_btn_create(uiNotesPanel);
  lv_obj_set_size(uiBtnNotesClear, notesBtnW, notesBtnH);
  lv_obj_align(uiBtnNotesClear, LV_ALIGN_TOP_LEFT, notesBtnX3, 0);
  uiStyleLauncherButton(uiBtnNotesClear, 0xA24D5A, 0x250F16);
  lv_obj_add_event_cb(uiBtnNotesClear, uiNotesClearButtonEventCb, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* notesClearLabel = lv_label_create(uiBtnNotesClear);
  lv_label_set_text(notesClearLabel, "Reply");
  lv_obj_center(notesClearLabel);

  uiLabelNotesStatus = lv_label_create(uiNotesPanel);
  lv_label_set_text(uiLabelNotesStatus, "Notes ready");
  lv_obj_set_width(uiLabelNotesStatus, SCREEN_WIDTH - 30);
  lv_obj_align(uiLabelNotesStatus, LV_ALIGN_TOP_LEFT, 0, 40);
  lv_label_set_long_mode(uiLabelNotesStatus, LV_LABEL_LONG_DOT);
  lv_obj_set_style_text_color(uiLabelNotesStatus, lv_color_hex(0xFBCFE8), LV_PART_MAIN);

  uiLabelNotesItems = lv_label_create(uiNotesPanel);
  lv_label_set_text(uiLabelNotesItems, "File: (new note, unsaved)");
  lv_label_set_long_mode(uiLabelNotesItems, LV_LABEL_LONG_DOT);
  lv_obj_set_width(uiLabelNotesItems, SCREEN_WIDTH - 30);
  lv_obj_align(uiLabelNotesItems, LV_ALIGN_TOP_LEFT, 0, 58);
  lv_obj_set_style_text_color(uiLabelNotesItems, lv_color_hex(0xF5E7EB), LV_PART_MAIN);

  uiTaNotesEditor = lv_textarea_create(uiNotesPanel);
  lv_obj_set_size(uiTaNotesEditor, SCREEN_WIDTH - 30, 102);
  lv_obj_align(uiTaNotesEditor, LV_ALIGN_TOP_LEFT, 0, 78);
  lv_textarea_set_text(uiTaNotesEditor, notesText.c_str());
#if ASSISTANT_MANUAL_TEXT_INPUT_ENABLED
  lv_textarea_set_placeholder_text(uiTaNotesEditor, "Type your note...");
#else
  lv_textarea_set_placeholder_text(uiTaNotesEditor, "Voice adds text here...");
#endif
  lv_obj_set_style_radius(uiTaNotesEditor, 8, LV_PART_MAIN);
  lv_obj_set_style_bg_color(uiTaNotesEditor, lv_color_hex(0x000000), LV_PART_MAIN);
  lv_obj_set_style_text_color(uiTaNotesEditor, lv_color_hex(0xEAF2FF), LV_PART_MAIN);
  lv_obj_add_event_cb(uiTaNotesEditor, uiNotesEditorChangedEventCb, LV_EVENT_VALUE_CHANGED, nullptr);
#endif

  uiBuildSubmenuHeader(tabConfig, "Tools");
  lv_obj_t* configPanel = lv_obj_create(tabConfig);
  lv_obj_set_size(configPanel, SCREEN_WIDTH - 12, UI_CONTENT_HEIGHT - 46);
  lv_obj_align(configPanel, LV_ALIGN_TOP_MID, 0, 40);
  uiStylePanel(configPanel, 0x060A12, 0x172132);
  lv_obj_set_style_pad_all(configPanel, 8, LV_PART_MAIN);
  lv_obj_set_scrollbar_mode(configPanel, LV_SCROLLBAR_MODE_OFF);
  lv_obj_clear_flag(configPanel, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_set_style_bg_color(configPanel, lv_color_hex(0x000000), LV_PART_MAIN);

  const int16_t cfgBtnW = 100;
  const int16_t cfgBtnH = 56;
  const int16_t cfgColGap = 8;
  const int16_t cfgRowGap = 8;

  lv_obj_t* configAssistantBtn = lv_btn_create(configPanel);
  lv_obj_set_size(configAssistantBtn, cfgBtnW, cfgBtnH);
  lv_obj_align(configAssistantBtn, LV_ALIGN_TOP_LEFT, 0, 0);
  uiStyleLauncherButton(configAssistantBtn, 0x2A6683, 0x09131E);
  lv_obj_add_event_cb(configAssistantBtn, uiOpenAssistantTabEventCb, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* configAssistantLabel = lv_label_create(configAssistantBtn);
  lv_label_set_text(configAssistantLabel, "Voice Status");
  lv_label_set_long_mode(configAssistantLabel, LV_LABEL_LONG_DOT);
  lv_obj_set_width(configAssistantLabel, cfgBtnW - 10);
  lv_obj_set_style_text_align(configAssistantLabel, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
  lv_obj_center(configAssistantLabel);

  lv_obj_t* configControlsBtn = lv_btn_create(configPanel);
  lv_obj_set_size(configControlsBtn, cfgBtnW, cfgBtnH);
  lv_obj_align(configControlsBtn, LV_ALIGN_TOP_LEFT, cfgBtnW + cfgColGap, 0);
  uiStyleLauncherButton(configControlsBtn, 0x2D6A50, 0x0A1612);
  lv_obj_add_event_cb(configControlsBtn, uiOpenControlsTabEventCb, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* configControlsLabel = lv_label_create(configControlsBtn);
  lv_label_set_text(configControlsLabel, "Actions");
  lv_label_set_long_mode(configControlsLabel, LV_LABEL_LONG_DOT);
  lv_obj_set_width(configControlsLabel, cfgBtnW - 10);
  lv_obj_set_style_text_align(configControlsLabel, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
  lv_obj_center(configControlsLabel);

  lv_obj_t* configDiagBtn = lv_btn_create(configPanel);
  lv_obj_set_size(configDiagBtn, cfgBtnW, cfgBtnH);
  lv_obj_align(configDiagBtn, LV_ALIGN_TOP_LEFT, 0, cfgBtnH + cfgRowGap);
  uiStyleLauncherButton(configDiagBtn, 0x70562C, 0x171108);
  lv_obj_add_event_cb(configDiagBtn, uiOpenDiagnosticsTabEventCb, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* configDiagLabel = lv_label_create(configDiagBtn);
  lv_label_set_text(configDiagLabel, "System");
  lv_label_set_long_mode(configDiagLabel, LV_LABEL_LONG_DOT);
  lv_obj_set_width(configDiagLabel, cfgBtnW - 10);
  lv_obj_set_style_text_align(configDiagLabel, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
  lv_obj_center(configDiagLabel);

  lv_obj_t* configLogsBtn = lv_btn_create(configPanel);
  lv_obj_set_size(configLogsBtn, cfgBtnW, cfgBtnH);
  lv_obj_align(configLogsBtn, LV_ALIGN_TOP_LEFT, cfgBtnW + cfgColGap, cfgBtnH + cfgRowGap);
  uiStyleLauncherButton(configLogsBtn, 0x4E4473, 0x151125);
  lv_obj_add_event_cb(configLogsBtn, uiOpenLogsTabEventCb, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* configLogsLabel = lv_label_create(configLogsBtn);
  lv_label_set_text(configLogsLabel, "History");
  lv_label_set_long_mode(configLogsLabel, LV_LABEL_LONG_DOT);
  lv_obj_set_width(configLogsLabel, cfgBtnW - 10);
  lv_obj_set_style_text_align(configLogsLabel, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
  lv_obj_center(configLogsLabel);

  lv_obj_t* configWifiBtn = lv_btn_create(configPanel);
  lv_obj_set_size(configWifiBtn, cfgBtnW, cfgBtnH);
  lv_obj_align(configWifiBtn, LV_ALIGN_TOP_LEFT, 0, (cfgBtnH * 2) + (cfgRowGap * 2));
  uiStyleLauncherButton(configWifiBtn, 0x2A6683, 0x09131E);
  lv_obj_add_event_cb(configWifiBtn, uiOpenConfigWifiSubmenuEventCb, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* configWifiLabel = lv_label_create(configWifiBtn);
  lv_label_set_text(configWifiLabel, "Wi-Fi");
  lv_label_set_long_mode(configWifiLabel, LV_LABEL_LONG_DOT);
  lv_obj_set_width(configWifiLabel, cfgBtnW - 10);
  lv_obj_set_style_text_align(configWifiLabel, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
  lv_obj_center(configWifiLabel);

  uiBtnConfigRecordSd = lv_btn_create(configPanel);
  lv_obj_set_size(uiBtnConfigRecordSd, cfgBtnW, cfgBtnH);
  lv_obj_align(
      uiBtnConfigRecordSd,
      LV_ALIGN_TOP_LEFT,
      cfgBtnW + cfgColGap,
      (cfgBtnH * 2) + (cfgRowGap * 2));
  uiStyleLauncherButton(uiBtnConfigRecordSd, 0x4EA7DB, 0x09131E);
  lv_obj_add_event_cb(uiBtnConfigRecordSd, uiRecordSdButtonEventCb, LV_EVENT_CLICKED, nullptr);
  uiLabelConfigRecordSd = lv_label_create(uiBtnConfigRecordSd);
  lv_label_set_text(uiLabelConfigRecordSd, "Open Transcribe");
  lv_label_set_long_mode(uiLabelConfigRecordSd, LV_LABEL_LONG_DOT);
  lv_obj_set_width(uiLabelConfigRecordSd, cfgBtnW - 10);
  lv_obj_set_style_text_align(uiLabelConfigRecordSd, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
  lv_obj_center(uiLabelConfigRecordSd);

  uiConfigWifiOverlay = lv_obj_create(scr);
  lv_obj_set_size(uiConfigWifiOverlay, SCREEN_WIDTH, SCREEN_HEIGHT);
  lv_obj_align(uiConfigWifiOverlay, LV_ALIGN_CENTER, 0, 0);
  lv_obj_set_style_bg_color(uiConfigWifiOverlay, lv_color_hex(0x000000), LV_PART_MAIN);
  lv_obj_set_style_bg_opa(uiConfigWifiOverlay, LV_OPA_COVER, LV_PART_MAIN);
  lv_obj_set_style_border_width(uiConfigWifiOverlay, 1, LV_PART_MAIN);
  lv_obj_set_style_border_color(uiConfigWifiOverlay, lv_color_hex(0x222222), LV_PART_MAIN);
  lv_obj_set_style_radius(uiConfigWifiOverlay, 0, LV_PART_MAIN);
  lv_obj_set_style_pad_all(uiConfigWifiOverlay, 6, LV_PART_MAIN);
  lv_obj_set_scrollbar_mode(uiConfigWifiOverlay, LV_SCROLLBAR_MODE_OFF);
  lv_obj_clear_flag(uiConfigWifiOverlay, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_add_flag(uiConfigWifiOverlay, LV_OBJ_FLAG_HIDDEN);

  lv_obj_t* wifiTitle = lv_label_create(uiConfigWifiOverlay);
  lv_label_set_text(wifiTitle, "Wi-Fi Setup");
  lv_obj_set_style_text_color(wifiTitle, lv_color_hex(0x9EDBFF), LV_PART_MAIN);
  lv_obj_align(wifiTitle, LV_ALIGN_TOP_MID, 0, 4);

  lv_obj_t* wifiBackBtn = lv_btn_create(uiConfigWifiOverlay);
  lv_obj_set_size(wifiBackBtn, 62, 30);
  lv_obj_align(wifiBackBtn, LV_ALIGN_TOP_LEFT, 0, 0);
  uiStyleLauncherButton(wifiBackBtn, 0x333333, 0x1E1E1E);
  lv_obj_add_event_cb(wifiBackBtn, uiCloseConfigWifiSubmenuEventCb, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* wifiBackLabel = lv_label_create(wifiBackBtn);
  lv_label_set_text(wifiBackLabel, "Back");
  lv_obj_center(wifiBackLabel);

  lv_obj_t* wifiSaveBtn = lv_btn_create(uiConfigWifiOverlay);
  lv_obj_set_size(wifiSaveBtn, 62, 30);
  lv_obj_align(wifiSaveBtn, LV_ALIGN_TOP_RIGHT, 0, 0);
  uiStyleLauncherButton(wifiSaveBtn, 0x2D6A50, 0x0A1612);
  lv_obj_add_event_cb(wifiSaveBtn, uiSaveConfigWifiButtonEventCb, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* wifiSaveLabel = lv_label_create(wifiSaveBtn);
  lv_label_set_text(wifiSaveLabel, "Save");
  lv_obj_center(wifiSaveLabel);

  lv_obj_t* wifiForgetBtn = lv_btn_create(uiConfigWifiOverlay);
  lv_obj_set_size(wifiForgetBtn, 88, 30);
  lv_obj_align(wifiForgetBtn, LV_ALIGN_TOP_MID, 0, 0);
  uiStyleLauncherButton(wifiForgetBtn, 0x7A2E2E, 0x280C0C);
  lv_obj_add_event_cb(wifiForgetBtn, uiForgetConfigWifiButtonEventCb, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* wifiForgetLabel = lv_label_create(wifiForgetBtn);
  lv_label_set_text(wifiForgetLabel, "Forget Wi-Fi");
  lv_obj_center(wifiForgetLabel);

  lv_obj_t* wifiConnectBtn = lv_btn_create(uiConfigWifiOverlay);
  lv_obj_set_size(wifiConnectBtn, SCREEN_WIDTH - 12, 34);
  lv_obj_align(wifiConnectBtn, LV_ALIGN_TOP_MID, 0, 36);
  uiStyleLauncherButton(wifiConnectBtn, 0x2A6683, 0x09131E);
  lv_obj_add_event_cb(wifiConnectBtn, uiConnectConfigWifiButtonEventCb, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* wifiConnectLabel = lv_label_create(wifiConnectBtn);
  lv_label_set_text(wifiConnectLabel, "Save + Connect");
  lv_obj_center(wifiConnectLabel);

  uiLabelConfigWifiStatus = lv_label_create(uiConfigWifiOverlay);
  lv_label_set_text(uiLabelConfigWifiStatus, "Enter Wi-Fi SSID and password");
  lv_label_set_long_mode(uiLabelConfigWifiStatus, LV_LABEL_LONG_DOT);
  lv_obj_set_width(uiLabelConfigWifiStatus, SCREEN_WIDTH - 12);
  lv_obj_align(uiLabelConfigWifiStatus, LV_ALIGN_TOP_LEFT, 0, 72);
  lv_obj_set_style_text_color(uiLabelConfigWifiStatus, lv_color_hex(0x9FB3CF), LV_PART_MAIN);

  lv_obj_t* wifiSsidLabel = lv_label_create(uiConfigWifiOverlay);
  lv_label_set_text(wifiSsidLabel, "SSID");
  lv_obj_set_style_text_color(wifiSsidLabel, lv_color_hex(0xBFD7EA), LV_PART_MAIN);
  lv_obj_align(wifiSsidLabel, LV_ALIGN_TOP_LEFT, 0, 90);

  uiTaConfigWifiSsid = lv_textarea_create(uiConfigWifiOverlay);
  lv_obj_set_size(uiTaConfigWifiSsid, SCREEN_WIDTH - 12, 34);
  lv_obj_align(uiTaConfigWifiSsid, LV_ALIGN_TOP_LEFT, 0, 104);
  lv_textarea_set_one_line(uiTaConfigWifiSsid, true);
  lv_textarea_set_max_length(uiTaConfigWifiSsid, 64);
  lv_textarea_set_placeholder_text(uiTaConfigWifiSsid, "Network name");
  lv_obj_set_style_radius(uiTaConfigWifiSsid, 8, LV_PART_MAIN);
  lv_obj_set_style_bg_color(uiTaConfigWifiSsid, lv_color_hex(0x000000), LV_PART_MAIN);
  lv_obj_set_style_text_color(uiTaConfigWifiSsid, lv_color_hex(0xEAF2FF), LV_PART_MAIN);
  lv_obj_add_event_cb(uiTaConfigWifiSsid, uiConfigWifiFieldEventCb, LV_EVENT_ALL, nullptr);

  lv_obj_t* wifiPasswordLabel = lv_label_create(uiConfigWifiOverlay);
  lv_label_set_text(wifiPasswordLabel, "Password");
  lv_obj_set_style_text_color(wifiPasswordLabel, lv_color_hex(0xBFD7EA), LV_PART_MAIN);
  lv_obj_align(wifiPasswordLabel, LV_ALIGN_TOP_LEFT, 0, 140);

  uiTaConfigWifiPassword = lv_textarea_create(uiConfigWifiOverlay);
  lv_obj_set_size(uiTaConfigWifiPassword, SCREEN_WIDTH - 12, 34);
  lv_obj_align(uiTaConfigWifiPassword, LV_ALIGN_TOP_LEFT, 0, 154);
  lv_textarea_set_one_line(uiTaConfigWifiPassword, true);
  lv_textarea_set_max_length(uiTaConfigWifiPassword, 64);
  lv_textarea_set_password_mode(uiTaConfigWifiPassword, true);
  lv_textarea_set_placeholder_text(uiTaConfigWifiPassword, "Network password");
  lv_obj_set_style_radius(uiTaConfigWifiPassword, 8, LV_PART_MAIN);
  lv_obj_set_style_bg_color(uiTaConfigWifiPassword, lv_color_hex(0x000000), LV_PART_MAIN);
  lv_obj_set_style_text_color(uiTaConfigWifiPassword, lv_color_hex(0xEAF2FF), LV_PART_MAIN);
  lv_obj_add_event_cb(uiTaConfigWifiPassword, uiConfigWifiFieldEventCb, LV_EVENT_ALL, nullptr);

  uiBtnConfigWifiScan = lv_btn_create(uiConfigWifiOverlay);
  lv_obj_set_size(uiBtnConfigWifiScan, SCREEN_WIDTH - 12, 26);
  lv_obj_align(uiBtnConfigWifiScan, LV_ALIGN_TOP_MID, 0, 190);
  uiStyleLauncherButton(uiBtnConfigWifiScan, 0x4EA7DB, 0x09131E);
  lv_obj_add_event_cb(uiBtnConfigWifiScan, uiScanConfigWifiButtonEventCb, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* wifiScanLabel = lv_label_create(uiBtnConfigWifiScan);
  lv_label_set_text(wifiScanLabel, "Scan APs");
  lv_obj_center(wifiScanLabel);

  uiPanelConfigWifiApList = lv_obj_create(uiConfigWifiOverlay);
  lv_obj_set_size(uiPanelConfigWifiApList, SCREEN_WIDTH - 12, 92);
  lv_obj_align(uiPanelConfigWifiApList, LV_ALIGN_TOP_MID, 0, 220);
  uiStylePanel(uiPanelConfigWifiApList, 0x000000, 0x222222);
  lv_obj_set_style_radius(uiPanelConfigWifiApList, 8, LV_PART_MAIN);
  lv_obj_set_style_pad_all(uiPanelConfigWifiApList, 2, LV_PART_MAIN);
  lv_obj_set_scrollbar_mode(uiPanelConfigWifiApList, LV_SCROLLBAR_MODE_OFF);
  lv_obj_clear_flag(uiPanelConfigWifiApList, LV_OBJ_FLAG_SCROLLABLE);

  for (uint8_t i = 0; i < UI_WIFI_SCAN_RESULT_MAX; ++i) {
    uiBtnConfigWifiApList[i] = lv_btn_create(uiPanelConfigWifiApList);
    lv_obj_set_size(uiBtnConfigWifiApList[i], SCREEN_WIDTH - 20, 28);
    lv_obj_align(uiBtnConfigWifiApList[i], LV_ALIGN_TOP_MID, 0, 2 + (i * 30));
    uiStyleLauncherButton(uiBtnConfigWifiApList[i], 0x2A6683, 0x0A1620);
    lv_obj_add_event_cb(
        uiBtnConfigWifiApList[i],
        uiSelectConfigWifiApEventCb,
        LV_EVENT_CLICKED,
        reinterpret_cast<void*>(static_cast<uintptr_t>(i)));

    uiLabelConfigWifiApList[i] = lv_label_create(uiBtnConfigWifiApList[i]);
    lv_label_set_long_mode(uiLabelConfigWifiApList[i], LV_LABEL_LONG_DOT);
    lv_obj_set_width(uiLabelConfigWifiApList[i], SCREEN_WIDTH - 34);
    lv_obj_set_style_text_align(uiLabelConfigWifiApList[i], LV_TEXT_ALIGN_LEFT, LV_PART_MAIN);
    lv_obj_align(uiLabelConfigWifiApList[i], LV_ALIGN_LEFT_MID, 2, 0);
  }

  uiKbConfigWifi = lv_keyboard_create(uiConfigWifiOverlay);
  lv_obj_set_size(uiKbConfigWifi, SCREEN_WIDTH, UI_WIFI_KEYBOARD_HEIGHT);
  lv_obj_align(uiKbConfigWifi, LV_ALIGN_BOTTOM_MID, 0, 0);
  lv_obj_set_style_bg_color(uiKbConfigWifi, lv_color_hex(0x000000), LV_PART_MAIN);
  lv_obj_set_style_text_color(uiKbConfigWifi, lv_color_hex(0xEAF2FF), LV_PART_MAIN);
  lv_keyboard_set_popovers(uiKbConfigWifi, true);
  lv_keyboard_set_mode(uiKbConfigWifi, LV_KEYBOARD_MODE_TEXT_LOWER);
  lv_keyboard_set_textarea(uiKbConfigWifi, nullptr);
  lv_obj_add_flag(uiKbConfigWifi, LV_OBJ_FLAG_HIDDEN);
  lv_obj_add_event_cb(uiKbConfigWifi, uiConfigWifiKeyboardEventCb, LV_EVENT_ALL, nullptr);
  uiRenderConfigWifiApList();

  uiBuildSubmenuHeader(tabAssistant, "Assistant");
  lv_obj_t* assistantPanel = lv_obj_create(tabAssistant);
  lv_obj_set_size(assistantPanel, SCREEN_WIDTH - 12, UI_CONTENT_HEIGHT - 46);
  lv_obj_align(assistantPanel, LV_ALIGN_TOP_MID, 0, 40);
  uiStylePanel(assistantPanel, 0x060A11, 0x17283B);
  lv_obj_set_style_pad_all(assistantPanel, 8, LV_PART_MAIN);
  lv_obj_set_scrollbar_mode(assistantPanel, LV_SCROLLBAR_MODE_OFF);
  lv_obj_clear_flag(assistantPanel, LV_OBJ_FLAG_SCROLLABLE);

  uiLabelAssistantState = lv_label_create(assistantPanel);
  lv_label_set_text(uiLabelAssistantState, "State: Booting");
  lv_obj_set_width(uiLabelAssistantState, SCREEN_WIDTH - 30);
  lv_obj_align(uiLabelAssistantState, LV_ALIGN_TOP_LEFT, 0, 0);

  uiLabelAssistantDetail = lv_label_create(assistantPanel);
  lv_label_set_text(uiLabelAssistantDetail, "Starting...");
  lv_obj_set_width(uiLabelAssistantDetail, SCREEN_WIDTH - 30);
  lv_obj_align(uiLabelAssistantDetail, LV_ALIGN_TOP_LEFT, 0, 24);
  lv_label_set_long_mode(uiLabelAssistantDetail, LV_LABEL_LONG_DOT);
  lv_obj_set_height(uiLabelAssistantDetail, 24);

  uiLabelAssistantWifi = lv_label_create(assistantPanel);
  lv_label_set_text(uiLabelAssistantWifi, "Wi-Fi: offline");
  lv_obj_set_width(uiLabelAssistantWifi, SCREEN_WIDTH - 30);
  lv_obj_align(uiLabelAssistantWifi, LV_ALIGN_TOP_LEFT, 0, 52);
  lv_label_set_long_mode(uiLabelAssistantWifi, LV_LABEL_LONG_DOT);

  uiLabelAssistantMic = lv_label_create(assistantPanel);
  lv_label_set_text(uiLabelAssistantMic, "Mic: idle");
  lv_obj_set_width(uiLabelAssistantMic, SCREEN_WIDTH - 30);
  lv_obj_align(uiLabelAssistantMic, LV_ALIGN_TOP_LEFT, 0, 76);
  lv_label_set_long_mode(uiLabelAssistantMic, LV_LABEL_LONG_DOT);

  uiLabelAssistantHint = lv_label_create(assistantPanel);
  lv_label_set_text(uiLabelAssistantHint, "Tap Talk from Home or Actions");
  lv_obj_set_width(uiLabelAssistantHint, SCREEN_WIDTH - 30);
  lv_obj_align(uiLabelAssistantHint, LV_ALIGN_TOP_LEFT, 0, 100);
  lv_label_set_long_mode(uiLabelAssistantHint, LV_LABEL_LONG_DOT);
  lv_obj_set_height(uiLabelAssistantHint, 22);
  lv_obj_set_style_text_color(uiLabelAssistantHint, lv_color_hex(0x94A3B8), LV_PART_MAIN);

  uiLabelAssistantYou = lv_label_create(assistantPanel);
  lv_label_set_text(uiLabelAssistantYou, "You: (none)");
  lv_obj_set_width(uiLabelAssistantYou, SCREEN_WIDTH - 30);
  lv_obj_align(uiLabelAssistantYou, LV_ALIGN_TOP_LEFT, 0, 128);
  lv_label_set_long_mode(uiLabelAssistantYou, LV_LABEL_LONG_DOT);
  lv_obj_set_height(uiLabelAssistantYou, 22);
  lv_obj_set_style_text_color(uiLabelAssistantYou, lv_color_hex(0xBFDBFE), LV_PART_MAIN);

  uiLabelAssistantReply = lv_label_create(assistantPanel);
  lv_label_set_text(uiLabelAssistantReply, "Assistant: (none)");
  lv_obj_set_width(uiLabelAssistantReply, SCREEN_WIDTH - 30);
  lv_obj_align(uiLabelAssistantReply, LV_ALIGN_TOP_LEFT, 0, 156);
  lv_label_set_long_mode(uiLabelAssistantReply, LV_LABEL_LONG_DOT);
  lv_obj_set_height(uiLabelAssistantReply, 36);
  lv_obj_set_style_text_color(uiLabelAssistantReply, lv_color_hex(0xA7F3D0), LV_PART_MAIN);

  uiBuildSubmenuHeader(tabControls, "Actions");
  lv_obj_t* controlsPanel = lv_obj_create(tabControls);
  lv_obj_set_size(controlsPanel, SCREEN_WIDTH - 12, UI_CONTENT_HEIGHT - 46);
  lv_obj_align(controlsPanel, LV_ALIGN_TOP_MID, 0, 40);
  uiStylePanel(controlsPanel, 0x060B12, 0x17283B);
  lv_obj_set_style_pad_all(controlsPanel, 8, LV_PART_MAIN);
  lv_obj_set_scrollbar_mode(controlsPanel, LV_SCROLLBAR_MODE_OFF);
  lv_obj_clear_flag(controlsPanel, LV_OBJ_FLAG_SCROLLABLE);

  uiBtnControlCapture = lv_btn_create(controlsPanel);
  lv_obj_set_size(uiBtnControlCapture, 104, 78);
  lv_obj_align(uiBtnControlCapture, LV_ALIGN_TOP_LEFT, 0, 0);
  uiApplyTalkButtonVisual(uiBtnControlCapture, nullptr, false);
  lv_obj_add_event_cb(uiBtnControlCapture, uiCaptureButtonEventCb, LV_EVENT_CLICKED, nullptr);
  uiLabelControlCapture = lv_label_create(uiBtnControlCapture);
  lv_label_set_text(uiLabelControlCapture, "Talk");
  lv_obj_center(uiLabelControlCapture);

  uiBtnControlRepeat = lv_btn_create(controlsPanel);
  lv_obj_set_size(uiBtnControlRepeat, 104, 78);
  lv_obj_align(uiBtnControlRepeat, LV_ALIGN_TOP_RIGHT, 0, 0);
  uiStyleLauncherButton(uiBtnControlRepeat, 0x2D6A5F, 0x0B1714);
  lv_obj_add_event_cb(uiBtnControlRepeat, uiRepeatButtonEventCb, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* repeatLabel = lv_label_create(uiBtnControlRepeat);
  lv_label_set_text(repeatLabel, "Say Again");
  lv_obj_center(repeatLabel);

  uiBtnControlWifi = lv_btn_create(controlsPanel);
  lv_obj_set_size(uiBtnControlWifi, 104, 78);
  lv_obj_align(uiBtnControlWifi, LV_ALIGN_TOP_LEFT, 0, 88);
  uiStyleLauncherButton(uiBtnControlWifi, 0x70562C, 0x171108);
  lv_obj_add_event_cb(uiBtnControlWifi, uiWifiRetryButtonEventCb, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* wifiLabel = lv_label_create(uiBtnControlWifi);
  lv_label_set_text(wifiLabel, "Reconnect");
  lv_obj_center(wifiLabel);

  uiBtnControlRecover = lv_btn_create(controlsPanel);
  lv_obj_set_size(uiBtnControlRecover, 104, 78);
  lv_obj_align(uiBtnControlRecover, LV_ALIGN_TOP_RIGHT, 0, 88);
  uiStyleLauncherButton(uiBtnControlRecover, 0xA24D5A, 0x250F16);
  lv_obj_add_event_cb(uiBtnControlRecover, uiRecoverAudioButtonEventCb, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* recoverLabel = lv_label_create(uiBtnControlRecover);
  lv_label_set_text(recoverLabel, "Fix Audio");
  lv_obj_center(recoverLabel);

  uiLabelControlsStatus = lv_label_create(controlsPanel);
  lv_label_set_text(uiLabelControlsStatus, "Ready. Tap Talk.");
  lv_obj_set_width(uiLabelControlsStatus, SCREEN_WIDTH - 30);
  lv_obj_align(uiLabelControlsStatus, LV_ALIGN_BOTTOM_LEFT, 0, -6);
  lv_label_set_long_mode(uiLabelControlsStatus, LV_LABEL_LONG_DOT);
  lv_obj_set_height(uiLabelControlsStatus, 20);
  lv_obj_set_style_text_color(uiLabelControlsStatus, lv_color_hex(0x9FB3CF), LV_PART_MAIN);

  uiBuildSubmenuHeader(tabRecorder, "Transcribe");
  lv_obj_t* recorderPanel = lv_obj_create(tabRecorder);
  lv_obj_set_size(recorderPanel, SCREEN_WIDTH - 12, UI_CONTENT_HEIGHT - 46);
  lv_obj_align(recorderPanel, LV_ALIGN_TOP_MID, 0, 40);
  uiStylePanel(recorderPanel, 0x000000, 0x222222);
  lv_obj_set_style_pad_all(recorderPanel, 8, LV_PART_MAIN);
  lv_obj_set_scrollbar_mode(recorderPanel, LV_SCROLLBAR_MODE_OFF);
  lv_obj_clear_flag(recorderPanel, LV_OBJ_FLAG_SCROLLABLE);

  uiLabelRecorderStatus = lv_label_create(recorderPanel);
  lv_label_set_text(uiLabelRecorderStatus, "Select WAV file or record new audio");
  lv_obj_set_width(uiLabelRecorderStatus, SCREEN_WIDTH - 30);
  lv_obj_align(uiLabelRecorderStatus, LV_ALIGN_TOP_LEFT, 0, 0);
  lv_label_set_long_mode(uiLabelRecorderStatus, LV_LABEL_LONG_DOT);
  lv_obj_set_style_text_color(uiLabelRecorderStatus, lv_color_hex(0x9FB3CF), LV_PART_MAIN);

  uiBtnRecorderToggle = lv_btn_create(recorderPanel);
  lv_obj_set_size(uiBtnRecorderToggle, SCREEN_WIDTH - 30, 54);
  lv_obj_align(uiBtnRecorderToggle, LV_ALIGN_TOP_LEFT, 0, 24);
  uiStyleLauncherButton(uiBtnRecorderToggle, 0x00AAFF, 0x001A30);
  lv_obj_add_event_cb(uiBtnRecorderToggle, uiRecorderToggleButtonEventCb, LV_EVENT_CLICKED, nullptr);
  uiLabelRecorderToggle = lv_label_create(uiBtnRecorderToggle);
  lv_label_set_text(uiLabelRecorderToggle, "Start Recording");
  lv_obj_center(uiLabelRecorderToggle);

  uiLabelRecorderSelected = lv_label_create(recorderPanel);
  lv_label_set_text(uiLabelRecorderSelected, "Selected: (none)");
  lv_obj_set_width(uiLabelRecorderSelected, SCREEN_WIDTH - 30);
  lv_obj_align(uiLabelRecorderSelected, LV_ALIGN_TOP_LEFT, 0, 84);
  lv_label_set_long_mode(uiLabelRecorderSelected, LV_LABEL_LONG_DOT);
  lv_obj_set_style_text_color(uiLabelRecorderSelected, lv_color_hex(0xBFD7EA), LV_PART_MAIN);

  uiLabelRecorderList = lv_label_create(recorderPanel);
  lv_label_set_text(uiLabelRecorderList, "No files loaded");
  lv_obj_set_width(uiLabelRecorderList, SCREEN_WIDTH - 30);
  lv_obj_set_height(uiLabelRecorderList, 62);
  lv_obj_align(uiLabelRecorderList, LV_ALIGN_TOP_LEFT, 0, 106);
  lv_label_set_long_mode(uiLabelRecorderList, LV_LABEL_LONG_WRAP);
  lv_obj_set_style_text_color(uiLabelRecorderList, lv_color_hex(0xD0D7DE), LV_PART_MAIN);

  const lv_coord_t recBtnW = 48;
  const lv_coord_t recBtnH = 28;
  const lv_coord_t recBtnGap = 6;
  const lv_coord_t recBtnY = 170;
  uiBtnRecorderPrev = lv_btn_create(recorderPanel);
  lv_obj_set_size(uiBtnRecorderPrev, recBtnW, recBtnH);
  lv_obj_align(uiBtnRecorderPrev, LV_ALIGN_TOP_LEFT, 0, recBtnY);
  uiStyleLauncherButton(uiBtnRecorderPrev, 0x3D8DBC, 0x111111);
  lv_obj_add_event_cb(uiBtnRecorderPrev, uiRecorderPrevButtonEventCb, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* recorderPrevLabel = lv_label_create(uiBtnRecorderPrev);
  lv_label_set_text(recorderPrevLabel, "Prev");
  lv_obj_center(recorderPrevLabel);

  uiBtnRecorderNext = lv_btn_create(recorderPanel);
  lv_obj_set_size(uiBtnRecorderNext, recBtnW, recBtnH);
  lv_obj_align(uiBtnRecorderNext, LV_ALIGN_TOP_LEFT, recBtnW + recBtnGap, recBtnY);
  uiStyleLauncherButton(uiBtnRecorderNext, 0x3D8DBC, 0x111111);
  lv_obj_add_event_cb(uiBtnRecorderNext, uiRecorderNextButtonEventCb, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* recorderNextLabel = lv_label_create(uiBtnRecorderNext);
  lv_label_set_text(recorderNextLabel, "Next");
  lv_obj_center(recorderNextLabel);

  uiBtnRecorderRefresh = lv_btn_create(recorderPanel);
  lv_obj_set_size(uiBtnRecorderRefresh, recBtnW, recBtnH);
  lv_obj_align(
      uiBtnRecorderRefresh,
      LV_ALIGN_TOP_LEFT,
      (recBtnW + recBtnGap) * 2,
      recBtnY);
  uiStyleLauncherButton(uiBtnRecorderRefresh, 0x3D8DBC, 0x111111);
  lv_obj_add_event_cb(uiBtnRecorderRefresh, uiRecorderRefreshButtonEventCb, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* recorderRefreshLabel = lv_label_create(uiBtnRecorderRefresh);
  lv_label_set_text(recorderRefreshLabel, "Scan");
  lv_obj_center(recorderRefreshLabel);

  uiBtnRecorderTranscribe = lv_btn_create(recorderPanel);
  lv_obj_set_size(uiBtnRecorderTranscribe, recBtnW, recBtnH);
  lv_obj_align(
      uiBtnRecorderTranscribe,
      LV_ALIGN_TOP_LEFT,
      (recBtnW + recBtnGap) * 3,
      recBtnY);
  uiStyleLauncherButton(uiBtnRecorderTranscribe, 0x2D6A50, 0x0A1612);
  lv_obj_add_event_cb(uiBtnRecorderTranscribe, uiRecorderTranscribeButtonEventCb, LV_EVENT_CLICKED, nullptr);
  lv_obj_t* recorderTranscribeLabel = lv_label_create(uiBtnRecorderTranscribe);
  lv_label_set_text(recorderTranscribeLabel, "STT");
  lv_obj_center(recorderTranscribeLabel);

  uiBuildSubmenuHeader(tabDiagnostics, "System");
  lv_obj_t* diagPanel = lv_obj_create(tabDiagnostics);
  lv_obj_set_size(diagPanel, SCREEN_WIDTH - 12, UI_CONTENT_HEIGHT - 46);
  lv_obj_align(diagPanel, LV_ALIGN_TOP_MID, 0, 40);
  uiStylePanel(diagPanel, 0x06080C, 0x2A2216);
  lv_obj_set_style_pad_all(diagPanel, 8, LV_PART_MAIN);
  lv_obj_set_scrollbar_mode(diagPanel, LV_SCROLLBAR_MODE_OFF);
  lv_obj_clear_flag(diagPanel, LV_OBJ_FLAG_SCROLLABLE);

  uiLabelDiagnosticsRun = lv_label_create(diagPanel);
  lv_label_set_text(uiLabelDiagnosticsRun, "Last run: (none)");
  lv_obj_set_width(uiLabelDiagnosticsRun, SCREEN_WIDTH - 30);
  lv_obj_align(uiLabelDiagnosticsRun, LV_ALIGN_TOP_LEFT, 0, 0);

  uiLabelDiagnosticsStageA = lv_label_create(diagPanel);
  lv_label_set_text(uiLabelDiagnosticsStageA, "L - | STT - | AI -");
  lv_obj_set_width(uiLabelDiagnosticsStageA, SCREEN_WIDTH - 30);
  lv_obj_align(uiLabelDiagnosticsStageA, LV_ALIGN_TOP_LEFT, 0, 24);

  uiLabelDiagnosticsStageB = lv_label_create(diagPanel);
  lv_label_set_text(uiLabelDiagnosticsStageB, "TU - | TP - | OK 0 | ER 0");
  lv_obj_set_width(uiLabelDiagnosticsStageB, SCREEN_WIDTH - 30);
  lv_obj_align(uiLabelDiagnosticsStageB, LV_ALIGN_TOP_LEFT, 0, 48);

  uiLabelDiagnosticsMic = lv_label_create(diagPanel);
  lv_label_set_text(uiLabelDiagnosticsMic, "Mic: pending");
  lv_obj_set_width(uiLabelDiagnosticsMic, SCREEN_WIDTH - 30);
  lv_obj_align(uiLabelDiagnosticsMic, LV_ALIGN_TOP_LEFT, 0, 78);
  lv_obj_set_style_text_color(uiLabelDiagnosticsMic, lv_color_hex(0xA5F3FC), LV_PART_MAIN);

  uiLabelDiagnosticsRuntime = lv_label_create(diagPanel);
  lv_label_set_text(uiLabelDiagnosticsRuntime, "Heap: pending");
  lv_obj_set_width(uiLabelDiagnosticsRuntime, SCREEN_WIDTH - 30);
  lv_obj_align(uiLabelDiagnosticsRuntime, LV_ALIGN_TOP_LEFT, 0, 106);
  lv_label_set_long_mode(uiLabelDiagnosticsRuntime, LV_LABEL_LONG_WRAP);
  lv_obj_set_style_text_color(uiLabelDiagnosticsRuntime, lv_color_hex(0x9FB3CF), LV_PART_MAIN);

  uiBtnDiagnosticsTouchMap = lv_btn_create(diagPanel);
  lv_obj_set_size(uiBtnDiagnosticsTouchMap, SCREEN_WIDTH - 30, 36);
  lv_obj_align(uiBtnDiagnosticsTouchMap, LV_ALIGN_TOP_LEFT, 0, 144);
  uiStyleLauncherButton(uiBtnDiagnosticsTouchMap, 0x2A6683, 0x09131E);
  lv_obj_add_event_cb(
      uiBtnDiagnosticsTouchMap,
      uiTouchCycleMapButtonEventCb,
      LV_EVENT_CLICKED,
      nullptr);
  uiLabelDiagnosticsTouchMap = lv_label_create(uiBtnDiagnosticsTouchMap);
  lv_label_set_text(uiLabelDiagnosticsTouchMap, "Touch Map 1/2");
  lv_label_set_long_mode(uiLabelDiagnosticsTouchMap, LV_LABEL_LONG_DOT);
  lv_obj_set_width(uiLabelDiagnosticsTouchMap, SCREEN_WIDTH - 44);
  lv_obj_set_style_text_align(uiLabelDiagnosticsTouchMap, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
  lv_obj_center(uiLabelDiagnosticsTouchMap);

  uiBuildSubmenuHeader(tabLogs, "History");
  lv_obj_t* logsPanel = lv_obj_create(tabLogs);
  lv_obj_set_size(logsPanel, SCREEN_WIDTH - 12, UI_CONTENT_HEIGHT - 46);
  lv_obj_align(logsPanel, LV_ALIGN_TOP_MID, 0, 40);
  uiStylePanel(logsPanel, 0x060A13, 0x1A2338);
  lv_obj_set_style_pad_all(logsPanel, 8, LV_PART_MAIN);
  lv_obj_set_scrollbar_mode(logsPanel, LV_SCROLLBAR_MODE_OFF);
  lv_obj_clear_flag(logsPanel, LV_OBJ_FLAG_SCROLLABLE);

  lv_obj_t* transcriptLabel = lv_label_create(logsPanel);
  lv_label_set_text(transcriptLabel, "Transcript");
  lv_obj_set_style_text_color(transcriptLabel, lv_color_hex(0xFDE68A), LV_PART_MAIN);
  lv_obj_align(transcriptLabel, LV_ALIGN_TOP_LEFT, 0, 0);

  uiTaTranscript = lv_textarea_create(logsPanel);
  lv_obj_set_size(uiTaTranscript, SCREEN_WIDTH - 30, 70);
  lv_obj_align(uiTaTranscript, LV_ALIGN_TOP_LEFT, 0, 18);
  lv_textarea_set_text(uiTaTranscript, "(none)");
  lv_obj_set_style_radius(uiTaTranscript, 8, LV_PART_MAIN);
  lv_obj_set_style_bg_color(uiTaTranscript, lv_color_hex(0x000000), LV_PART_MAIN);
  lv_obj_set_style_text_color(uiTaTranscript, lv_color_hex(0xEAF2FF), LV_PART_MAIN);
  lv_obj_clear_flag(uiTaTranscript, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_clear_flag(uiTaTranscript, LV_OBJ_FLAG_CLICK_FOCUSABLE);
  lv_obj_set_scrollbar_mode(uiTaTranscript, LV_SCROLLBAR_MODE_ACTIVE);

  lv_obj_t* replyLabel = lv_label_create(logsPanel);
  lv_label_set_text(replyLabel, "Reply");
  lv_obj_set_style_text_color(replyLabel, lv_color_hex(0xFDE68A), LV_PART_MAIN);
  lv_obj_align(replyLabel, LV_ALIGN_TOP_LEFT, 0, 94);

  uiTaReply = lv_textarea_create(logsPanel);
  lv_obj_set_size(uiTaReply, SCREEN_WIDTH - 30, 84);
  lv_obj_align(uiTaReply, LV_ALIGN_TOP_LEFT, 0, 112);
  lv_textarea_set_text(uiTaReply, "(none)");
  lv_obj_set_style_radius(uiTaReply, 8, LV_PART_MAIN);
  lv_obj_set_style_bg_color(uiTaReply, lv_color_hex(0x000000), LV_PART_MAIN);
  lv_obj_set_style_text_color(uiTaReply, lv_color_hex(0xEAF2FF), LV_PART_MAIN);
  lv_obj_clear_flag(uiTaReply, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_clear_flag(uiTaReply, LV_OBJ_FLAG_CLICK_FOCUSABLE);
  lv_obj_set_scrollbar_mode(uiTaReply, LV_SCROLLBAR_MODE_ACTIVE);

  lv_obj_move_foreground(uiStatusBar);
  lv_obj_move_foreground(uiBottomNavBar);

  uiCurrentTabIndex = UI_TAB_INDEX_LAUNCHER;
  uiNavHistoryDepth = 0;
  lv_tabview_set_act(uiTabview, uiCurrentTabIndex, LV_ANIM_OFF);
  uiSetControlsStatus("Ready. Tap Talk.");
}

void uiSampleBatteryStatus(uint32_t nowMs) {
  const uint32_t samplePeriodMs = 3000;
  if ((nowMs - uiBatteryLastSampleAtMs) < samplePeriodMs) {
    return;
  }
  uiBatteryLastSampleAtMs = nowMs;

  const int raw = analogRead(PIN_BAT_ADC);
  if (raw < 32) {
    uiBatteryValid = false;
    return;
  }

  const float adcVolts = (static_cast<float>(raw) / 4095.0f) * 3.3f;
  const float batteryVolts = adcVolts * 2.0f;
  const float normalized = (batteryVolts - 3.20f) / (4.20f - 3.20f);
  int percent = static_cast<int>(roundf(normalized * 100.0f));
  if (percent < 0) {
    percent = 0;
  } else if (percent > 100) {
    percent = 100;
  }

  uiBatteryValid = true;
  uiBatteryPercent = static_cast<uint16_t>(percent);
  uiBatteryVoltage = batteryVolts;
}

void uiUpdateStatus(uint32_t nowMs) {
  const uint32_t stateAgeSec = (nowMs - stateEnteredAtMs) / 1000;
  const bool busy =
      state == AssistantState::Listening ||
      state == AssistantState::Transcribing ||
      state == AssistantState::Thinking ||
      state == AssistantState::Speaking;
  uiSampleBatteryStatus(nowMs);

  String wifiLine;
  if (WiFi.status() == WL_CONNECTED) {
    wifiLine = clipText(String("Wi-Fi: ") + WiFi.SSID() + "  " + String(WiFi.RSSI()) + " dBm", 48);
  } else if (wifiReconnectPending) {
    int32_t waitMs = static_cast<int32_t>(wifiNextRetryAtMs - nowMs);
    if (waitMs < 0) {
      waitMs = 0;
    }
    wifiLine = String("Wi-Fi retry in ") + String((waitMs + 999) / 1000) + "s";
  } else {
    wifiLine = "Wi-Fi: disconnected";
  }

  if (uiLabelStatusTime) {
    char timeBuf[12] = "--:--";
    lv_color_t timeColor = lv_color_hex(0x94A3B8);
    const time_t nowSec = time(nullptr);
    if (nowSec > 1700000000) {
      struct tm localTm;
      if (localtime_r(&nowSec, &localTm) != nullptr) {
        if (strftime(timeBuf, sizeof(timeBuf), "%I:%M %p", &localTm) > 0) {
          if (timeBuf[0] == '0') {
            memmove(timeBuf, timeBuf + 1, strlen(timeBuf));
          }
          timeColor = lv_color_hex(0xE2E8F0);
        }
      }
    }
    lv_label_set_text(uiLabelStatusTime, timeBuf);
    lv_obj_set_style_text_color(uiLabelStatusTime, timeColor, LV_PART_MAIN);
  }

  if (uiLabelStatusBattery) {
    const char* batteryIcon = LV_SYMBOL_BATTERY_EMPTY;
    lv_color_t batteryColor = lv_color_hex(0x94A3B8);
    if (uiBatteryValid) {
      if (uiBatteryPercent >= 88) {
        batteryIcon = LV_SYMBOL_BATTERY_FULL;
      } else if (uiBatteryPercent >= 62) {
        batteryIcon = LV_SYMBOL_BATTERY_3;
      } else if (uiBatteryPercent >= 36) {
        batteryIcon = LV_SYMBOL_BATTERY_2;
      } else if (uiBatteryPercent >= 15) {
        batteryIcon = LV_SYMBOL_BATTERY_1;
      } else {
        batteryIcon = LV_SYMBOL_BATTERY_EMPTY;
      }
      if (uiBatteryPercent >= 60) {
        batteryColor = lv_color_hex(0x86EFAC);
      } else if (uiBatteryPercent >= 30) {
        batteryColor = lv_color_hex(0xFDE68A);
      } else {
        batteryColor = lv_color_hex(0xFCA5A5);
      }
    }
    lv_label_set_text(uiLabelStatusBattery, batteryIcon);
    lv_obj_set_style_text_color(uiLabelStatusBattery, batteryColor, LV_PART_MAIN);
  }

  if (uiLabelStatusWifi) {
    const char* wifiIcon = LV_SYMBOL_WIFI;
    lv_color_t wifiColor = lv_color_hex(0xFCA5A5);
    if (WiFi.status() == WL_CONNECTED) {
      wifiColor = lv_color_hex(0x86EFAC);
    } else if (wifiReconnectPending) {
      wifiIcon = LV_SYMBOL_REFRESH;
      wifiColor = lv_color_hex(0xFCD34D);
    }
    lv_label_set_text(uiLabelStatusWifi, wifiIcon);
    lv_obj_set_style_text_color(uiLabelStatusWifi, wifiColor, LV_PART_MAIN);
  }

  if (uiLabelStatusSync) {
    const char* syncIcon = LV_SYMBOL_REFRESH;
    lv_color_t syncColor = lv_color_hex(0x94A3B8);
    if (uiSyncTodoInProgress && uiSyncCalendarInProgress) {
      syncColor = lv_color_hex(0x7DD3FC);
    } else if (uiSyncTodoInProgress) {
      syncColor = lv_color_hex(0x7DD3FC);
    } else if (uiSyncCalendarInProgress) {
      syncColor = lv_color_hex(0x7DD3FC);
    } else if (uiLastSyncCompletedAtMs > 0 && (nowMs - uiLastSyncCompletedAtMs) < 1800) {
      syncIcon = LV_SYMBOL_OK;
      syncColor = lv_color_hex(0x86EFAC);
    }
    lv_label_set_text(uiLabelStatusSync, syncIcon);
    lv_obj_set_style_text_color(uiLabelStatusSync, syncColor, LV_PART_MAIN);
  }

  if (uiLabelStatusVoice) {
    const char* voiceIcon = LV_SYMBOL_AUDIO;
    lv_color_t voiceColor = lv_color_hex(0x94A3B8);
    const bool wakeRecent = localWakeTriggerAtMs > 0 && (nowMs - localWakeTriggerAtMs) < 2400;
    if (!audioReady) {
      voiceIcon = LV_SYMBOL_WARNING;
      voiceColor = lv_color_hex(0xFCA5A5);
    } else if (state == AssistantState::Error) {
      voiceIcon = LV_SYMBOL_WARNING;
      voiceColor = lv_color_hex(0xFCA5A5);
    } else if (state == AssistantState::Listening) {
      voiceIcon = LV_SYMBOL_AUDIO;
      voiceColor = lv_color_hex(0xF59E0B);
    } else if (localWakeTriggerPending || wakeRecent) {
      voiceIcon = LV_SYMBOL_BELL;
      voiceColor = lv_color_hex(0xFBBF24);
    } else if (state == AssistantState::Transcribing ||
               state == AssistantState::Thinking ||
               state == AssistantState::Speaking) {
      voiceIcon = LV_SYMBOL_LOOP;
      voiceColor = lv_color_hex(0xC4B5FD);
    } else if (handsFreeEnabled && localWakeEnabled) {
      voiceIcon = localWakeReady ? LV_SYMBOL_AUDIO : LV_SYMBOL_REFRESH;
      voiceColor = localWakeReady ? lv_color_hex(0x86EFAC) : lv_color_hex(0x94A3B8);
    } else {
      voiceIcon = LV_SYMBOL_MUTE;
      voiceColor = lv_color_hex(0x94A3B8);
    }
    lv_label_set_text(uiLabelStatusVoice, voiceIcon);
    lv_obj_set_style_text_color(uiLabelStatusVoice, voiceColor, LV_PART_MAIN);
  }

  if (uiBtnNavBack) {
    const bool hasBackTarget = uiNavHistoryDepth > 0 || uiCurrentTabIndex != UI_TAB_INDEX_LAUNCHER;
    if (hasBackTarget) {
      lv_obj_clear_state(uiBtnNavBack, LV_STATE_DISABLED);
    } else {
      lv_obj_add_state(uiBtnNavBack, LV_STATE_DISABLED);
    }
  }

  const bool tabLauncherActive = uiCurrentTabIndex == UI_TAB_INDEX_LAUNCHER;
  const bool tabNotesActive = uiCurrentTabIndex == UI_TAB_INDEX_NOTES;
  const bool tabConfigActive = uiCurrentTabIndex == UI_TAB_INDEX_CONFIG;
  const bool tabAssistantActive = uiCurrentTabIndex == UI_TAB_INDEX_ASSISTANT;
  const bool tabControlsActive = uiCurrentTabIndex == UI_TAB_INDEX_CONTROLS;
  const bool tabDiagnosticsActive = uiCurrentTabIndex == UI_TAB_INDEX_DIAGNOSTICS;
  const bool tabLogsActive = uiCurrentTabIndex == UI_TAB_INDEX_LOGS;
  const bool tabRecorderActive = uiCurrentTabIndex == UI_TAB_INDEX_RECORDER;

  const String launcherStateLine = String("State: ") + stateName(state);
  const String assistantStateLine = String("State: ") + stateName(state) + "  " + stateAgeSec + "s";
  const bool stopMode = busy && !sdRecorderActive;

  if (tabLauncherActive && uiBtnLauncherTalk) {
    uiApplyTalkButtonVisual(uiBtnLauncherTalk, uiLabelLauncherTalk, stopMode);
  }
  if (tabControlsActive && uiBtnControlCapture) {
    uiApplyTalkButtonVisual(uiBtnControlCapture, uiLabelControlCapture, stopMode);
    lv_obj_clear_state(uiBtnControlCapture, LV_STATE_DISABLED);
  }

  if (tabLauncherActive && uiLabelLauncherState) {
    lv_label_set_text(uiLabelLauncherState, clipText(launcherStateLine, 48).c_str());
    lv_obj_set_style_text_color(uiLabelLauncherState, uiStateColor(state), LV_PART_MAIN);
  }
  if (tabLauncherActive && uiLabelLauncherWifi) {
    lv_label_set_text(uiLabelLauncherWifi, clipText(wifiLine, 48).c_str());
    lv_obj_set_style_text_color(
        uiLabelLauncherWifi,
        WiFi.status() == WL_CONNECTED ? lv_color_hex(0x86EFAC) : lv_color_hex(0xFCA5A5),
        LV_PART_MAIN);
  }
  if (tabLauncherActive && uiLabelLauncherHint) {
    String launcherHint = uiStateHint(state);
    if (stopMode && cycleCancelRequested) {
      launcherHint = "Stopping after current step...";
    } else if (state == AssistantState::Idle && WiFi.status() != WL_CONNECTED) {
      launcherHint = "Offline. Tap Reconnect in Actions.";
    }
    lv_label_set_text(uiLabelLauncherHint, clipText(launcherHint, 92).c_str());
    lv_obj_set_style_text_color(
        uiLabelLauncherHint,
        state == AssistantState::Error ? lv_color_hex(0xFCA5A5) : lv_color_hex(0x94A3B8),
        LV_PART_MAIN);
  }
  if (tabAssistantActive && uiLabelAssistantState) {
    lv_label_set_text(uiLabelAssistantState, clipText(assistantStateLine, 60).c_str());
    lv_obj_set_style_text_color(uiLabelAssistantState, uiStateColor(state), LV_PART_MAIN);
  }
  if (tabAssistantActive && uiLabelAssistantDetail) {
    lv_label_set_text(uiLabelAssistantDetail, clipText(String("Detail: ") + stateDetail, 110).c_str());
    lv_obj_set_style_text_color(
        uiLabelAssistantDetail,
        state == AssistantState::Error ? lv_color_hex(0xF87171) : lv_color_hex(0xCBD5E1),
        LV_PART_MAIN);
  }
  if (tabAssistantActive && uiLabelAssistantWifi) {
    lv_label_set_text(uiLabelAssistantWifi, clipText(wifiLine, 60).c_str());
    lv_obj_set_style_text_color(
        uiLabelAssistantWifi,
        WiFi.status() == WL_CONNECTED ? lv_color_hex(0x86EFAC) : lv_color_hex(0xFCA5A5),
        LV_PART_MAIN);
  }
  if (tabAssistantActive && uiLabelAssistantMic) {
    String micLine;
    if (state == AssistantState::Listening) {
      micLine =
          String("Mic live: ") +
          String(listeningCapturedMs / 1000.0f, 1) + "s  rms " + String(listeningFrameRms, 4) +
          "  pk " + String(listeningFramePeak, 4);
    } else {
      micLine =
          String("Last cap: ") +
          formatMsCompact(lastCaptureMs) +
          "  rms " + String(lastCaptureRms, 4) +
          "  pk " + String(lastCapturePeak, 4);
    }
    lv_label_set_text(uiLabelAssistantMic, clipText(micLine, 64).c_str());
    lv_obj_set_style_text_color(uiLabelAssistantMic, lv_color_hex(0xA5F3FC), LV_PART_MAIN);
  }
  if (tabAssistantActive && uiLabelAssistantHint) {
    String hint = String(uiStateHint(state));
    if (state == AssistantState::Idle) {
      hint += String(" | HF ") + (handsFreeEnabled ? "on" : "off");
    }
    if (stopMode && cycleCancelRequested) {
      hint = "Stop requested. Wrapping up current step...";
    }
    lv_label_set_text(uiLabelAssistantHint, clipText(hint, 84).c_str());
  }
  if (tabAssistantActive && uiLabelAssistantYou) {
    const String youLine = String("You: ") + (lastTranscript.length() ? clipText(lastTranscript, 72) : "(none)");
    lv_label_set_text(uiLabelAssistantYou, youLine.c_str());
  }
  if (tabAssistantActive && uiLabelAssistantReply) {
    const String replyLine = String("Assistant: ") + (lastReply.length() ? clipText(lastReply, 66) : "(none)");
    lv_label_set_text(uiLabelAssistantReply, replyLine.c_str());
  }

  if (tabControlsActive && uiBtnControlRepeat) {
    if (busy || lastReply.length() == 0) {
      lv_obj_add_state(uiBtnControlRepeat, LV_STATE_DISABLED);
    } else {
      lv_obj_clear_state(uiBtnControlRepeat, LV_STATE_DISABLED);
    }
  }
  if (tabControlsActive && uiBtnControlWifi) {
    if (busy) {
      lv_obj_add_state(uiBtnControlWifi, LV_STATE_DISABLED);
    } else {
      lv_obj_clear_state(uiBtnControlWifi, LV_STATE_DISABLED);
    }
  }
  if (tabControlsActive && uiBtnControlRecover) {
    if (busy) {
      lv_obj_add_state(uiBtnControlRecover, LV_STATE_DISABLED);
    } else {
      lv_obj_clear_state(uiBtnControlRecover, LV_STATE_DISABLED);
    }
  }
  if (tabConfigActive && uiBtnConfigRecordSd) {
    if (busy && !sdRecorderActive) {
      lv_obj_add_state(uiBtnConfigRecordSd, LV_STATE_DISABLED);
    } else {
      lv_obj_clear_state(uiBtnConfigRecordSd, LV_STATE_DISABLED);
    }
  }
  if (tabConfigActive && uiLabelConfigRecordSd) {
    if (!sdReady) {
      lv_label_set_text(uiLabelConfigRecordSd, "Open Transcribe (SD offline)");
    } else if (busy && !sdRecorderActive) {
      lv_label_set_text(uiLabelConfigRecordSd, "Open Transcribe (busy)");
    } else {
      lv_label_set_text(uiLabelConfigRecordSd, "Open Transcribe");
    }
  }

  if (tabNotesActive && uiBtnNotesSave && uiTaNotesEditor) {
    const String text = String(lv_textarea_get_text(uiTaNotesEditor));
    String trimmed = text;
    trimmed.trim();
    if (trimmed.length() == 0) {
      lv_obj_add_state(uiBtnNotesSave, LV_STATE_DISABLED);
    } else {
      lv_obj_clear_state(uiBtnNotesSave, LV_STATE_DISABLED);
    }
  }
  if (tabNotesActive && uiBtnNotesKeyboard) {
    lv_obj_t* typeLabel = lv_obj_get_child(uiBtnNotesKeyboard, 0);
#if ASSISTANT_MANUAL_TEXT_INPUT_ENABLED
    lv_obj_clear_state(uiBtnNotesKeyboard, LV_STATE_DISABLED);
    if (typeLabel) {
      lv_label_set_text(typeLabel, notesKeyboardVisible ? "Hide" : "Keys");
    }
#else
    lv_obj_clear_state(uiBtnNotesKeyboard, LV_STATE_DISABLED);
    if (typeLabel) {
      lv_label_set_text(typeLabel, stateBusy() ? "Stop" : "Talk");
    }
#endif
  }
  if (tabNotesActive && uiBtnNotesClear) {
    lv_obj_t* replyLabel = lv_obj_get_child(uiBtnNotesClear, 0);
    if (lastReply.length() == 0) {
      lv_obj_add_state(uiBtnNotesClear, LV_STATE_DISABLED);
    } else {
      lv_obj_clear_state(uiBtnNotesClear, LV_STATE_DISABLED);
    }
    if (replyLabel) {
      lv_label_set_text(replyLabel, "Reply");
    }
  }

  if (tabRecorderActive && uiBtnRecorderToggle) {
    if (sdRecorderActive) {
      uiStyleLauncherButton(uiBtnRecorderToggle, 0xFF4444, 0x300000);
      if (uiLabelRecorderToggle) {
        lv_label_set_text(uiLabelRecorderToggle, "Stop Recording");
      }
    } else {
      uiStyleLauncherButton(uiBtnRecorderToggle, 0x00AAFF, 0x001A30);
      if (uiLabelRecorderToggle) {
        lv_label_set_text(uiLabelRecorderToggle, "Start Recording");
      }
    }
  }
  if (tabRecorderActive && uiBtnRecorderPrev) {
    if (sdRecorderActive || sdRecorderFileCount <= 1) {
      lv_obj_add_state(uiBtnRecorderPrev, LV_STATE_DISABLED);
    } else {
      lv_obj_clear_state(uiBtnRecorderPrev, LV_STATE_DISABLED);
    }
  }
  if (tabRecorderActive && uiBtnRecorderNext) {
    if (sdRecorderActive || sdRecorderFileCount <= 1) {
      lv_obj_add_state(uiBtnRecorderNext, LV_STATE_DISABLED);
    } else {
      lv_obj_clear_state(uiBtnRecorderNext, LV_STATE_DISABLED);
    }
  }
  if (tabRecorderActive && uiBtnRecorderRefresh) {
    if (sdRecorderActive) {
      lv_obj_add_state(uiBtnRecorderRefresh, LV_STATE_DISABLED);
    } else {
      lv_obj_clear_state(uiBtnRecorderRefresh, LV_STATE_DISABLED);
    }
  }
  if (tabRecorderActive && uiBtnRecorderTranscribe) {
    if (sdRecorderActive || sdRecorderFileCount == 0 || sdRecorderSelected < 0) {
      lv_obj_add_state(uiBtnRecorderTranscribe, LV_STATE_DISABLED);
    } else {
      lv_obj_clear_state(uiBtnRecorderTranscribe, LV_STATE_DISABLED);
    }
  }

  if (tabDiagnosticsActive && uiLabelDiagnosticsRun) {
    const String runLine =
        String("Last run: ") +
        clipText(lastCycleResult, 18) +
        "  total " + formatMsCompact(lastCycleTotalMs);
    lv_label_set_text(uiLabelDiagnosticsRun, clipText(runLine, 62).c_str());
  }
  if (tabDiagnosticsActive && uiLabelDiagnosticsStageA) {
    const String stageA =
        String("L ") + formatMsCompact(lastCycleListeningMs) +
        "  STT " + formatMsCompact(lastCycleSttMs) +
        "  AI " + formatMsCompact(lastCycleThinkingMs);
    lv_label_set_text(uiLabelDiagnosticsStageA, clipText(stageA, 62).c_str());
  }
  if (tabDiagnosticsActive && uiLabelDiagnosticsStageB) {
    const String stageB =
        String("TU ") + formatMsCompact(lastCycleTtsUrlMs) +
        "  TP " + formatMsCompact(lastCyclePlaybackMs) +
        "  OK " + successfulCycleCount +
        "  ER " + errorStateCount;
    lv_label_set_text(uiLabelDiagnosticsStageB, clipText(stageB, 62).c_str());
  }
  if (tabDiagnosticsActive && uiLabelDiagnosticsMic) {
    float micRms = 0.0f;
    float micPeak = 0.0f;
    uint32_t micAgeMs = 0;
    const char* micSource = "none";
    const uint32_t srFillOk = localWakeFillOkCount;
    const uint32_t srFillFail = localWakeFillFailCount;

    if (state == AssistantState::Listening) {
      micSource = "listen";
      micRms = listeningFrameRms;
      micPeak = listeningFramePeak;
      micAgeMs = 0;
    } else {
      const uint32_t wakeUpdatedMs = localWakeLiveUpdatedMs;
      if (wakeUpdatedMs > 0) {
        micSource = "wake";
        micRms = localWakeLiveRms;
        micPeak = localWakeLivePeak;
        micAgeMs = nowMs - wakeUpdatedMs;
      } else if (handsFreeLastLevelMs > 0) {
        micSource = "vad";
        micRms = handsFreeLastLevel.rmsNorm;
        micPeak = handsFreeLastLevel.peakNorm;
        micAgeMs = nowMs - handsFreeLastLevelMs;
      } else if (lastCaptureMs > 0) {
        micSource = "last";
        micRms = lastCaptureRms;
        micPeak = lastCapturePeak;
        micAgeMs = nowMs - lastCaptureMs;
      }
    }

    String micLine = "Mic live: pending";
    if (strcmp(micSource, "none") != 0) {
      micLine =
          String("Mic ") + micSource +
          "  rms " + String(micRms, 4) +
          "  pk " + String(micPeak, 4) +
          "  age " + formatMsCompact(micAgeMs) +
          "  sr " + srFillOk + "/" + srFillFail;
    } else if (localWakeEnabled) {
      micLine = String("Mic wake waiting  sr ") + srFillOk + "/" + srFillFail;
    }
    lv_label_set_text(uiLabelDiagnosticsMic, clipText(micLine, 74).c_str());
    lv_obj_set_style_text_color(
        uiLabelDiagnosticsMic,
        strcmp(micSource, "none") == 0 ? lv_color_hex(0x94A3B8) : lv_color_hex(0xA5F3FC),
        LV_PART_MAIN);
  }
  if (tabDiagnosticsActive && uiLabelDiagnosticsRuntime) {
    String runtimeLine =
        String("Heap ") + (heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024) + "k";
    if (psramFound()) {
      runtimeLine += String(" | PS ") + (heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024) + "k";
    }
    runtimeLine += String(" | Wake ") + ((localWakeEnabled && localWakeReady) ? "on" : "off");
    lv_label_set_text(uiLabelDiagnosticsRuntime, clipText(runtimeLine, 78).c_str());
  }
  if (tabDiagnosticsActive && uiLabelDiagnosticsTouchMap) {
    const String touchLine = touchMapProfileText() + "  Tap to cycle";
    lv_label_set_text(uiLabelDiagnosticsTouchMap, clipText(touchLine, 64).c_str());
  }

  static String shownTranscript;
  static String shownReply;
  const String transcript = lastTranscript.length() ? lastTranscript : "(none)";
  const String reply = lastReply.length() ? lastReply : "(none)";
  if (tabLogsActive && uiTaTranscript && transcript != shownTranscript) {
    lv_textarea_set_text(uiTaTranscript, transcript.c_str());
    shownTranscript = transcript;
  }
  if (tabLogsActive && uiTaReply && reply != shownReply) {
    lv_textarea_set_text(uiTaReply, reply.c_str());
    shownReply = reply;
  }
}

void listeningCaptureProgressCallback(
    const CaptureMetrics& frameMetrics,
    bool speechStarted,
    size_t capturedSamples,
    void* userData) {
  (void)userData;

  listeningFrameRms = frameMetrics.rmsNorm;
  listeningFramePeak = frameMetrics.peakNorm;
  listeningSpeechStarted = speechStarted;
  listeningCapturedMs = static_cast<uint32_t>((capturedSamples * 1000ULL) / CAPTURE_SAMPLE_RATE);

  const uint32_t nowMs = millis();
  if ((nowMs - listeningUiLastRefreshMs) < 90) {
    return;
  }
  listeningUiLastRefreshMs = nowMs;
  uiDirty = true;
  drawScreen(false);
}

void setState(AssistantState nextState, const String& detail) {
  if (nextState == AssistantState::Error && state != AssistantState::Error) {
    errorStateCount++;
  }
  state = nextState;
  stateDetail = detail;
  stateEnteredAtMs = millis();
  if (nextState != AssistantState::Listening) {
    listeningUiLastRefreshMs = 0;
  }
  uiDirty = true;

  Serial.print("State -> ");
  Serial.print(stateName(nextState));
  Serial.print(" | ");
  Serial.println(detail);
}

void setTranscript(const String& text) {
  lastTranscript = clipText(text, 110);
  uiDirty = true;
}

void setReply(const String& text) {
  lastReply = clipText(text, 120);
  uiDirty = true;
}

bool isHomeAssistantConfigured() {
  return trimmedConfig(HA_BASE_URL).length() > 0 &&
         normalizedAccessTokenValue().length() > 0 &&
         trimmedConfig(HA_STT_PROVIDER).length() > 0;
}

String joinedUrl(const char* base, const String& path) {
  String out(base ? base : "");
  if (out.endsWith("/")) {
    out.remove(out.length() - 1);
  }
  if (path.startsWith("/")) {
    return out + path;
  }
  return out + "/" + path;
}

String baseLanguageTag(const String& language) {
  int cut = language.indexOf('-');
  if (cut < 0) {
    cut = language.indexOf('_');
  }
  if (cut <= 0) {
    return language;
  }
  return language.substring(0, cut);
}

String ttsLanguageTag(const String& language) {
  String out = language;
  out.trim();
  return out;
}

bool beginHttp(HTTPClient& http, WiFiClient& plainClient, WiFiClientSecure& secureClient, const String& url) {
  if (url.startsWith("https://")) {
    secureClient.setInsecure();
    secureClient.setTimeout(STT_IO_TIMEOUT_MS);
    return http.begin(secureClient, url);
  }
  plainClient.setTimeout(STT_IO_TIMEOUT_MS);
  return http.begin(plainClient, url);
}

bool parseHttpUrl(
    const String& url,
    String& outHost,
    uint16_t& outPort,
    String& outPath,
    bool& outSecure) {
  outHost = "";
  outPort = 80;
  outPath = "/";
  outSecure = false;
  int prefixLen = 0;
  if (url.startsWith("http://")) {
    outSecure = false;
    outPort = 80;
    prefixLen = 7;
  } else if (url.startsWith("https://")) {
    outSecure = true;
    outPort = 443;
    prefixLen = 8;
  } else {
    return false;
  }

  const int slash = url.indexOf('/', prefixLen);
  String hostPort;
  if (slash < 0) {
    hostPort = url.substring(prefixLen);
    outPath = "/";
  } else {
    hostPort = url.substring(prefixLen, slash);
    outPath = url.substring(slash);
  }

  if (hostPort.length() == 0) {
    return false;
  }

  const int colon = hostPort.lastIndexOf(':');
  if (colon > 0 && hostPort.indexOf(']') < 0) {
    outHost = hostPort.substring(0, colon);
    const int parsedPort = hostPort.substring(colon + 1).toInt();
    if (parsedPort <= 0 || parsedPort > 65535) {
      return false;
    }
    outPort = static_cast<uint16_t>(parsedPort);
  } else {
    outHost = hostPort;
  }

  return outHost.length() > 0;
}

bool readExactClientBytes(
    WiFiClient& client,
    uint8_t* out,
    size_t len,
    uint32_t timeoutMs,
    String& outError) {
  if (!out || len == 0) {
    return len == 0;
  }

  size_t total = 0;
  uint32_t lastProgressMs = millis();
  while (total < len) {
    while (client.available() && total < len) {
      const int c = client.read();
      if (c >= 0) {
        out[total++] = static_cast<uint8_t>(c);
        lastProgressMs = millis();
      }
    }
    if (total >= len) {
      return true;
    }
    if (!client.connected() && !client.available()) {
      outError = "HTTP body truncated";
      return false;
    }
    if ((millis() - lastProgressMs) > timeoutMs) {
      outError = "HTTP body read timeout";
      return false;
    }
    delay(1);
  }
  return true;
}

bool readChunkedHttpBody(
    WiFiClient& client,
    String& outBody,
    String& outError) {
  outBody = "";
  outError = "";

  uint32_t lastProgressMs = millis();
  while (true) {
    String sizeLine = client.readStringUntil('\n');
    sizeLine.trim();

    if (sizeLine.length() == 0) {
      if (!client.connected() && !client.available()) {
        outError = "HTTP chunk header missing";
        return false;
      }
      if ((millis() - lastProgressMs) > STT_IO_TIMEOUT_MS) {
        outError = "HTTP chunk header timeout";
        return false;
      }
      continue;
    }

    const int semicolon = sizeLine.indexOf(';');
    if (semicolon >= 0) {
      sizeLine = sizeLine.substring(0, semicolon);
      sizeLine.trim();
    }

    char* endPtr = nullptr;
    const long parsed = strtol(sizeLine.c_str(), &endPtr, 16);
    if (endPtr == sizeLine.c_str() || parsed < 0) {
      outError = "HTTP chunk size parse failed";
      return false;
    }
    const size_t chunkSize = static_cast<size_t>(parsed);

    if (chunkSize == 0) {
      while (true) {
        String trailerLine = client.readStringUntil('\n');
        trailerLine.trim();
        if (trailerLine.length() == 0) {
          return true;
        }
        if ((millis() - lastProgressMs) > STT_IO_TIMEOUT_MS) {
          outError = "HTTP chunk trailer timeout";
          return false;
        }
      }
    }

    const size_t startLen = outBody.length();
    outBody.reserve(startLen + chunkSize);
    size_t remaining = chunkSize;
    while (remaining > 0) {
      while (client.available() && remaining > 0) {
        const int c = client.read();
        if (c >= 0) {
          outBody += static_cast<char>(c);
          remaining--;
          lastProgressMs = millis();
        }
      }
      if (remaining == 0) {
        break;
      }
      if (!client.connected() && !client.available()) {
        outError = "HTTP chunk truncated";
        return false;
      }
      if ((millis() - lastProgressMs) > STT_IO_TIMEOUT_MS) {
        outError = "HTTP chunk read timeout";
        return false;
      }
      delay(1);
    }

    uint8_t crlf[2] = {0};
    if (!readExactClientBytes(client, crlf, sizeof(crlf), STT_IO_TIMEOUT_MS, outError)) {
      return false;
    }
    if (crlf[0] != '\r' || crlf[1] != '\n') {
      outError = "HTTP chunk terminator missing";
      return false;
    }
  }
}

bool readHttpResponseBody(
    WiFiClient& client,
    int contentLength,
    bool chunked,
    String& outBody,
    String& outError) {
  outBody = "";
  outError = "";

  if (chunked) {
    return readChunkedHttpBody(client, outBody, outError);
  }

  uint32_t lastProgressMs = millis();
  if (contentLength > 0) {
    outBody.reserve(contentLength < 1024 ? contentLength : 1024);
  }

  while (true) {
    while (client.available()) {
      const int c = client.read();
      if (c >= 0) {
        outBody += static_cast<char>(c);
      }
      lastProgressMs = millis();
      if (contentLength >= 0 && static_cast<int>(outBody.length()) >= contentLength) {
        return true;
      }
    }

    if (!client.connected() && !client.available()) {
      return true;
    }

    if ((millis() - lastProgressMs) > STT_IO_TIMEOUT_MS) {
      outError = "HTTP response read timeout";
      return false;
    }
    delay(1);
  }
}

bool readHttpResponseHead(
    WiFiClient& client,
    int& outCode,
    int& outContentLength,
    bool& outChunked,
    String& outContentType,
    String& outError) {
  outCode = 0;
  outContentLength = -1;
  outChunked = false;
  outContentType = "";
  outError = "";

  String statusLine = client.readStringUntil('\n');
  statusLine.trim();
  if (!statusLine.startsWith("HTTP/")) {
    outError = "bad HTTP status";
    return false;
  }

  const int firstSpace = statusLine.indexOf(' ');
  const int secondSpace = firstSpace >= 0 ? statusLine.indexOf(' ', firstSpace + 1) : -1;
  if (firstSpace < 0) {
    outError = "status parse failed";
    return false;
  }
  const String codeText = secondSpace > firstSpace
                              ? statusLine.substring(firstSpace + 1, secondSpace)
                              : statusLine.substring(firstSpace + 1);
  outCode = codeText.toInt();

  while (true) {
    String headerLine = client.readStringUntil('\n');
    headerLine.trim();
    if (headerLine.length() == 0) {
      break;
    }

    const int colon = headerLine.indexOf(':');
    if (colon <= 0) {
      continue;
    }

    String name = headerLine.substring(0, colon);
    String value = headerLine.substring(colon + 1);
    name.trim();
    value.trim();
    String loweredName = name;
    String loweredValue = value;
    loweredName.toLowerCase();
    loweredValue.toLowerCase();

    if (loweredName == "content-length") {
      outContentLength = value.toInt();
    } else if (loweredName == "transfer-encoding" && loweredValue.indexOf("chunked") >= 0) {
      outChunked = true;
    } else if (loweredName == "content-type") {
      outContentType = value;
    }
  }

  return true;
}

bool sendRawHttpRequest(
    const String& endpoint,
    const String& method,
    const String* headers,
    size_t headerCount,
    const uint8_t* payload,
    size_t payloadBytes,
    int& outCode,
    String& outContentType,
    String& outBody,
    String& outError) {
  outCode = 0;
  outContentType = "";
  outBody = "";
  outError = "";

  String host;
  uint16_t port = 80;
  String path;
  bool secure = false;
  if (!parseHttpUrl(endpoint, host, port, path, secure)) {
    outCode = HTTPC_ERROR_NOT_CONNECTED;
    outError = "URL parse failed";
    return false;
  }
  if (secure) {
    outCode = HTTPC_ERROR_NOT_CONNECTED;
    outError = "raw HTTP path only";
    return false;
  }

  WiFiClient client;
  client.setTimeout(STT_IO_TIMEOUT_MS);
  if (!client.connect(host.c_str(), port)) {
    outCode = HTTPC_ERROR_CONNECTION_REFUSED;
    outError = "connect failed";
    return false;
  }

  String request =
      method + " " + path + " HTTP/1.1\r\n" +
      "Host: " + host + ":" + String(port) + "\r\n";
  for (size_t i = 0; i < headerCount; ++i) {
    request += headers[i] + "\r\n";
  }
  if (payload && payloadBytes > 0) {
    request += "Content-Length: " + String(payloadBytes) + "\r\n";
  }
  request += "Connection: close\r\n\r\n";

  const size_t headerWritten = client.print(request);
  if (headerWritten != request.length()) {
    client.stop();
    outCode = HTTPC_ERROR_SEND_HEADER_FAILED;
    outError = "send header failed";
    return false;
  }

  if (payload && payloadBytes > 0) {
    size_t sent = 0;
    uint32_t lastProgressMs = millis();
    while (sent < payloadBytes) {
      const size_t remaining = payloadBytes - sent;
      const size_t chunk = remaining > 1024 ? 1024 : remaining;
      const size_t written = client.write(payload + sent, chunk);
      if (written > 0) {
        sent += written;
        lastProgressMs = millis();
        continue;
      }
      if (!client.connected()) {
        client.stop();
        outCode = HTTPC_ERROR_CONNECTION_LOST;
        outError = "connection lost while sending";
        return false;
      }
      if ((millis() - lastProgressMs) > STT_IO_TIMEOUT_MS) {
        client.stop();
        outCode = HTTPC_ERROR_SEND_PAYLOAD_FAILED;
        outError = "send payload timeout";
        return false;
      }
      delay(1);
    }
  }

  int contentLength = -1;
  bool chunked = false;
  if (!readHttpResponseHead(
          client,
          outCode,
          contentLength,
          chunked,
          outContentType,
          outError)) {
    client.stop();
    outCode = HTTPC_ERROR_READ_TIMEOUT;
    return false;
  }

  if (!readHttpResponseBody(client, contentLength, chunked, outBody, outError)) {
    client.stop();
    if (outCode == 0) {
      outCode = HTTPC_ERROR_READ_TIMEOUT;
    }
    return false;
  }

  client.stop();
  return true;
}

bool postSttPcmOverRawHttp(
    const String& endpoint,
    const String& authHeader,
    const String& speechHeader,
    const int16_t* samples,
    size_t sampleCount,
    int& outCode,
    String& outBody,
    String& outError) {
  outCode = 0;
  outBody = "";
  outError = "";

  String host;
  uint16_t port = 80;
  String path;
  bool secure = false;
  if (!parseHttpUrl(endpoint, host, port, path, secure)) {
    outCode = HTTPC_ERROR_NOT_CONNECTED;
    outError = "STT URL parse failed";
    return false;
  }
  if (secure) {
    outCode = HTTPC_ERROR_NOT_CONNECTED;
    outError = "STT raw HTTP path only";
    return false;
  }
  if (!samples || sampleCount == 0) {
    outCode = HTTPC_ERROR_SEND_PAYLOAD_FAILED;
    outError = "STT payload empty";
    return false;
  }

  WiFiClient client;
  client.setTimeout(STT_IO_TIMEOUT_MS);
  if (!client.connect(host.c_str(), port)) {
    outCode = HTTPC_ERROR_CONNECTION_REFUSED;
    outError = "STT connect failed";
    return false;
  }

  const size_t pcmBytes = sampleCount * sizeof(int16_t);
  const size_t wavBytes = 44 + pcmBytes;
  const String request =
      String("POST ") + path + " HTTP/1.1\r\n" +
      "Host: " + host + ":" + String(port) + "\r\n" +
      "Authorization: " + authHeader + "\r\n" +
      "Content-Type: audio/wav\r\n" +
      "X-Speech-Content: " + speechHeader + "\r\n" +
      "Content-Length: " + String(wavBytes) + "\r\n" +
      "Connection: close\r\n\r\n";

  const size_t headerWritten = client.print(request);
  if (headerWritten != request.length()) {
    client.stop();
    outCode = HTTPC_ERROR_SEND_HEADER_FAILED;
    outError = "STT send header failed";
    return false;
  }

  uint8_t wavHeader[44] = {0};
  writeWavHeader(wavHeader, pcmBytes, CAPTURE_SAMPLE_RATE);
  size_t sent = 0;
  uint32_t lastProgressMs = millis();
  while (sent < sizeof(wavHeader)) {
    const size_t written = client.write(wavHeader + sent, sizeof(wavHeader) - sent);
    if (written > 0) {
      sent += written;
      lastProgressMs = millis();
      continue;
    }
    if (!client.connected()) {
      client.stop();
      outCode = HTTPC_ERROR_CONNECTION_LOST;
      outError = "STT connection lost while sending header";
      return false;
    }
    if ((millis() - lastProgressMs) > STT_IO_TIMEOUT_MS) {
      client.stop();
      outCode = HTTPC_ERROR_SEND_PAYLOAD_FAILED;
      outError = "STT send header timeout";
      return false;
    }
    delay(1);
  }

  const uint8_t* pcm = reinterpret_cast<const uint8_t*>(samples);
  sent = 0;
  lastProgressMs = millis();
  while (sent < pcmBytes) {
    const size_t remaining = pcmBytes - sent;
    const size_t chunk = remaining > 2048 ? 2048 : remaining;
    const size_t written = client.write(pcm + sent, chunk);
    if (written > 0) {
      sent += written;
      lastProgressMs = millis();
      continue;
    }
    if (!client.connected()) {
      client.stop();
      outCode = HTTPC_ERROR_CONNECTION_LOST;
      outError = "STT connection lost while sending PCM";
      return false;
    }
    if ((millis() - lastProgressMs) > STT_IO_TIMEOUT_MS) {
      client.stop();
      outCode = HTTPC_ERROR_SEND_PAYLOAD_FAILED;
      outError = "STT send PCM timeout";
      return false;
    }
    delay(1);
  }

  int contentLength = -1;
  bool chunked = false;
  String contentType;
  if (!readHttpResponseHead(
          client,
          outCode,
          contentLength,
          chunked,
          contentType,
          outError)) {
    client.stop();
    outCode = HTTPC_ERROR_READ_TIMEOUT;
    if (outError.length() > 0) {
      outError = String("STT ") + outError;
    }
    return false;
  }

  if (!readHttpResponseBody(client, contentLength, chunked, outBody, outError)) {
    client.stop();
    if (outCode == 0) {
      outCode = HTTPC_ERROR_READ_TIMEOUT;
    }
    if (outError.length() > 0) {
      outError = String("STT ") + outError;
    }
    return false;
  }

  client.stop();
  return true;
}

bool postSttOverRawHttp(
    const String& endpoint,
    const String& authHeader,
    const String& speechHeader,
    const uint8_t* payload,
    size_t payloadBytes,
    int& outCode,
    String& outBody,
    String& outError) {
  String contentType;
  const String headers[] = {
      String("Authorization: ") + authHeader,
      "Content-Type: audio/wav",
      String("X-Speech-Content: ") + speechHeader,
  };
  if (!sendRawHttpRequest(
          endpoint,
          "POST",
          headers,
          sizeof(headers) / sizeof(headers[0]),
          payload,
          payloadBytes,
          outCode,
          contentType,
          outBody,
          outError)) {
    if (outError.length() > 0) {
      outError = String("STT ") + outError;
    }
    return false;
  }
  return true;
}

bool postJsonOverRawHttp(
    const String& endpoint,
    const String& authHeader,
    const String& jsonBody,
    int& outCode,
    String& outBody,
    String& outError) {
  String contentType;
  const String headers[] = {
      String("Authorization: ") + authHeader,
      "Content-Type: application/json",
      "Accept: application/json",
  };
  if (!sendRawHttpRequest(
          endpoint,
          "POST",
          headers,
          sizeof(headers) / sizeof(headers[0]),
          reinterpret_cast<const uint8_t*>(jsonBody.c_str()),
          jsonBody.length(),
          outCode,
          contentType,
          outBody,
          outError)) {
    if (outError.length() > 0) {
      outError = String("JSON ") + outError;
    }
    return false;
  }
  return true;
}

bool getRawOverHttp(
    const String& endpoint,
    const String& authHeader,
    int& outCode,
    String& outContentType,
    String& outBody,
    String& outError) {
  const String headers[] = {
      String("Authorization: ") + authHeader,
      "Accept: */*",
  };
  if (!sendRawHttpRequest(
          endpoint,
          "GET",
          headers,
          sizeof(headers) / sizeof(headers[0]),
          nullptr,
          0,
          outCode,
          outContentType,
          outBody,
          outError)) {
    if (outError.length() > 0) {
      outError = String("GET ") + outError;
    }
    return false;
  }
  return true;
}

void writeWavHeader(uint8_t* header, size_t dataBytes, uint32_t sampleRate) {
  const uint16_t audioFormatPcm = 1;
  const uint16_t channels = 1;
  const uint16_t bitsPerSample = 16;
  const uint32_t byteRate = sampleRate * channels * (bitsPerSample / 8);
  const uint16_t blockAlign = channels * (bitsPerSample / 8);
  const uint32_t riffChunkSize = 36 + dataBytes;

  memcpy(header + 0, "RIFF", 4);
  memcpy(header + 4, &riffChunkSize, 4);
  memcpy(header + 8, "WAVE", 4);
  memcpy(header + 12, "fmt ", 4);

  const uint32_t fmtChunkSize = 16;
  memcpy(header + 16, &fmtChunkSize, 4);
  memcpy(header + 20, &audioFormatPcm, 2);
  memcpy(header + 22, &channels, 2);
  memcpy(header + 24, &sampleRate, 4);
  memcpy(header + 28, &byteRate, 4);
  memcpy(header + 32, &blockAlign, 2);
  memcpy(header + 34, &bitsPerSample, 2);

  memcpy(header + 36, "data", 4);
  memcpy(header + 40, &dataBytes, 4);
}

class WavUploadStream : public Stream {
 public:
  WavUploadStream(const int16_t* samples, size_t sampleCount, uint32_t sampleRate)
      : pcmBytes_(reinterpret_cast<const uint8_t*>(samples)), pcmSizeBytes_(sampleCount * sizeof(int16_t)), cursor_(0) {
    writeWavHeader(header_, pcmSizeBytes_, sampleRate);
  }

  size_t totalSize() const {
    return sizeof(header_) + pcmSizeBytes_;
  }

  int available() override {
    const size_t remaining = totalSize() - cursor_;
    return remaining > 0x7FFFFFFF ? 0x7FFFFFFF : static_cast<int>(remaining);
  }

  int peek() override {
    if (cursor_ >= totalSize()) {
      return -1;
    }
    return byteAt(cursor_);
  }

  int read() override {
    if (cursor_ >= totalSize()) {
      return -1;
    }
    return byteAt(cursor_++);
  }

  size_t readBytes(char* buffer, size_t length) override {
    if (!buffer || length == 0 || cursor_ >= totalSize()) {
      return 0;
    }

    const size_t remaining = totalSize() - cursor_;
    const size_t toCopy = length < remaining ? length : remaining;
    size_t copied = 0;

    while (copied < toCopy) {
      if (cursor_ < sizeof(header_)) {
        const size_t headerRemain = sizeof(header_) - cursor_;
        const size_t chunk = (toCopy - copied) < headerRemain ? (toCopy - copied) : headerRemain;
        memcpy(buffer + copied, header_ + cursor_, chunk);
        cursor_ += chunk;
        copied += chunk;
      } else {
        const size_t pcmOffset = cursor_ - sizeof(header_);
        const size_t pcmRemain = pcmSizeBytes_ - pcmOffset;
        const size_t chunk = (toCopy - copied) < pcmRemain ? (toCopy - copied) : pcmRemain;
        memcpy(buffer + copied, pcmBytes_ + pcmOffset, chunk);
        cursor_ += chunk;
        copied += chunk;
      }
    }

    return copied;
  }

  size_t write(uint8_t b) override {
    (void)b;
    return 0;
  }

 private:
  uint8_t byteAt(size_t idx) const {
    if (idx < sizeof(header_)) {
      return header_[idx];
    }
    return pcmBytes_[idx - sizeof(header_)];
  }

  uint8_t header_[44] = {0};
  const uint8_t* pcmBytes_;
  size_t pcmSizeBytes_;
  size_t cursor_;
};

class MemoryReadStream : public Stream {
 public:
  MemoryReadStream(const uint8_t* data, size_t len)
      : data_(data), len_(len), cursor_(0) {}

  int available() override {
    const size_t remaining = len_ - cursor_;
    return remaining > 0x7FFFFFFF ? 0x7FFFFFFF : static_cast<int>(remaining);
  }

  int peek() override {
    if (cursor_ >= len_) {
      return -1;
    }
    return data_[cursor_];
  }

  int read() override {
    if (cursor_ >= len_) {
      return -1;
    }
    return data_[cursor_++];
  }

  size_t readBytes(char* buffer, size_t length) override {
    if (!buffer || length == 0 || cursor_ >= len_) {
      return 0;
    }

    const size_t remaining = len_ - cursor_;
    const size_t toCopy = length < remaining ? length : remaining;
    memcpy(buffer, data_ + cursor_, toCopy);
    cursor_ += toCopy;
    return toCopy;
  }

  size_t write(uint8_t b) override {
    (void)b;
    return 0;
  }

 private:
  const uint8_t* data_;
  size_t len_;
  size_t cursor_;
};
uint16_t readLe16(const uint8_t* in) {
  return static_cast<uint16_t>(in[0]) | (static_cast<uint16_t>(in[1]) << 8);
}

uint32_t readLe32(const uint8_t* in) {
  return static_cast<uint32_t>(in[0]) |
         (static_cast<uint32_t>(in[1]) << 8) |
         (static_cast<uint32_t>(in[2]) << 16) |
         (static_cast<uint32_t>(in[3]) << 24);
}

bool loadCaptureFromSdWav(
    const String& wavPath,
    int16_t* outSamples,
    size_t maxSamples,
    size_t& outSampleCount,
    String& outError) {
  outSampleCount = 0;
  outError = "";

  if (!sdReady) {
    outError = "SD not ready";
    return false;
  }
  if (wavPath.length() == 0) {
    outError = "capture path missing";
    return false;
  }
  if (!outSamples || maxSamples == 0) {
    outError = "capture buffer missing";
    return false;
  }

  File file = SD_MMC.open(wavPath, FILE_READ);
  if (!file) {
    outError = "open failed: " + wavPath;
    return false;
  }

  const auto discardFileBytes = [&](size_t bytesToDiscard) -> bool {
    if (bytesToDiscard == 0) {
      return true;
    }
    uint8_t scratch[128] = {0};
    while (bytesToDiscard > 0) {
      const size_t chunk = bytesToDiscard < sizeof(scratch) ? bytesToDiscard : sizeof(scratch);
      const size_t dropped = file.read(scratch, chunk);
      if (dropped != chunk) {
        return false;
      }
      bytesToDiscard -= dropped;
    }
    return true;
  };

  uint8_t riff[12] = {0};
  if (file.read(riff, sizeof(riff)) != sizeof(riff)) {
    file.close();
    outError = "WAV header read failed";
    return false;
  }
  if (memcmp(riff + 0, "RIFF", 4) != 0 || memcmp(riff + 8, "WAVE", 4) != 0) {
    file.close();
    outError = "WAV header invalid";
    return false;
  }

  bool fmtSeen = false;
  bool dataSeen = false;
  uint16_t format = 0;
  uint16_t channels = 0;
  uint16_t bitsPerSample = 0;
  uint32_t sampleRate = 0;
  uint32_t dataBytes = 0;

  while ((file.position() + 8) <= file.size()) {
    uint8_t chunkHeader[8] = {0};
    if (file.read(chunkHeader, sizeof(chunkHeader)) != sizeof(chunkHeader)) {
      break;
    }

    const uint32_t chunkSize = readLe32(chunkHeader + 4);
    const bool hasPadByte = (chunkSize & 1U) != 0;

    if (memcmp(chunkHeader, "fmt ", 4) == 0) {
      if (chunkSize < 16) {
        file.close();
        outError = "WAV fmt too short";
        return false;
      }

      uint8_t fmt[16] = {0};
      if (file.read(fmt, sizeof(fmt)) != sizeof(fmt)) {
        file.close();
        outError = "WAV fmt read failed";
        return false;
      }

      format = readLe16(fmt + 0);
      channels = readLe16(fmt + 2);
      sampleRate = readLe32(fmt + 4);
      bitsPerSample = readLe16(fmt + 14);
      fmtSeen = true;

      const uint32_t extraFmtBytes = chunkSize - 16;
      if (extraFmtBytes > 0 && !discardFileBytes(extraFmtBytes)) {
        file.close();
        outError = "WAV fmt extra read failed";
        return false;
      }
      if (hasPadByte && !discardFileBytes(1)) {
        file.close();
        outError = "WAV fmt pad read failed";
        return false;
      }
      continue;
    }

    if (memcmp(chunkHeader, "data", 4) == 0) {
      dataSeen = true;
      dataBytes = chunkSize;
      break;
    }

    const uint32_t bytesToSkip = chunkSize + (hasPadByte ? 1U : 0U);
    if (!discardFileBytes(bytesToSkip)) {
      file.close();
      outError = "WAV chunk skip failed";
      return false;
    }
  }

  if (!fmtSeen || !dataSeen) {
    file.close();
    outError = "WAV chunks missing";
    return false;
  }

  if (format != 1 || bitsPerSample != 16 || (channels != 1 && channels != 2) || sampleRate == 0) {
    file.close();
    outError =
        String("WAV format unsupported f=") + format +
        " ch=" + channels +
        " bps=" + bitsPerSample +
        " sr=" + sampleRate;
    return false;
  }

  const size_t availableBytes = static_cast<size_t>(file.size() - file.position());
  size_t bytesRemaining = dataBytes == 0 ? availableBytes : static_cast<size_t>(dataBytes);
  if (bytesRemaining > availableBytes) {
    bytesRemaining = availableBytes;
  }

  const size_t frameBytes = static_cast<size_t>(channels) * sizeof(int16_t);
  bytesRemaining -= (bytesRemaining % frameBytes);
  if (bytesRemaining == 0) {
    file.close();
    outError = "WAV has no samples";
    return false;
  }

  static const size_t kReadBytes = 2048;
  int16_t inSamples[kReadBytes / sizeof(int16_t)] = {0};
  size_t outCount = 0;
  uint32_t resamplePhase = 0;

  while (bytesRemaining > 0 && outCount < maxSamples) {
    size_t toRead = bytesRemaining < kReadBytes ? bytesRemaining : kReadBytes;
    toRead -= (toRead % frameBytes);
    if (toRead == 0) {
      break;
    }

    size_t bytesRead = file.read(reinterpret_cast<uint8_t*>(inSamples), toRead);
    if (bytesRead == 0) {
      break;
    }
    bytesRead -= (bytesRead % frameBytes);
    if (bytesRead == 0) {
      break;
    }

    const size_t frames = bytesRead / frameBytes;
    bool outputFull = false;
    for (size_t i = 0; i < frames; ++i) {
      int16_t mono = inSamples[i];
      if (channels == 2) {
        const int32_t mix =
            static_cast<int32_t>(inSamples[i * 2]) +
            static_cast<int32_t>(inSamples[i * 2 + 1]);
        mono = static_cast<int16_t>(mix / 2);
      }

      if (sampleRate == CAPTURE_SAMPLE_RATE) {
        if (outCount >= maxSamples) {
          outputFull = true;
          break;
        }
        outSamples[outCount++] = mono;
      } else {
        resamplePhase += CAPTURE_SAMPLE_RATE;
        while (resamplePhase >= sampleRate) {
          if (outCount >= maxSamples) {
            outputFull = true;
            break;
          }
          outSamples[outCount++] = mono;
          resamplePhase -= sampleRate;
        }
        if (outputFull) {
          break;
        }
      }
    }

    bytesRemaining -= bytesRead;
    if (bytesRead < toRead || outputFull) {
      break;
    }
    yield();
  }

  file.close();

  outSampleCount = outCount;
  if (outSampleCount == 0) {
    outError = "WAV decode produced no audio";
    return false;
  }

  return true;
}

bool transcribeSdCapturePath(
    const String& wavPath,
    String& outText,
    String& outError) {
  outText = "";
  outError = "";
  if (wavPath.length() == 0) {
    outError = "no SD capture path";
    return false;
  }

  size_t sampleCount = 0;
  if (!loadCaptureFromSdWav(
          wavPath,
          captureBuffer,
          captureBufferCapacity,
          sampleCount,
          outError)) {
    return false;
  }

  size_t sttSampleCount = sampleCount;
  const size_t sttTrimmedCountFull = trimTrailingSilenceForStt(captureBuffer, sttSampleCount);
  if (sttTrimmedCountFull < sttSampleCount) {
    sttSampleCount = sttTrimmedCountFull;
  }
  size_t sttMaxSeconds = ASSISTANT_STT_UPLOAD_MAX_SECONDS;
  if (sttMaxSeconds == 0) {
    sttMaxSeconds = 1;
  }
  const size_t sttMaxSamples =
      static_cast<size_t>(CAPTURE_SAMPLE_RATE) * sttMaxSeconds;
  if (sttMaxSamples > 0 && sttSampleCount > sttMaxSamples) {
    const size_t keepStart = sttSampleCount - sttMaxSamples;
    memmove(captureBuffer, captureBuffer + keepStart, sttMaxSamples * sizeof(int16_t));
    sttSampleCount = sttMaxSamples;
  }

  const size_t sttTrimmedCountTail = trimTrailingSilenceForStt(captureBuffer, sttSampleCount);
  if (sttTrimmedCountTail < sttSampleCount) {
    sttSampleCount = sttTrimmedCountTail;
  }
  if (sttSampleCount == 0) {
    outError = "WAV has no speech";
    return false;
  }

  return homeAssistantStt(captureBuffer, sttSampleCount, outText, outError);
}

bool transcribePendingSdCapture(String& outText, String& outError) {
  outText = "";
  outError = "";
  if (pendingSdTranscribePath.length() == 0) {
    outError = "no pending SD capture";
    return false;
  }
  return transcribeSdCapturePath(pendingSdTranscribePath, outText, outError);
}

bool readExactFromStream(Stream& stream, uint8_t* out, size_t len, uint32_t timeoutMs) {
  if (!out || len == 0) {
    return len == 0;
  }

  size_t total = 0;
  uint32_t lastProgressMs = millis();
  while (total < len) {
    const size_t n = stream.readBytes(reinterpret_cast<char*>(out + total), len - total);
    if (n > 0) {
      total += n;
      lastProgressMs = millis();
      continue;
    }

    if ((millis() - lastProgressMs) > timeoutMs) {
      return false;
    }
    delay(1);
  }
  return true;
}

bool discardStreamBytes(Stream& stream, size_t len, uint32_t timeoutMs) {
  if (len == 0) {
    return true;
  }

  uint8_t scratch[128] = {0};
  size_t remaining = len;
  while (remaining > 0) {
    const size_t chunk = remaining < sizeof(scratch) ? remaining : sizeof(scratch);
    if (!readExactFromStream(stream, scratch, chunk, timeoutMs)) {
      return false;
    }
    remaining -= chunk;
  }
  return true;
}

bool streamWavPcmToSpeaker(
    Stream& stream,
    uint32_t dataBytes,
    uint16_t channels,
    uint32_t sampleRate,
    String& outError,
    uint32_t maxPlaybackMs) {
  if (channels != 1 && channels != 2) {
    outError = "WAV channels unsupported";
    return false;
  }

  const bool unknownDataLen = (dataBytes == 0);
  const size_t frameBytes = channels * sizeof(int16_t);
  static const size_t kChunkBytes = 2048;

  static int16_t inSamples[kChunkBytes / sizeof(int16_t)] = {0};
  static int16_t monoSamples[1024] = {0};

  uint32_t remaining = dataBytes;
  uint32_t lastProgressMs = millis();
  const uint32_t startedMs = lastProgressMs;
  uint32_t resamplePhase = 0;
  size_t resampleOutCount = 0;
  size_t totalStreamed = 0;

  while (unknownDataLen || remaining > 0) {
    if (maxPlaybackMs > 0 && (millis() - startedMs) > maxPlaybackMs) {
      outError = "WAV playback deadline";
      return false;
    }
    size_t toRead = unknownDataLen ? kChunkBytes : (remaining < kChunkBytes ? remaining : kChunkBytes);
    toRead -= (toRead % frameBytes);
    if (toRead == 0) {
      break;
    }

    size_t readBytes = 0;
    if (unknownDataLen) {
      const int availableNow = stream.available();
      if (availableNow <= 0) {
        if ((millis() - lastProgressMs) > TTS_STREAM_IDLE_EOF_MS) {
          break;
        }
        delay(2);
        continue;
      }
      const size_t readable = static_cast<size_t>(availableNow);
      const size_t readTarget = readable < toRead ? readable : toRead;
      readBytes = stream.readBytes(reinterpret_cast<char*>(inSamples), readTarget);
      if (readBytes == 0) {
        if ((millis() - lastProgressMs) > TTS_STREAM_IDLE_EOF_MS) {
          break;
        }
        delay(2);
        continue;
      }
    } else {
      if (!readExactFromStream(stream, reinterpret_cast<uint8_t*>(inSamples), toRead, 12000)) {
        outError = "WAV stream timeout";
        return false;
      }
      readBytes = toRead;
    }

    lastProgressMs = millis();
    totalStreamed += readBytes;

    const size_t playableBytes = readBytes - (readBytes % frameBytes);
    if (playableBytes == 0) {
      continue;
    }

    if (sampleRate == CAPTURE_SAMPLE_RATE && channels == 1) {
      const size_t sampleCount = playableBytes / sizeof(int16_t);
      if (!micCapture.playPcm16Blocking(
              reinterpret_cast<const uint8_t*>(inSamples),
              sampleCount * sizeof(int16_t),
              CAPTURE_SAMPLE_RATE)) {
        outError = "PCM playback failed";
        return false;
      }
    } else if (sampleRate == CAPTURE_SAMPLE_RATE && channels == 2) {
      const size_t frameCount = playableBytes / (2 * sizeof(int16_t));
      for (size_t i = 0; i < frameCount; ++i) {
        const int32_t mix = static_cast<int32_t>(inSamples[i * 2]) +
                            static_cast<int32_t>(inSamples[i * 2 + 1]);
        monoSamples[i] = static_cast<int16_t>(mix / 2);
      }
      if (!micCapture.playPcm16Blocking(
              reinterpret_cast<const uint8_t*>(monoSamples),
              frameCount * sizeof(int16_t),
              CAPTURE_SAMPLE_RATE)) {
        outError = "Stereo downmix playback failed";
        return false;
      }
    } else {
      const size_t inFrames = playableBytes / frameBytes;
      for (size_t i = 0; i < inFrames; ++i) {
        int16_t mono = 0;
        if (channels == 1) {
          mono = inSamples[i];
        } else {
          const int32_t mix = static_cast<int32_t>(inSamples[i * 2]) +
                              static_cast<int32_t>(inSamples[i * 2 + 1]);
          mono = static_cast<int16_t>(mix / 2);
        }

        resamplePhase += CAPTURE_SAMPLE_RATE;
        while (resamplePhase >= sampleRate) {
          monoSamples[resampleOutCount++] = mono;
          resamplePhase -= sampleRate;

          if (resampleOutCount >= (sizeof(monoSamples) / sizeof(monoSamples[0]))) {
            if (!micCapture.playPcm16Blocking(
                    reinterpret_cast<const uint8_t*>(monoSamples),
                    resampleOutCount * sizeof(int16_t),
                    CAPTURE_SAMPLE_RATE)) {
              outError = "Resample playback failed";
              return false;
            }
            resampleOutCount = 0;
          }
        }
      }
    }

    if (!unknownDataLen) {
      remaining -= static_cast<uint32_t>(readBytes);
    }
    yield();
  }

  if (resampleOutCount > 0) {
    if (!micCapture.playPcm16Blocking(
            reinterpret_cast<const uint8_t*>(monoSamples),
            resampleOutCount * sizeof(int16_t),
            CAPTURE_SAMPLE_RATE)) {
      outError = "Resample playback failed";
      return false;
    }
  }

  if (totalStreamed == 0) {
    outError = "WAV has no data";
    return false;
  }

  return true;
}

bool playWavFromStream(Stream& stream, String& outError, uint32_t maxPlaybackMs) {
  const uint32_t startedMs = millis();
  uint8_t riff[12] = {0};
  if (!readExactFromStream(stream, riff, sizeof(riff), 9000)) {
    outError = "WAV header timeout";
    return false;
  }

  if (memcmp(riff + 0, "RIFF", 4) != 0 || memcmp(riff + 8, "WAVE", 4) != 0) {
    outError = "Not a WAV file";
    return false;
  }

  bool fmtSeen = false;
  uint16_t wavFormat = 0;
  uint16_t wavChannels = 0;
  uint16_t wavBitsPerSample = 0;
  uint32_t wavSampleRate = 0;

  while (true) {
    if (maxPlaybackMs > 0 && (millis() - startedMs) > maxPlaybackMs) {
      outError = "WAV parse deadline";
      return false;
    }
    uint8_t chunkHeader[8] = {0};
    if (!readExactFromStream(stream, chunkHeader, sizeof(chunkHeader), 9000)) {
      outError = "WAV chunk timeout";
      return false;
    }

    const uint32_t chunkSize = readLe32(chunkHeader + 4);

    if (memcmp(chunkHeader, "fmt ", 4) == 0) {
      if (chunkSize < 16) {
        outError = "WAV fmt too short";
        return false;
      }

      uint8_t fmt[16] = {0};
      if (!readExactFromStream(stream, fmt, sizeof(fmt), 9000)) {
        outError = "WAV fmt read failed";
        return false;
      }

      wavFormat = readLe16(fmt + 0);
      wavChannels = readLe16(fmt + 2);
      wavSampleRate = readLe32(fmt + 4);
      wavBitsPerSample = readLe16(fmt + 14);
      fmtSeen = true;

      const uint32_t extraFmtBytes = chunkSize - 16;
      if (extraFmtBytes > 0 && !discardStreamBytes(stream, extraFmtBytes, 9000)) {
        outError = "WAV fmt extra timeout";
        return false;
      }
      if ((chunkSize & 1) != 0 && !discardStreamBytes(stream, 1, 2000)) {
        outError = "WAV fmt pad timeout";
        return false;
      }
      continue;
    }

    if (memcmp(chunkHeader, "data", 4) == 0) {
      if (!fmtSeen || wavFormat != 1 || wavBitsPerSample != 16 || (wavChannels != 1 && wavChannels != 2) || wavSampleRate == 0) {
        outError = "WAV format unsupported";
        return false;
      }
      return streamWavPcmToSpeaker(
          stream,
          chunkSize,
          wavChannels,
          wavSampleRate,
          outError,
          maxPlaybackMs);
    }

    const uint32_t bytesToSkip = chunkSize + ((chunkSize & 1) ? 1 : 0);
    if (!discardStreamBytes(stream, bytesToSkip, 9000)) {
      outError = "WAV chunk skip timeout";
      return false;
    }
  }
}

String sttHttpErrorText(int code) {
  switch (code) {
    case HTTPC_ERROR_CONNECTION_REFUSED:
      return "connection refused";
    case HTTPC_ERROR_SEND_HEADER_FAILED:
      return "send header failed";
    case HTTPC_ERROR_SEND_PAYLOAD_FAILED:
      return "send payload failed";
    case HTTPC_ERROR_NOT_CONNECTED:
      return "not connected";
    case HTTPC_ERROR_CONNECTION_LOST:
      return "connection lost";
    case HTTPC_ERROR_READ_TIMEOUT:
      return "read timeout";
    default:
      return "";
  }
}

bool isRetryableSttTransportError(int code) {
  return code == HTTPC_ERROR_CONNECTION_REFUSED ||
         code == HTTPC_ERROR_SEND_HEADER_FAILED ||
         code == HTTPC_ERROR_SEND_PAYLOAD_FAILED ||
         code == HTTPC_ERROR_NOT_CONNECTED ||
         code == HTTPC_ERROR_CONNECTION_LOST ||
         code == HTTPC_ERROR_READ_TIMEOUT;
}

bool homeAssistantAuthProbe(String& outError) {
  outError = "";

  if (!isHomeAssistantConfigured()) {
    outError = "HA not configured";
    return false;
  }

  const String baseUrl = trimmedConfig(HA_BASE_URL);
  const String authHeader = authHeaderValue();
  if (baseUrl.length() == 0 || authHeader.length() == 0) {
    outError = "HA config missing";
    return false;
  }

  const String endpoint = joinedUrl(baseUrl.c_str(), "/api/");
  int code = 0;
  String response;
  if (endpoint.startsWith("http://")) {
    String contentType;
    String transportError;
    if (!getRawOverHttp(
            endpoint,
            authHeader,
            code,
            contentType,
            response,
            transportError)) {
      if (transportError.length() > 0) {
        outError = String("Auth probe ") + transportError;
      } else {
        outError = "Auth probe GET failed";
      }
      return false;
    }
  } else {
    HTTPClient http;
    WiFiClient plainClient;
    WiFiClientSecure secureClient;
    if (!beginHttp(http, plainClient, secureClient, endpoint)) {
      outError = "Auth probe begin failed";
      return false;
    }

    http.setReuse(false);
    http.useHTTP10(true);
    http.setConnectTimeout(STT_CONNECT_TIMEOUT_MS);
    http.setTimeout(STT_IO_TIMEOUT_MS);
    http.addHeader("Authorization", authHeader);

    code = http.GET();
    response = (code >= 200 && code <= 599) ? http.getString() : "";
    http.end();
  }

  if (code >= 200 && code <= 299) {
    return true;
  }

  outError = String("Auth probe HTTP ") + code;
  if (code == 401 || code == 403) {
    outError += ": token rejected";
    invalidateHaAuthProbeCache();
  }
  if (response.length() > 0) {
    outError += ": " + clipText(response, 72);
  }
  return false;
}

bool ensureHaAuthReady(String& outError) {
  outError = "";

  if (WiFi.status() != WL_CONNECTED) {
    outError = "Wi-Fi disconnected";
    invalidateHaAuthProbeCache();
    return false;
  }

  const uint32_t nowMs = millis();
  if (haAuthValidated && (nowMs - haAuthValidatedAtMs) < 300000UL) {
    return true;
  }

  if (!homeAssistantAuthProbe(outError)) {
    invalidateHaAuthProbeCache();
    return false;
  }

  haAuthValidated = true;
  haAuthValidatedAtMs = nowMs;
  return true;
}

bool homeAssistantGetJsonDocument(const String& endpointPath, DynamicJsonDocument& outDoc, String& outError) {
  outDoc.clear();
  outError = "";

  const String baseUrl = trimmedConfig(HA_BASE_URL);
  const String authHeader = authHeaderValue();
  if (baseUrl.length() == 0 || authHeader.length() == 0) {
    outError = "HA config missing";
    return false;
  }

  const String endpoint = joinedUrl(baseUrl.c_str(), endpointPath);
  int code = 0;
  String response;
  bool requestOk = false;
  String transportError;

  if (endpoint.startsWith("http://")) {
    String contentType;
    requestOk = getRawOverHttp(
        endpoint,
        authHeader,
        code,
        contentType,
        response,
        transportError);
  } else {
    HTTPClient http;
    WiFiClient plainClient;
    WiFiClientSecure secureClient;
    if (!beginHttp(http, plainClient, secureClient, endpoint)) {
      outError = "HTTP begin failed";
      return false;
    }

    http.setReuse(false);
    http.setConnectTimeout(STT_CONNECT_TIMEOUT_MS);
    http.setTimeout(STT_IO_TIMEOUT_MS);
    http.addHeader("Authorization", authHeader);
    code = http.GET();
    response = (code >= 200 && code <= 599) ? http.getString() : "";
    requestOk = true;
    http.end();
  }

  if (!requestOk && code == 0) {
    code = HTTPC_ERROR_NOT_CONNECTED;
  }

  if (code < 200 || code > 299) {
    outError = String("HTTP ") + code;
    const String codeText = sttHttpErrorText(code);
    if (codeText.length() > 0) {
      outError += ": " + codeText;
    }
    if (!requestOk && transportError.length() > 0) {
      outError += ": " + clipText(transportError, 64);
    }
    if (code == 401 || code == 403) {
      invalidateHaAuthProbeCache();
    }
    if (response.length() > 0) {
      outError += ": " + clipText(response, 80);
    }
    return false;
  }

  if (response.length() == 0) {
    outError = "Empty JSON response";
    return false;
  }

  if (deserializeJson(outDoc, response)) {
    outError = "JSON parse failed";
    return false;
  }
  return true;
}

void refreshTodoFromHa() {
  if (WiFi.status() != WL_CONNECTED) {
    uiSetTodoStatus("Wi-Fi offline");
    return;
  }

  const String entityId = trimmedConfig(HA_TODO_ENTITY_ID);
  if (entityId.length() == 0) {
    uiSetTodoStatus("Set HA_TODO_ENTITY_ID");
    uiSetTodoItems("Add HA_TODO_ENTITY_ID in secrets.h");
    return;
  }

  DynamicJsonDocument doc(8192);
  String reqErr;
  const String pathBase = String("/api/todo/") + entityId;
  bool ok = homeAssistantGetJsonDocument(pathBase + "?status=needs_action", doc, reqErr);
  if (!ok) {
    ok = homeAssistantGetJsonDocument(pathBase, doc, reqErr);
  }
  if (!ok) {
    uiSetTodoStatus("Sync failed");
    uiSetTodoItems(reqErr);
    return;
  }

  JsonArray items;
  if (doc.is<JsonArray>()) {
    items = doc.as<JsonArray>();
  } else if (doc["items"].is<JsonArray>()) {
    items = doc["items"].as<JsonArray>();
  }

  if (items.isNull()) {
    uiSetTodoStatus("No items array");
    uiSetTodoItems("HA response did not contain to-do items.");
    return;
  }

  String lines;
  size_t shown = 0;
  for (JsonVariant item : items) {
    String status = item["status"] | "";
    status.trim();
    status.toLowerCase();
    if (status == "completed" || status == "done") {
      continue;
    }

    String title = item["summary"] | "";
    if (title.length() == 0) {
      title = item["title"] | "";
    }
    if (title.length() == 0) {
      title = item["name"] | "";
    }
    if (title.length() == 0) {
      title = item["item"] | "";
    }
    if (title.length() == 0) {
      continue;
    }

    String due = item["due"] | "";
    if (due.length() == 0) {
      due = item["due_date"] | "";
    }
    if (due.length() == 0) {
      due = item["due_datetime"] | "";
    }

    if (lines.length() > 0) {
      lines += "\n";
    }
    lines += String(shown + 1) + ". " + clipText(title, 68);
    if (due.length() > 0) {
      lines += "  (" + clipText(due, 26) + ")";
    }
    shown++;
    if (shown >= 10) {
      break;
    }
  }

  if (shown == 0) {
    lines = "No open to-do items.";
  }
  uiSetTodoItems(lines);
  uiSetTodoStatus(String("Synced ") + shown + (shown == 1 ? " item" : " items"));
}

void refreshCalendarFromHa() {
  if (WiFi.status() != WL_CONNECTED) {
    uiSetCalendarStatus("Wi-Fi offline");
    return;
  }

  const String entityId = trimmedConfig(HA_CALENDAR_ENTITY_ID);
  if (entityId.length() == 0) {
    uiSetCalendarStatus("Set HA_CALENDAR_ENTITY_ID");
    uiSetCalendarItems("Add HA_CALENDAR_ENTITY_ID in secrets.h");
    return;
  }

  DynamicJsonDocument doc(4096);
  String reqErr;
  if (!homeAssistantGetJsonDocument(String("/api/states/") + entityId, doc, reqErr)) {
    uiSetCalendarStatus("Sync failed");
    uiSetCalendarItems(reqErr);
    return;
  }

  String message = doc["attributes"]["message"] | "";
  if (message.length() == 0) {
    message = doc["attributes"]["title"] | "";
  }
  if (message.length() == 0) {
    message = doc["attributes"]["friendly_name"] | "";
  }
  String start = doc["attributes"]["start_time"] | "";
  if (start.length() == 0) {
    start = doc["attributes"]["start_date"] | "";
  }
  String end = doc["attributes"]["end_time"] | "";
  if (end.length() == 0) {
    end = doc["attributes"]["end_date"] | "";
  }
  String location = doc["attributes"]["location"] | "";
  String stateValue = doc["state"] | "";

  String lines;
  lines += "Next: ";
  lines += message.length() > 0 ? clipText(message, 72) : "(none)";
  if (start.length() > 0) {
    lines += "\nStart: " + clipText(start, 40);
  }
  if (end.length() > 0) {
    lines += "\nEnd: " + clipText(end, 40);
  }
  if (location.length() > 0) {
    lines += "\nWhere: " + clipText(location, 40);
  }
  if (stateValue.length() > 0) {
    lines += "\nState: " + clipText(stateValue, 24);
  }

  uiSetCalendarItems(lines);
  uiSetCalendarStatus("Synced next event");
}

void saveNotesData() {
  Preferences prefs;
  prefs.begin("voice_cfg", false);
  prefs.putString("notes_text", notesText);
  prefs.putString("notes_path", notesActivePath);
  prefs.putUInt("notes_idx", notesFileIndex);
  prefs.end();
}

void loadNotesData() {
  Preferences prefs;
  prefs.begin("voice_cfg", true);
  notesText = prefs.getString("notes_text", "");
  notesActivePath = prefs.getString("notes_path", "");
  notesFileIndex = prefs.getUInt("notes_idx", 0);
  prefs.end();
  notesActivePath.trim();
}

void saveTouchConfig() {
  Preferences prefs;
  prefs.begin("voice_cfg", false);
  prefs.putBool("touch_swapxy", touchSwapXY);
  prefs.putBool("touch_flipx", false);
  prefs.putBool("touch_fyp", false);
  prefs.putBool("touch_fyl", false);
  prefs.end();
}

void loadTouchConfig() {
  Preferences prefs;
  prefs.begin("voice_cfg", true);
  touchSwapXY = prefs.getBool("touch_swapxy", touchSwapXY);
  touchFlipX = false;
  touchFlipYPortrait = false;
  touchFlipYLandscape = false;
  prefs.end();
  touchRawMinX = 0xFFFF;
  touchRawMinY = 0xFFFF;
  touchRawMaxX = 0;
  touchRawMaxY = 0;
  touchRawSamples = 0;
  touchAutoAxisChecked = false;
  Serial.println(
      String("[TOUCH] cfg swap=") + (touchSwapXY ? "1" : "0") +
      " flipx=" + (touchFlipX ? "1" : "0") +
      " fyp=" + (touchFlipYPortrait ? "1" : "0") +
      " fyl=" + (touchFlipYLandscape ? "1" : "0"));
}

void appendNoteEntry(const char* source, const String& text) {
  String line = clipText(text, 180);
  line.trim();
  if (line.length() == 0) {
    uiSetNotesStatus(String(source) + ": nothing to add");
    return;
  }

  if (notesText.length() > 0) {
    notesText += "\n";
  }
  notesText += String("- ") + source + ": " + line;
  if (notesText.length() > NOTES_MAX_CHARS) {
    notesText.remove(0, notesText.length() - NOTES_MAX_CHARS);
  }
  if (uiTaNotesEditor) {
    lv_textarea_set_text(uiTaNotesEditor, notesText.c_str());
  }
  saveNotesData();
  uiSetNotesItems(notesActivePath.length() > 0 ? String("File: ") + notesActivePath : "File: (new note, unsaved)");
  uiSetNotesStatus(String("Added from ") + source);
}

uint32_t sdTranscribeRetryDelayMs(uint8_t failures) {
  if (failures == 0) {
    return 0;
  }
  uint32_t delayMs = 4000;
  uint8_t steps = failures > 1 ? static_cast<uint8_t>(failures - 1) : 0;
  if (steps > 5) {
    steps = 5;
  }
  while (steps > 0 && delayMs < SD_TRANSCRIBE_RETRY_MAX_MS) {
    if (delayMs > (SD_TRANSCRIBE_RETRY_MAX_MS / 2)) {
      delayMs = SD_TRANSCRIBE_RETRY_MAX_MS;
      break;
    }
    delayMs *= 2;
    steps--;
  }
  return delayMs;
}

void saveSdCaptureState() {
  Preferences prefs;
  prefs.begin("voice_cfg", false);
  prefs.putUInt("sd_cap_idx", sdCaptureIndex);
  prefs.putString("sd_last_cap", lastSdCapturePath);
  prefs.putString("sd_pending_stt", pendingSdTranscribePath);
  prefs.end();
}

void loadSdCaptureState() {
  Preferences prefs;
  prefs.begin("voice_cfg", true);
  sdCaptureIndex = prefs.getUInt("sd_cap_idx", 0);
  lastSdCapturePath = prefs.getString("sd_last_cap", "");
  pendingSdTranscribePath = prefs.getString("sd_pending_stt", "");
  prefs.end();
  lastSdCapturePath.trim();
  pendingSdTranscribePath.trim();
}

void setPendingSdTranscribePath(const String& path) {
  pendingSdTranscribePath = path;
  pendingSdTranscribePath.trim();
  sdTranscribeFailCount = 0;
  sdTranscribeNextAttemptAtMs = millis();
  saveSdCaptureState();
}

void clearPendingSdTranscribePath() {
  pendingSdTranscribePath = "";
  sdTranscribeFailCount = 0;
  sdTranscribeNextAttemptAtMs = 0;
  saveSdCaptureState();
}

bool initSdCard(String& outError) {
  outError = "";
  SD_MMC.end();
  delay(8);
  if (!SD_MMC.setPins(
          PIN_SD_CLK,
          PIN_SD_CMD,
          PIN_SD_D0,
          PIN_SD_D1,
          PIN_SD_D2,
          PIN_SD_D3)) {
    outError = "SD_MMC.setPins failed";
    return false;
  }

  struct SdInitAttempt {
    bool mode1bit;
    int freqKhz;
    const char* label;
  };

  const SdInitAttempt attempts[] = {
      {true, SDMMC_FREQ_DEFAULT, "1-bit default"},
      {true, SDMMC_FREQ_PROBING, "1-bit probing"},
      {false, SDMMC_FREQ_DEFAULT, "4-bit default"},
  };

  String attemptErrors;
  for (const auto& attempt : attempts) {
    SD_MMC.end();
    delay(6);
    if (!SD_MMC.begin("/sdcard", attempt.mode1bit, false, attempt.freqKhz, 5)) {
      if (attemptErrors.length() > 0) {
        attemptErrors += "; ";
      }
      attemptErrors += attempt.label;
      attemptErrors += " begin failed";
      continue;
    }

    const sdcard_type_t cardType = SD_MMC.cardType();
    if (cardType == CARD_NONE) {
      SD_MMC.end();
      if (attemptErrors.length() > 0) {
        attemptErrors += "; ";
      }
      attemptErrors += attempt.label;
      attemptErrors += " no card";
      continue;
    }

    if (!SD_MMC.exists("/voice") && !SD_MMC.mkdir("/voice")) {
      SD_MMC.end();
      if (attemptErrors.length() > 0) {
        attemptErrors += "; ";
      }
      attemptErrors += attempt.label;
      attemptErrors += " mkdir /voice failed";
      continue;
    }

    const uint64_t cardBytes = SD_MMC.cardSize();
    const uint64_t totalBytes = SD_MMC.totalBytes();
    const uint64_t usedBytes = SD_MMC.usedBytes();
    Serial.println(
        String("[SD] mount ok (") + attempt.label + ", " +
        (attempt.mode1bit ? "1-bit" : "4-bit") + ", " +
        String(attempt.freqKhz) + "kHz) size=" +
        String(static_cast<unsigned long long>(cardBytes / (1024ULL * 1024ULL))) + "MB" +
        " total=" + String(static_cast<unsigned long long>(totalBytes / (1024ULL * 1024ULL))) + "MB" +
        " used=" + String(static_cast<unsigned long long>(usedBytes / (1024ULL * 1024ULL))) + "MB");
    return true;
  }

  if (attemptErrors.length() == 0) {
    outError = "SD_MMC.begin failed";
  } else {
    outError = attemptErrors;
  }
  SD_MMC.end();
  return false;
}

String nextSdCapturePath() {
  for (uint16_t i = 0; i < 2000; ++i) {
    char path[52];
    snprintf(path, sizeof(path), "/voice/cap_%05lu.wav", static_cast<unsigned long>(sdCaptureIndex++));
    if (!SD_MMC.exists(path)) {
      saveSdCaptureState();
      return String(path);
    }
  }
  return String("/voice/cap_fallback.wav");
}

String nextSdNotePath() {
  for (uint16_t i = 0; i < 2000; ++i) {
    char path[48];
    snprintf(path, sizeof(path), "/notes/note_%05lu.txt", static_cast<unsigned long>(notesFileIndex++));
    if (!SD_MMC.exists(path)) {
      saveNotesData();
      return String(path);
    }
  }
  return String("/notes/note_fallback.txt");
}

bool saveNotesDraftToSd(String& outPath, String& outError) {
  outPath = "";
  outError = "";
  if (!uiTaNotesEditor) {
    outError = "notes editor not ready";
    return false;
  }

  const String text = String(lv_textarea_get_text(uiTaNotesEditor));
  String trimmed = text;
  trimmed.trim();
  if (trimmed.length() == 0) {
    outError = "note is empty";
    return false;
  }

  if (!sdReady) {
    String sdErr;
    sdReady = initSdCard(sdErr);
    if (!sdReady) {
      outError = sdErr.length() ? sdErr : "SD mount failed";
      return false;
    }
  }

  if (!SD_MMC.exists("/notes") && !SD_MMC.mkdir("/notes")) {
    outError = "mkdir /notes failed";
    return false;
  }

  if (notesActivePath.length() == 0) {
    notesActivePath = nextSdNotePath();
  }

  SD_MMC.remove(notesActivePath);
  File file = SD_MMC.open(notesActivePath, FILE_WRITE);
  if (!file) {
    outError = "open failed";
    return false;
  }

  const size_t expectedBytes = text.length();
  const size_t wrote = file.write(reinterpret_cast<const uint8_t*>(text.c_str()), expectedBytes);
  file.close();
  if (wrote != expectedBytes) {
    outError = "write failed";
    return false;
  }

  notesText = text;
  saveNotesData();
  outPath = notesActivePath;
  return true;
}

String transcriptPathForWav(const String& wavPath) {
  String base = wavPath;
  const int slashPos = base.lastIndexOf('/');
  if (slashPos >= 0 && slashPos < (base.length() - 1)) {
    base = base.substring(slashPos + 1);
  }
  const int dotPos = base.lastIndexOf('.');
  if (dotPos > 0) {
    base = base.substring(0, dotPos);
  }
  if (base.length() == 0) {
    base = "transcript";
  }
  return String("/transcripts/") + base + ".txt";
}

bool saveTranscriptTextToSd(
    const String& wavPath,
    const String& transcript,
    String& outPath,
    String& outError) {
  outPath = "";
  outError = "";
  if (!sdReady) {
    outError = "SD not ready";
    return false;
  }
  if (transcript.length() == 0) {
    outError = "transcript empty";
    return false;
  }
  if (!SD_MMC.exists("/transcripts") && !SD_MMC.mkdir("/transcripts")) {
    outError = "mkdir /transcripts failed";
    return false;
  }

  outPath = transcriptPathForWav(wavPath);
  SD_MMC.remove(outPath);
  File file = SD_MMC.open(outPath, FILE_WRITE);
  if (!file) {
    outError = "open failed";
    return false;
  }

  file.print("Source: ");
  file.println(wavPath);
  file.println();
  file.print(transcript);
  file.close();
  return true;
}

bool saveCaptureToSd(
    const int16_t* samples,
    size_t sampleCount,
    String& outPath,
    String& outError) {
  outPath = "";
  outError = "";
  if (!sdReady) {
    outError = "SD not ready";
    return false;
  }
  if (!samples || sampleCount == 0) {
    outError = "no samples";
    return false;
  }

  outPath = nextSdCapturePath();
  File file = SD_MMC.open(outPath, FILE_WRITE);
  if (!file) {
    outError = "open failed";
    return false;
  }

  const size_t dataBytes = sampleCount * sizeof(int16_t);
  uint8_t wavHeader[44] = {0};
  writeWavHeader(wavHeader, dataBytes, CAPTURE_SAMPLE_RATE);

  size_t written = file.write(wavHeader, sizeof(wavHeader));
  if (written != sizeof(wavHeader)) {
    file.close();
    outError = "header write failed";
    return false;
  }

  written = file.write(reinterpret_cast<const uint8_t*>(samples), dataBytes);
  file.close();
  if (written != dataBytes) {
    outError = "audio write failed";
    return false;
  }

  lastSdCapturePath = outPath;
  saveSdCaptureState();
  return true;
}

void uiSetRecorderStatus(const String& text) {
  if (uiLabelRecorderStatus) {
    lv_label_set_text(uiLabelRecorderStatus, clipText(text, 64).c_str());
  }
  uiDirty = true;
}

const char* sdRecorderBaseName(const char* path) {
  if (!path || path[0] == '\0') {
    return "(none)";
  }
  const char* slash = strrchr(path, '/');
  return slash ? (slash + 1) : path;
}

void uiRefreshSdRecorderLabels() {
  if (uiLabelRecorderSelected) {
    if (sdRecorderFileCount == 0 || sdRecorderSelected < 0 ||
        sdRecorderSelected >= sdRecorderFileCount) {
      lv_label_set_text(uiLabelRecorderSelected, "Selected: (none)");
    } else {
      const char* path = sdRecorderFiles[sdRecorderSelected];
      const String selectedLine =
          String("Selected: ") + sdRecorderBaseName(path) +
          "  (" + String(sdRecorderSelected + 1) + "/" + String(sdRecorderFileCount) + ")";
      lv_label_set_text(uiLabelRecorderSelected, clipText(selectedLine, 62).c_str());
    }
  }

  if (uiLabelRecorderList) {
    if (sdRecorderFileCount == 0) {
      lv_label_set_text(uiLabelRecorderList, "No /voice/*.wav files");
    } else {
      int16_t start = sdRecorderSelected - 1;
      if (start < 0) {
        start = 0;
      }
      if ((start + 4) > sdRecorderFileCount) {
        start = sdRecorderFileCount - 4;
      }
      if (start < 0) {
        start = 0;
      }

      String lines;
      for (int16_t i = start; i < sdRecorderFileCount && i < (start + 4); ++i) {
        if (lines.length() > 0) {
          lines += "\n";
        }
        lines += (i == sdRecorderSelected) ? "> " : "  ";
        lines += sdRecorderBaseName(sdRecorderFiles[i]);
      }
      lv_label_set_text(uiLabelRecorderList, clipText(lines, 140).c_str());
    }
  }
  uiDirty = true;
}

void refreshSdRecorderFileList(bool preserveSelection) {
  char selectedPath[SD_RECORDER_PATH_MAX] = {0};
  if (preserveSelection &&
      sdRecorderFileCount > 0 &&
      sdRecorderSelected >= 0 &&
      sdRecorderSelected < sdRecorderFileCount) {
    strncpy(selectedPath, sdRecorderFiles[sdRecorderSelected], sizeof(selectedPath) - 1);
  }

  sdRecorderFileCount = 0;
  sdRecorderSelected = -1;

  if (!sdReady) {
    uiRefreshSdRecorderLabels();
    return;
  }

  File dir = SD_MMC.open("/voice");
  if (!dir || !dir.isDirectory()) {
    if (dir) {
      dir.close();
    }
    uiRefreshSdRecorderLabels();
    return;
  }

  while (true) {
    File entry = dir.openNextFile();
    if (!entry) {
      break;
    }
    if (!entry.isDirectory() && sdRecorderFileCount < SD_RECORDER_FILE_MAX) {
      String fullPath = entry.name();
      if (!fullPath.startsWith("/")) {
        fullPath = String("/voice/") + fullPath;
      }
      String lower = fullPath;
      lower.toLowerCase();
      if (lower.endsWith(".wav")) {
        strncpy(
            sdRecorderFiles[sdRecorderFileCount],
            fullPath.c_str(),
            SD_RECORDER_PATH_MAX - 1);
        sdRecorderFiles[sdRecorderFileCount][SD_RECORDER_PATH_MAX - 1] = '\0';
        sdRecorderFileCount++;
      }
    }
    entry.close();
  }
  dir.close();

  // Newest recordings sort first because names are cap_00001.wav...
  for (uint8_t i = 0; i < sdRecorderFileCount; ++i) {
    for (uint8_t j = static_cast<uint8_t>(i + 1); j < sdRecorderFileCount; ++j) {
      if (strcmp(sdRecorderFiles[j], sdRecorderFiles[i]) > 0) {
        char tmp[SD_RECORDER_PATH_MAX];
        memcpy(tmp, sdRecorderFiles[i], sizeof(tmp));
        memcpy(sdRecorderFiles[i], sdRecorderFiles[j], sizeof(tmp));
        memcpy(sdRecorderFiles[j], tmp, sizeof(tmp));
      }
    }
  }

  if (sdRecorderFileCount > 0) {
    sdRecorderSelected = 0;
    if (selectedPath[0] != '\0') {
      for (uint8_t i = 0; i < sdRecorderFileCount; ++i) {
        if (strcmp(sdRecorderFiles[i], selectedPath) == 0) {
          sdRecorderSelected = i;
          break;
        }
      }
    }
  }

  sdRecorderListDirty = false;
  uiRefreshSdRecorderLabels();
}

bool homeAssistantStt(const int16_t* samples, size_t sampleCount, String& outText, String& outError) {
  outText = "";
  outError = "";

  if (!isHomeAssistantConfigured()) {
    outError = "HA not configured";
    return false;
  }

  const String baseUrl = trimmedConfig(HA_BASE_URL);
  const String sttProvider = trimmedConfig(HA_STT_PROVIDER);
  const String authHeader = authHeaderValue();
  if (baseUrl.length() == 0 || sttProvider.length() == 0 || authHeader.length() == 0) {
    outError = "HA config missing";
    return false;
  }

  const String endpoint = joinedUrl(baseUrl.c_str(), String("/api/stt/") + sttProvider);

  const auto tryLanguage = [&](const String& language, String& languageError) -> bool {
    const String speechHeader = String("language=") + language +
                                ";format=wav;codec=pcm;bit_rate=16;sample_rate=16000;channel=1";
    const size_t shortSampleLimit = static_cast<size_t>(CAPTURE_SAMPLE_RATE) * 4;
    size_t sendSampleCount = sampleCount;
    bool shortenedPayloadTried = false;

    for (uint8_t retry = 0; retry <= STT_MAX_RETRIES; ++retry) {
      if (WiFi.status() != WL_CONNECTED) {
        languageError = "Wi-Fi disconnected";
        return false;
      }

      const size_t wavDataBytes = sendSampleCount * sizeof(int16_t);
      const size_t wavTotalBytes = 44 + wavDataBytes;
      int code = 0;
      String response;
      bool requestOk = false;

      if (endpoint.startsWith("http://")) {
        String rawError;
        requestOk = postSttPcmOverRawHttp(
            endpoint,
            authHeader,
            speechHeader,
            samples,
            sendSampleCount,
            code,
            response,
            rawError);
        if (!requestOk && rawError.length() > 0) {
          Serial.println(String("[STT] raw-http error: ") + rawError);
        }
      } else {
        HTTPClient http;
        WiFiClient plainClient;
        WiFiClientSecure secureClient;
        if (!beginHttp(http, plainClient, secureClient, endpoint)) {
          languageError = "HTTP begin failed";
          return false;
        }

        http.setReuse(false);
        http.useHTTP10(true);
        http.setConnectTimeout(STT_CONNECT_TIMEOUT_MS);
        http.setTimeout(STT_IO_TIMEOUT_MS);
        http.addHeader("Authorization", authHeader);
        http.addHeader("Content-Type", "audio/wav");
        http.addHeader("X-Speech-Content", speechHeader);

        WavUploadStream wavStream(samples, sendSampleCount, CAPTURE_SAMPLE_RATE);
        code = http.sendRequest("POST", &wavStream, wavStream.totalSize());
        response = (code >= 200 && code <= 599) ? http.getString() : "";
        requestOk = true;
        http.end();
      }
      if (!requestOk && code == 0) {
        code = HTTPC_ERROR_NOT_CONNECTED;
      }

      if (code >= 200 && code <= 299) {
        DynamicJsonDocument doc(2048);
        if (deserializeJson(doc, response)) {
          languageError = "STT JSON parse failed";
          return false;
        }

        const String result = doc["result"] | "success";
        outText = doc["text"] | "";
        outText.trim();
        if (result == "success" && outText.length() > 0) {
          return true;
        }

        languageError = "STT result empty";
        return false;
      }

      languageError = String("STT HTTP ") + code;
      const String codeText = sttHttpErrorText(code);
      if (codeText.length() > 0) {
        languageError += ": " + codeText;
      }
      if (response.length() > 0) {
        languageError += ": " + clipText(response, 80);
      }
      if (code == 401 || code == 403) {
        invalidateHaAuthProbeCache();
      }

      Serial.println(
          String("[STT] lang=") + language +
          " retry=" + retry +
          " payload_bytes=" + wavTotalBytes +
          " code=" + code +
          " err=" + languageError);

      const bool retryableTransport = isRetryableSttTransportError(code);
      const bool retryableServer = (code >= 500 && code <= 599);

      if ((retryableTransport || retryableServer) &&
          !shortenedPayloadTried &&
          sendSampleCount > shortSampleLimit) {
        shortenedPayloadTried = true;
        sendSampleCount = shortSampleLimit;
        Serial.println(
            String("[STT] retry with short payload samples=") + sendSampleCount +
            " seconds=" + String(sendSampleCount / static_cast<float>(CAPTURE_SAMPLE_RATE), 1));
        delay(120);
        continue;
      }

      if ((retryableTransport || retryableServer) && retry < STT_MAX_RETRIES) {
        delay(200 + retry * 200);
        continue;
      }
      return false;
    }

    return false;
  };

  String preferredLanguage = baseLanguageTag(String(HA_LANGUAGE));
  preferredLanguage.trim();
  if (preferredLanguage.length() == 0) {
    preferredLanguage = String(HA_LANGUAGE);
    preferredLanguage.trim();
  }
  String preferredError;
  if (tryLanguage(preferredLanguage, preferredError)) {
    return true;
  }

  const String fallback = baseLanguageTag(preferredLanguage);
  if (fallback.length() == 0 || fallback == preferredLanguage) {
    outError = preferredError;
    return false;
  }

  String fallbackError;
  if (tryLanguage(fallback, fallbackError)) {
    Serial.println(
        String("[STT] fallback language ") + preferredLanguage + " -> " + fallback);
    return true;
  }

  outError = clipText(
      preferredError + " | fallback(" + fallback + "): " + fallbackError,
      150);
  return false;
}

bool homeAssistantConversation(const String& text, String& outReply, String& outError) {
  outReply = "";
  outError = "";

  if (!isHomeAssistantConfigured()) {
    outError = "HA not configured";
    return false;
  }

  const String baseUrl = trimmedConfig(HA_BASE_URL);
  const String authHeader = authHeaderValue();
  if (baseUrl.length() == 0 || authHeader.length() == 0) {
    outError = "HA config missing";
    return false;
  }

  const String endpoint = joinedUrl(baseUrl.c_str(), "/api/conversation/process");
  DynamicJsonDocument req(768);
  req["text"] = text;
  req["language"] = HA_LANGUAGE;
  if (strlen(HA_AGENT_ID) > 0) {
    req["agent_id"] = HA_AGENT_ID;
  }
  if (haConversationId.length() > 0) {
    req["conversation_id"] = haConversationId;
  }

  String body;
  serializeJson(req, body);

  int code = 0;
  String response;
  String transportError;
  bool requestOk = false;
  if (endpoint.startsWith("http://")) {
    requestOk = postJsonOverRawHttp(
        endpoint,
        authHeader,
        body,
        code,
        response,
        transportError);
    if (!requestOk && transportError.length() > 0) {
      Serial.println(String("[CONV] raw-http error: ") + transportError);
    }
  } else {
    HTTPClient http;
    WiFiClient plainClient;
    WiFiClientSecure secureClient;
    if (!beginHttp(http, plainClient, secureClient, endpoint)) {
      outError = "Conversation HTTP begin failed";
      return false;
    }

    http.setReuse(false);
    http.setConnectTimeout(STT_CONNECT_TIMEOUT_MS);
    http.setTimeout(STT_IO_TIMEOUT_MS);
    http.addHeader("Authorization", authHeader);
    http.addHeader("Content-Type", "application/json");

    code = http.POST(body);
    response = (code >= 200 && code <= 599) ? http.getString() : "";
    requestOk = true;
    http.end();
  }
  if (!requestOk && code == 0) {
    code = HTTPC_ERROR_NOT_CONNECTED;
  }

  if (code < 200 || code > 299) {
    outError = String("Conversation HTTP ") + code;
    const String codeText = sttHttpErrorText(code);
    if (codeText.length() > 0) {
      outError += ": " + codeText;
    }
    if (!requestOk && transportError.length() > 0) {
      outError += ": " + clipText(transportError, 64);
    }
    if (code == 401 || code == 403) {
      invalidateHaAuthProbeCache();
    }
    if (response.length() > 0) {
      outError += ": " + clipText(response, 80);
    }
    return false;
  }

  DynamicJsonDocument doc(4096);
  if (deserializeJson(doc, response)) {
    outError = "Conversation JSON parse failed";
    return false;
  }

  String nextConversationId = doc["conversation_id"] | "";
  nextConversationId.trim();
  if (nextConversationId.length() > 0) {
    haConversationId = nextConversationId;
  }

  outReply = doc["response"]["speech"]["plain"]["speech"] | "";
  if (outReply.length() == 0 && doc["response"]["speech"].is<const char*>()) {
    outReply = doc["response"]["speech"].as<const char*>();
  }
  if (outReply.length() == 0) {
    outReply = doc["response"]["data"]["message"] | "";
  }

  outReply.trim();
  if (outReply.length() == 0) {
    outError = "Conversation reply empty";
    return false;
  }

  return true;
}

bool normalizeUrl(String& url) {
  if (url.length() == 0) {
    return false;
  }
  const String baseUrl = trimmedConfig(HA_BASE_URL);
  if (baseUrl.length() == 0) {
    return false;
  }
  if (!url.startsWith("http://") && !url.startsWith("https://")) {
    if (!url.startsWith("/")) {
      url = "/" + url;
    }
    url = joinedUrl(baseUrl.c_str(), url);
  }
  return true;
}

bool homeAssistantTtsGetUrl(const String& text, String& outUrl, String& outError) {
  outUrl = "";
  outError = "";

  if (!isHomeAssistantConfigured()) {
    outError = "HA not configured";
    return false;
  }
  const String baseUrl = trimmedConfig(HA_BASE_URL);
  const String authHeader = authHeaderValue();
  const String ttsEngine = trimmedConfig(HA_TTS_ENGINE_ID);
  if (baseUrl.length() == 0 || authHeader.length() == 0) {
    outError = "HA config missing";
    return false;
  }

  if (ttsEngine.length() == 0) {
    outError = "TTS engine not configured";
    return false;
  }

  const String endpoint = joinedUrl(baseUrl.c_str(), "/api/tts_get_url");
  const String configuredLang = trimmedConfig(HA_LANGUAGE);
  const String preferredLang = ttsLanguageTag(configuredLang);
  const String configuredVoice = trimmedConfig(HA_TTS_VOICE);
  const String configuredGender = trimmedConfig(HA_TTS_GENDER);

  const auto fetchUrl = [&](const String& language, bool preferWav, const String& voiceOption, String& attemptError) -> bool {
    DynamicJsonDocument req(768);
    req["engine_id"] = ttsEngine;
    req["message"] = text;
    if (language.length() > 0) {
      req["language"] = language;
    }
    if (preferWav || voiceOption.length() > 0) {
      JsonObject options = req.createNestedObject("options");
      if (preferWav) {
        options["preferred_format"] = "wav";
      }
      if (voiceOption.length() > 0) {
        options["voice"] = voiceOption;
      }
      if (configuredGender.length() > 0) {
        options["gender"] = configuredGender;
      }
    }

    String body;
    serializeJson(req, body);

    int code = 0;
    String response;
    String transportError;
    bool requestOk = false;
    if (endpoint.startsWith("http://")) {
      requestOk = postJsonOverRawHttp(
          endpoint,
          authHeader,
          body,
          code,
          response,
          transportError);
      if (!requestOk && transportError.length() > 0) {
        Serial.println(String("[TTS] raw-http error: ") + transportError);
      }
    } else {
      HTTPClient http;
      WiFiClient plainClient;
      WiFiClientSecure secureClient;
      if (!beginHttp(http, plainClient, secureClient, endpoint)) {
        attemptError = "TTS URL begin failed";
        return false;
      }

      http.setReuse(false);
      http.setConnectTimeout(STT_CONNECT_TIMEOUT_MS);
      http.setTimeout(STT_IO_TIMEOUT_MS);
      http.addHeader("Authorization", authHeader);
      http.addHeader("Content-Type", "application/json");

      code = http.POST(body);
      response = (code >= 200 && code <= 599) ? http.getString() : "";
      requestOk = true;
      http.end();
    }
    if (!requestOk && code == 0) {
      code = HTTPC_ERROR_NOT_CONNECTED;
    }

    if (code < 200 || code > 299) {
      attemptError = String("TTS URL HTTP ") + code;
      const String codeText = sttHttpErrorText(code);
      if (codeText.length() > 0) {
        attemptError += ": " + codeText;
      }
      if (!requestOk && transportError.length() > 0) {
        attemptError += ": " + clipText(transportError, 64);
      }
      if (code == 401 || code == 403) {
        invalidateHaAuthProbeCache();
      }
      if (response.length() > 0) {
        attemptError += ": " + clipText(response, 80);
      }
      return false;
    }

    DynamicJsonDocument doc(2048);
    if (deserializeJson(doc, response)) {
      attemptError = "TTS URL JSON parse failed";
      return false;
    }

    outUrl = doc["url"] | "";
    if (outUrl.length() == 0) {
      outUrl = doc["path"] | "";
    }
    if (!normalizeUrl(outUrl)) {
      attemptError = "TTS URL missing";
      return false;
    }

    String loweredUrl = outUrl;
    loweredUrl.toLowerCase();
    if (loweredUrl.endsWith(".mp3")) {
      attemptError = "TTS returned MP3 URL";
      return false;
    }

    return true;
  };

  const auto nextVoiceCandidate = [&](size_t& cursor) -> String {
    while (cursor < static_cast<size_t>(configuredVoice.length())) {
      const int sep = configuredVoice.indexOf('|', static_cast<int>(cursor));
      String candidate;
      if (sep < 0) {
        candidate = configuredVoice.substring(static_cast<int>(cursor));
        cursor = configuredVoice.length();
      } else {
        candidate = configuredVoice.substring(static_cast<int>(cursor), sep);
        cursor = static_cast<size_t>(sep + 1);
      }
      candidate.trim();
      if (candidate.length() > 0) {
        return candidate;
      }
    }
    return "";
  };

  const auto tryFetch = [&](const String& language, bool preferWav, String& attemptError) -> bool {
    if (configuredVoice.length() > 0) {
      size_t voiceCursor = 0;
      while (true) {
        const String voiceCandidate = nextVoiceCandidate(voiceCursor);
        if (voiceCandidate.length() == 0) {
          break;
        }
        if (fetchUrl(language, preferWav, voiceCandidate, attemptError)) {
          return true;
        }
        Serial.println(
            String("[TTS] voice option '") + voiceCandidate +
            "' failed, trying next: " + attemptError);
      }
      Serial.println(String("[TTS] voice options failed, retry default voice: ") + attemptError);
    }
    return fetchUrl(language, preferWav, "", attemptError);
  };

  String attemptError;
  if (tryFetch(preferredLang, true, attemptError)) {
    return true;
  }

  if (configuredLang.length() > 0 && configuredLang != preferredLang) {
    if (tryFetch(configuredLang, true, attemptError)) {
      return true;
    }
  }

  if (tryFetch("", true, attemptError)) {
    return true;
  }

  outError = attemptError;
  return false;
}

bool homeAssistantPlayTtsWav(const String& ttsUrl, String& outError) {
  outError = "";
  const String authHeader = authHeaderValue();
  if (authHeader.length() == 0) {
    outError = "HA token missing";
    return false;
  }

  String resolved = ttsUrl;
  if (!normalizeUrl(resolved)) {
    outError = "TTS URL invalid";
    return false;
  }

  if (resolved.startsWith("http://")) {
    int code = 0;
    String contentType;
    String wavBody;
    String transportError;
    if (!getRawOverHttp(
            resolved,
            authHeader,
            code,
            contentType,
            wavBody,
            transportError)) {
      outError = String("TTS WAV raw GET failed");
      if (transportError.length() > 0) {
        outError += ": " + clipText(transportError, 72);
      }
      return false;
    }

    if (code < 200 || code > 299) {
      outError = String("TTS WAV HTTP ") + code;
      if (code == 401 || code == 403) {
        invalidateHaAuthProbeCache();
      }
      if (wavBody.length() > 0) {
        outError += ": " + clipText(wavBody, 80);
      }
      return false;
    }

    if (contentType.length() > 0 &&
        contentType.indexOf("audio/wav") < 0 &&
        contentType.indexOf("audio/x-wav") < 0 &&
        contentType.indexOf("audio/wave") < 0) {
      outError = "TTS content-type not WAV: " + clipText(contentType, 34);
      return false;
    }

    if (wavBody.length() == 0) {
      outError = "TTS WAV body empty";
      return false;
    }
    if (wavBody.length() > TTS_RAW_HTTP_MAX_WAV_BYTES) {
      outError = String("TTS WAV too large: ") + wavBody.length();
      return false;
    }

    MemoryReadStream wavStream(
        reinterpret_cast<const uint8_t*>(wavBody.c_str()),
        wavBody.length());
    const uint32_t playStartMs = millis();
    const bool ok = playWavFromStream(wavStream, outError, STAGE_TIMEOUT_SPEAKING_MS);
    Serial.println(
        String("[TTS] raw_wav_bytes=") + wavBody.length() +
        " play_ms=" + (millis() - playStartMs) +
        " ok=" + (ok ? "1" : "0"));
    return ok;
  }

  HTTPClient http;
  WiFiClient plainClient;
  WiFiClientSecure secureClient;
  if (!beginHttp(http, plainClient, secureClient, resolved)) {
    outError = "TTS WAV begin failed";
    return false;
  }

  http.setReuse(false);
  http.useHTTP10(true);
  http.setConnectTimeout(STT_CONNECT_TIMEOUT_MS);
  http.setTimeout(STT_IO_TIMEOUT_MS);
  http.addHeader("Authorization", authHeader);
  const char* wantedHeaders[] = {"Content-Type"};
  http.collectHeaders(wantedHeaders, 1);

  const int code = http.GET();
  if (code < 200 || code > 299) {
    outError = String("TTS WAV HTTP ") + code;
    if (code == 401 || code == 403) {
      invalidateHaAuthProbeCache();
    }
    const String body = (code >= 200 && code <= 599) ? http.getString() : "";
    if (body.length() > 0) {
      outError += ": " + clipText(body, 80);
    }
    http.end();
    return false;
  }

  const String contentType = http.header("Content-Type");
  if (contentType.length() > 0 &&
      contentType.indexOf("audio/wav") < 0 &&
      contentType.indexOf("audio/x-wav") < 0 &&
      contentType.indexOf("audio/wave") < 0) {
    outError = "TTS content-type not WAV: " + clipText(contentType, 34);
    http.end();
    return false;
  }

  Stream* wavStream = http.getStreamPtr();
  if (!wavStream) {
    outError = "TTS stream missing";
    http.end();
    return false;
  }

  wavStream->setTimeout(TTS_STREAM_READ_TIMEOUT_MS);
  const uint32_t playStartMs = millis();
  const bool ok = playWavFromStream(*wavStream, outError, STAGE_TIMEOUT_SPEAKING_MS);
  Serial.println(
      String("[TTS] wav_play_ms=") + (millis() - playStartMs) +
      " ok=" + (ok ? "1" : "0"));
  http.end();
  return ok;
}

void registerWifiEventDebugHandlers() {
  WiFi.onEvent(
      [](WiFiEvent_t event, WiFiEventInfo_t info) {
        if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
          wifiLastDisconnectReason = info.wifi_sta_disconnected.reason;
          wifiLastDisconnectAtMs = millis();
          const char* reasonName =
              WiFi.disconnectReasonName(static_cast<wifi_err_reason_t>(wifiLastDisconnectReason));
          Serial.println(
              String("[WIFI_EVT] disconnect reason=") + wifiLastDisconnectReason +
              " (" + (reasonName ? reasonName : "unknown") + ")");
        } else if (event == ARDUINO_EVENT_WIFI_STA_CONNECTED) {
          Serial.println(
              String("[WIFI_EVT] connected chan=") +
              info.wifi_sta_connected.channel +
              " auth=" + info.wifi_sta_connected.authmode);
        } else if (event == ARDUINO_EVENT_WIFI_STA_GOT_IP) {
          Serial.println(String("[WIFI_EVT] got_ip ") + WiFi.localIP().toString());
        } else if (event == ARDUINO_EVENT_WIFI_STA_LOST_IP) {
          Serial.println("[WIFI_EVT] lost_ip");
        }
      },
      ARDUINO_EVENT_MAX);
}

bool isWifiAuthFailureReason(uint8_t reasonCode) {
  switch (reasonCode) {
    case 2:   // AUTH_EXPIRE
    case 15:  // 4WAY_HANDSHAKE_TIMEOUT
    case 23:  // 802_1X_AUTH_FAILED
    case 204: // HANDSHAKE_TIMEOUT / AUTH_FAIL (ESP extension reasons)
      return true;
    default:
      return false;
  }
}

String formatMacAddress(const uint8_t* macAddr, size_t macLen) {
  if (!macAddr || macLen < 6) {
    return "";
  }
  char out[18];
  snprintf(
      out,
      sizeof(out),
      "%02X:%02X:%02X:%02X:%02X:%02X",
      macAddr[0],
      macAddr[1],
      macAddr[2],
      macAddr[3],
      macAddr[4],
      macAddr[5]);
  return String(out);
}

bool selectWifiConnectTarget(const String& targetSsid, uint8_t* outBssid, int32_t& outChannel, int32_t& outRssi) {
  outChannel = 0;
  outRssi = -127;
  if (!outBssid || targetSsid.length() == 0) {
    return false;
  }

  const int count = WiFi.scanNetworks(false, true);
  if (count <= 0) {
    if (count < 0) {
      Serial.println(String("[WIFI] target scan failed code=") + count);
    }
    return false;
  }

  struct WifiTargetCandidate {
    uint8_t bssid[6];
    int32_t channel;
    int32_t rssi;
  };
  WifiTargetCandidate candidates[6] = {};
  uint8_t candidateCount = 0;

  for (int i = 0; i < count; ++i) {
    if (WiFi.SSID(i) != targetSsid) {
      continue;
    }
    const uint8_t* candidateBssid = WiFi.BSSID(i);
    if (!candidateBssid) {
      continue;
    }
    const int32_t candidateRssi = WiFi.RSSI(i);

    uint8_t insertAt = candidateCount;
    for (uint8_t slot = 0; slot < candidateCount; ++slot) {
      if (candidateRssi > candidates[slot].rssi) {
        insertAt = slot;
        break;
      }
    }

    if (insertAt < 6) {
      const uint8_t end = candidateCount < 6 ? candidateCount : 5;
      for (int shift = end; shift > static_cast<int>(insertAt); --shift) {
        candidates[shift] = candidates[shift - 1];
      }
      memcpy(candidates[insertAt].bssid, candidateBssid, 6);
      candidates[insertAt].channel = WiFi.channel(i);
      candidates[insertAt].rssi = candidateRssi;
      if (candidateCount < 6) {
        candidateCount++;
      }
    }
  }

  if (candidateCount == 0) {
    WiFi.scanDelete();
    return false;
  }

  const uint8_t chosenIndex = wifiConnectTargetRotate % candidateCount;
  wifiConnectTargetRotate = (chosenIndex + 1) % candidateCount;

  for (uint8_t i = 0; i < candidateCount; ++i) {
    Serial.println(
        String("[WIFI] candidate[") + i +
        "] " + formatMacAddress(candidates[i].bssid, 6) +
        " ch=" + candidates[i].channel +
        " rssi=" + candidates[i].rssi +
        (i == chosenIndex ? " <- selected" : ""));
  }

  memcpy(outBssid, candidates[chosenIndex].bssid, 6);
  outChannel = candidates[chosenIndex].channel;
  outRssi = candidates[chosenIndex].rssi;

  WiFi.scanDelete();
  return true;
}

bool isSsidVisibleNow(const String& targetSsid) {
  if (targetSsid.length() == 0) {
    return false;
  }
  const int count = WiFi.scanNetworks(false, true);
  if (count <= 0) {
    if (count < 0) {
      Serial.println(String("[WIFI] visibility scan failed code=") + count);
    }
    return false;
  }

  bool found = false;
  for (int i = 0; i < count; ++i) {
    if (WiFi.SSID(i) == targetSsid) {
      found = true;
      break;
    }
  }
  WiFi.scanDelete();
  return found;
}

void maybeLogWifiScan(const String& targetSsid, bool force) {
  if (targetSsid.length() == 0) {
    return;
  }
  const uint32_t nowMs = millis();
  if (!force && (nowMs - wifiLastScanAtMs) < 12000) {
    return;
  }
  wifiLastScanAtMs = nowMs;

  Serial.println(String("[WIFI] scan start target='") + targetSsid + "'");
  const int count = WiFi.scanNetworks(false, true);
  if (count < 0) {
    Serial.println(String("[WIFI] scan failed code=") + count);
    return;
  }

  bool targetFound = false;
  for (int i = 0; i < count; ++i) {
    const String ssid = WiFi.SSID(i);
    if (ssid == targetSsid) {
      targetFound = true;
      Serial.println(
          String("[WIFI] target seen rssi=") + WiFi.RSSI(i) +
          " ch=" + WiFi.channel(i) +
          " enc=" + static_cast<int>(WiFi.encryptionType(i)));
    }
  }

  if (!targetFound) {
    Serial.println("[WIFI] target not seen in scan");
  }

  const int previewCount = count < 5 ? count : 5;
  for (int i = 0; i < previewCount; ++i) {
    Serial.println(
        String("[WIFI] ap[") + i +
        "] '" + WiFi.SSID(i) +
        "' rssi=" + WiFi.RSSI(i) +
        " ch=" + WiFi.channel(i) +
        " enc=" + static_cast<int>(WiFi.encryptionType(i)));
  }
  WiFi.scanDelete();
}

void loadWifiConfig() {
  Preferences prefs;
  prefs.begin("voice_cfg", true);
  const bool hasSavedSsid = prefs.isKey("wifi_ssid");
  const bool hasSavedPassword = prefs.isKey("wifi_pwd");
  wifiProfileFromPrefs = hasSavedSsid || hasSavedPassword;
  wifiFallbackToSecretsAttempted = false;
  configuredSsid = prefs.getString("wifi_ssid", WIFI_SSID);
  configuredPassword = prefs.getString("wifi_pwd", WIFI_PASSWORD);
  prefs.end();

  configuredSsid.replace("\r", "");
  configuredSsid.replace("\n", "");
  configuredSsid.trim();
  configuredPassword.replace("\r", "");
  configuredPassword.replace("\n", "");

  Serial.println(
      String("[WIFI] profile source=") +
      (wifiProfileFromPrefs ? "prefs" : "secrets") +
      " ssid='" + configuredSsid +
      "' pwd_len=" + configuredPassword.length());
}

void saveWifiConfig(const String& ssid, const String& password) {
  Preferences prefs;
  prefs.begin("voice_cfg", false);
  prefs.putString("wifi_ssid", ssid);
  prefs.putString("wifi_pwd", password);
  prefs.end();
}

void clearWifiConfig() {
  Preferences prefs;
  prefs.begin("voice_cfg", false);
  prefs.remove("wifi_ssid");
  prefs.remove("wifi_pwd");
  prefs.end();
}

bool connectToWifi(const String& ssid, const String& password, uint32_t timeoutMs) {
  if (ssid.length() == 0) {
    return false;
  }

  Serial.println(
      String("[WIFI] connect begin ssid='") + ssid +
      "' source=" + (wifiProfileFromPrefs ? "prefs" : "secrets") +
      " pwd_len=" + password.length() +
      " timeout_ms=" + timeoutMs);
  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  // Reconnect is managed by pollWifiConnection(); avoid driver-level auto retries
  // colliding with explicit WiFi.begin() attempts.
  WiFi.setAutoReconnect(false);
  WiFi.setSleep(false);

  if (WiFi.status() == WL_CONNECTED && WiFi.SSID() == ssid) {
    return true;
  }

  struct LocalWakePauseGuard {
    bool paused = false;
    LocalWakePauseGuard() { paused = pauseLocalWakeEngine(); }
    ~LocalWakePauseGuard() {
      if (paused) {
        resumeLocalWakeEngine();
      }
    }
  } localWakePauseGuard;

  // Abort any previous in-flight connection attempt before setting a new target.
  WiFi.disconnect(false, false);
  delay(120);

  String attemptSsid = ssid;
  String attemptPassword = password;
  uint8_t targetBssid[6] = {0};
  int32_t targetChannel = 0;
  int32_t targetRssi = -127;
  bool hasTarget = selectWifiConnectTarget(attemptSsid, targetBssid, targetChannel, targetRssi);

  if (!hasTarget && wifiProfileFromPrefs && !wifiFallbackToSecretsAttempted) {
    String fallbackSsid = String(WIFI_SSID);
    String fallbackPassword = String(WIFI_PASSWORD);
    fallbackSsid.replace("\r", "");
    fallbackSsid.replace("\n", "");
    fallbackSsid.trim();
    fallbackPassword.replace("\r", "");
    fallbackPassword.replace("\n", "");

    if (fallbackSsid.length() > 0 && fallbackSsid != attemptSsid && isSsidVisibleNow(fallbackSsid)) {
      wifiFallbackToSecretsAttempted = true;
      clearWifiConfig();
      configuredSsid = fallbackSsid;
      configuredPassword = fallbackPassword;
      reconnectSsid = configuredSsid;
      reconnectPassword = configuredPassword;
      wifiReconnectFailures = 0;
      wifiConnectTargetRotate = 0;
      wifiAuthFailureStreak = 0;
      wifiProfileFromPrefs = false;
      attemptSsid = configuredSsid;
      attemptPassword = configuredPassword;
      uiSetConfigWifiStatus("Saved SSID missing. Switched to secrets.h.");
      Serial.println(
          String("[WIFI] saved SSID '") + ssid +
          "' not visible; switching to secrets.h SSID '" + attemptSsid + "'");
      hasTarget = selectWifiConnectTarget(attemptSsid, targetBssid, targetChannel, targetRssi);
    }
  }

  if (hasTarget && targetChannel > 0) {
    Serial.println(
        String("[WIFI] connect via AP ") +
        formatMacAddress(targetBssid, 6) +
        " ch=" + targetChannel +
        " rssi=" + targetRssi);
    WiFi.begin(attemptSsid.c_str(), attemptPassword.c_str(), targetChannel, targetBssid, true);
  } else {
    Serial.println("[WIFI] connect via automatic AP selection");
    WiFi.begin(attemptSsid.c_str(), attemptPassword.c_str());
  }

  const uint32_t startMs = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - startMs) < timeoutMs) {
    drawScreen(false);
    delay(150);
  }

  const bool connected = WiFi.status() == WL_CONNECTED;
  Serial.println(
      String("[WIFI] connect done ok=") + (connected ? "1" : "0") +
      " status=" + static_cast<int>(WiFi.status()) +
      " elapsed_ms=" + (millis() - startMs));
  if (connected) {
    wifiAuthFailureStreak = 0;
  } else {
    if (wifiLastDisconnectReason != 0) {
      const char* reasonName =
          WiFi.disconnectReasonName(static_cast<wifi_err_reason_t>(wifiLastDisconnectReason));
      Serial.println(
          String("[WIFI] last disconnect reason=") + wifiLastDisconnectReason +
          " (" + (reasonName ? reasonName : "unknown") + ")" +
          " age_ms=" + (millis() - wifiLastDisconnectAtMs));
      if (isWifiAuthFailureReason(wifiLastDisconnectReason)) {
        if (wifiAuthFailureStreak < 255) {
          wifiAuthFailureStreak++;
        }
        Serial.println(
            String("[WIFI] auth failure streak=") +
            wifiAuthFailureStreak +
            " (verify saved password)");
        if (wifiAuthFailureStreak >= WIFI_AUTH_WARN_STREAK) {
          uiSetConfigWifiStatus("Wi-Fi auth failed. Verify password.");
          if (wifiProfileFromPrefs && !wifiFallbackToSecretsAttempted) {
            String fallbackSsid = String(WIFI_SSID);
            String fallbackPassword = String(WIFI_PASSWORD);
            fallbackSsid.replace("\r", "");
            fallbackSsid.replace("\n", "");
            fallbackSsid.trim();
            fallbackPassword.replace("\r", "");
            fallbackPassword.replace("\n", "");

            wifiFallbackToSecretsAttempted = true;
            if (fallbackSsid.length() > 0 &&
                (fallbackSsid != configuredSsid || fallbackPassword != configuredPassword)) {
              clearWifiConfig();
              configuredSsid = fallbackSsid;
              configuredPassword = fallbackPassword;
              reconnectSsid = configuredSsid;
              reconnectPassword = configuredPassword;
              wifiReconnectFailures = 0;
              wifiConnectTargetRotate = 0;
              wifiProfileFromPrefs = false;
              uiSetConfigWifiStatus("Auth failed. Trying secrets.h credentials.");
              Serial.println("[WIFI] auth failed repeatedly; switching to secrets.h profile");
            }
          }
        }
      } else {
        if (wifiAuthFailureStreak > 0) {
          wifiAuthFailureStreak--;
        }
      }
    } else {
      if (wifiAuthFailureStreak > 0) {
        wifiAuthFailureStreak--;
      }
    }

    if (isWifiAuthFailureReason(wifiLastDisconnectReason)) {
      // Force a short radio reset after auth-style failures to clear stale state.
      WiFi.disconnect(true, false);
      delay(80);
      WiFi.mode(WIFI_OFF);
      delay(120);
      WiFi.mode(WIFI_STA);
      WiFi.persistent(false);
      WiFi.setAutoReconnect(false);
      WiFi.setSleep(false);
    } else {
      // Ensure the next retry starts from a clean STA state.
      WiFi.disconnect(false, false);
    }
  }
  return connected;
}

uint32_t wifiReconnectBackoffMs(uint8_t failures) {
  uint32_t delayMs = WIFI_RETRY_BASE_MS;
  uint8_t steps = failures > 0 ? static_cast<uint8_t>(failures - 1) : 0;
  if (steps > 5) {
    steps = 5;
  }

  while (steps > 0 && delayMs < WIFI_RETRY_MAX_MS) {
    if (delayMs > (WIFI_RETRY_MAX_MS / 2)) {
      delayMs = WIFI_RETRY_MAX_MS;
      break;
    }
    delayMs *= 2;
    steps--;
  }

  if (delayMs > WIFI_RETRY_MAX_MS) {
    delayMs = WIFI_RETRY_MAX_MS;
  }
  return delayMs;
}

void scheduleWifiReconnect(uint32_t nowMs, bool immediate, const String& reason) {
  if (reconnectSsid.length() == 0) {
    wifiReconnectPending = false;
    return;
  }

  const uint32_t delayMs = immediate ? 1200 : wifiReconnectBackoffMs(wifiReconnectFailures);
  wifiReconnectPending = true;
  wifiNextRetryAtMs = nowMs + delayMs;
  uiDirty = true;

  Serial.println(String("[WIFI] retry in ") + delayMs + " ms | " + reason);
}

bool stateBusy() {
  return sdRecorderActive ||
         state == AssistantState::Listening ||
         state == AssistantState::Transcribing ||
         state == AssistantState::Thinking ||
         state == AssistantState::Speaking;
}

uint32_t stateTimeoutMs(AssistantState s) {
  switch (s) {
    case AssistantState::Listening:
      return STAGE_TIMEOUT_LISTENING_MS;
    case AssistantState::Transcribing:
      return STAGE_TIMEOUT_TRANSCRIBING_MS;
    case AssistantState::Thinking:
      return STAGE_TIMEOUT_THINKING_MS;
    case AssistantState::Speaking:
      return STAGE_TIMEOUT_SPEAKING_MS;
    default:
      return ASSISTANT_BUSY_STATE_TIMEOUT_MS;
  }
}

void pollWifiConnection(uint32_t nowMs) {
  if ((nowMs - wifiLastPollMs) < WIFI_POLL_INTERVAL_MS) {
    return;
  }
  wifiLastPollMs = nowMs;

  const wl_status_t current = WiFi.status();
  if (current != wifiLastStatus) {
    Serial.println(String("[WIFI] status ") + static_cast<int>(wifiLastStatus) + " -> " + static_cast<int>(current));
    wifiLastStatus = current;
    uiDirty = true;

    if (current == WL_CONNECTED) {
      wifiReconnectPending = false;
      wifiReconnectFailures = 0;
      wifiAuthFailureStreak = 0;
      wifiNextRetryAtMs = 0;
      invalidateHaAuthProbeCache();
      uiActionRefreshTodo = true;
      uiActionRefreshCalendar = true;
      if (state == AssistantState::ConnectingWiFi) {
        setState(AssistantState::Idle, "Wi-Fi connected");
      }
    } else if (reconnectSsid.length() > 0) {
      scheduleWifiReconnect(nowMs, true, "link lost");
      if (state == AssistantState::Idle) {
        setState(AssistantState::Idle, "Wi-Fi reconnecting");
      }
    }
  }

  if (!wifiReconnectPending || reconnectSsid.length() == 0 || WiFi.status() == WL_CONNECTED) {
    return;
  }

  if (stateBusy()) {
    return;
  }

  if (static_cast<int32_t>(wifiNextRetryAtMs - nowMs) > 0) {
    return;
  }

  setState(AssistantState::ConnectingWiFi, String("Wi-Fi retry #") + String(wifiReconnectFailures + 1));
  if (connectToWifi(reconnectSsid, reconnectPassword, WIFI_CONNECT_TIMEOUT_MS)) {
    wifiReconnectFailures = 0;
    wifiReconnectPending = false;
    wifiNextRetryAtMs = 0;
    setState(AssistantState::Idle, "Wi-Fi connected");
    return;
  }

  wifiReconnectFailures++;
  if (wifiAuthFailureStreak >= WIFI_AUTH_WARN_STREAK) {
    setState(AssistantState::Idle, "Wi-Fi auth failed");
  } else {
    setState(AssistantState::Idle, "Wi-Fi offline");
  }
  if (wifiReconnectFailures <= 3 || (wifiReconnectFailures % 3) == 0) {
    maybeLogWifiScan(reconnectSsid, false);
  }
  scheduleWifiReconnect(nowMs, false, "retry failed");
}

void pollDeferredSdTranscription(uint32_t nowMs) {
  if (ASSISTANT_SD_RECORD_ENABLED == 0 || ASSISTANT_SD_AUTO_TRANSCRIBE_WHEN_ONLINE == 0) {
    return;
  }
  if (!sdReady || pendingSdTranscribePath.length() == 0) {
    return;
  }
  if ((nowMs - sdTranscribeLastPollMs) < SD_TRANSCRIBE_POLL_MS) {
    return;
  }
  sdTranscribeLastPollMs = nowMs;

  if (stateBusy() || captureRequested || localWakeStartInProgress) {
    return;
  }
  if (state != AssistantState::Idle && state != AssistantState::Error) {
    return;
  }
  if (sdTranscribeNextAttemptAtMs > 0 &&
      static_cast<int32_t>(sdTranscribeNextAttemptAtMs - nowMs) > 0) {
    return;
  }

  if (WiFi.status() != WL_CONNECTED) {
    if (!wifiReconnectPending) {
      scheduleWifiReconnect(nowMs, false, "deferred stt waiting for wifi");
    }
    return;
  }
  if (!isHomeAssistantConfigured()) {
    return;
  }

  String authErr;
  if (!ensureHaAuthReady(authErr)) {
    sdTranscribeFailCount++;
    sdTranscribeNextAttemptAtMs = nowMs + sdTranscribeRetryDelayMs(sdTranscribeFailCount);
    Serial.println(
        String("[SD] deferred STT auth retry in ") +
        (sdTranscribeNextAttemptAtMs - nowMs) +
        " ms: " + authErr);
    return;
  }

  setState(AssistantState::Transcribing, "Deferred STT from SD");
  drawScreen(true);

  String transcript;
  String sttErr;
  if (!transcribePendingSdCapture(transcript, sttErr)) {
    const bool staleCapture =
        sttErr.indexOf("open failed") >= 0 ||
        sttErr.indexOf("WAV header") >= 0 ||
        sttErr.indexOf("WAV format") >= 0;
    if (staleCapture) {
      Serial.println(String("[SD] deferred STT discarded: ") + sttErr);
      clearPendingSdTranscribePath();
      setState(AssistantState::Idle, "Deferred capture missing");
      return;
    }

    sdTranscribeFailCount++;
    sdTranscribeNextAttemptAtMs = nowMs + sdTranscribeRetryDelayMs(sdTranscribeFailCount);
    setState(AssistantState::Idle, "Deferred STT retrying");
    Serial.println(
        String("[SD] deferred STT retry in ") +
        (sdTranscribeNextAttemptAtMs - nowMs) +
        " ms: " + sttErr);
    return;
  }

  clearPendingSdTranscribePath();
  setTranscript(transcript);
  setState(AssistantState::Idle, "Deferred STT ready");
  Serial.println(String("[SD] deferred STT complete: ") + clipText(transcript, 72));
}

const char* captureSourceName(CaptureRequestSource source) {
  switch (source) {
    case CaptureRequestSource::Boot:
      return "BOOT";
    case CaptureRequestSource::Vad:
      return "VAD";
    case CaptureRequestSource::Wake:
      return "WAKE";
    default:
      return "UNKNOWN";
  }
}

void requestCapture(CaptureRequestSource source, const char* sourceLabel) {
  if (stateBusy() || sdRecorderActive) {
    return;
  }
  captureSource = source;
  captureRequested = true;
  setState(AssistantState::Idle, String("Capture requested: ") + sourceLabel);
}

void requestCapture(const char* sourceLabel) {
  requestCapture(CaptureRequestSource::Unknown, sourceLabel);
}

void pollBootButton(uint32_t nowMs) {
#if ASSISTANT_PHYSICAL_INPUT_ENABLED == 0
  (void)nowMs;
  bootPressed = false;
  bootLongPressHandled = false;
  return;
#endif
  const bool pressedNow = digitalRead(PIN_BOOT_BUTTON) == LOW;

  if (pressedNow && !bootPressed) {
    bootPressed = true;
    bootPressedAtMs = nowMs;
    bootLongPressHandled = false;
    return;
  }

  if (pressedNow && bootPressed) {
    if (!bootLongPressHandled && (nowMs - bootPressedAtMs) >= 900) {
      bootLongPressHandled = true;
      const uint8_t profile = cycleTouchMapProfile();
      const String mapText = touchMapProfileText();
      Serial.println(String("[TOUCH] BOOT hold -> ") + mapText);
      uiSetControlsStatus(String("Touch map ") + String(profile + 1) + "/2");
      uiSetNotesStatus(mapText);
      uiDirty = true;
    }
    return;
  }

  if (!pressedNow && bootPressed) {
    bootPressed = false;
    if (bootLongPressHandled) {
      bootLongPressHandled = false;
      return;
    }
    if (nowMs - bootLastTriggerMs >= 220) {
      bootLastTriggerMs = nowMs;
      requestCapture(CaptureRequestSource::Boot, "BOOT");
    }
  }
}

#if ASSISTANT_HAS_LOCAL_SR
esp_err_t localWakeFillCb(void* arg, void* out, size_t len, size_t* bytesRead, uint32_t timeoutMs) {
  (void)arg;
  if (bytesRead) {
    *bytesRead = 0;
  }
  if (!out || len == 0 || !bytesRead) {
    return ESP_ERR_INVALID_ARG;
  }
  const bool wakeEngineLive = localWakeReady || localWakeStartInProgress;
  if (!handsFreeEnabled || !wakeEngineLive || localWakePaused) {
    vTaskDelay(pdMS_TO_TICKS(20));
    return ESP_FAIL;
  }
  // During startup, allow Booting/Connecting so sr_start can consume frames
  // and finish initialization before we mark localWakeReady.
  const bool wakeAcceptingState =
      state == AssistantState::Booting ||
      state == AssistantState::ConnectingWiFi ||
      state == AssistantState::Idle ||
      state == AssistantState::Error;
  if (!audioReady || !wakeAcceptingState || captureRequested) {
    vTaskDelay(pdMS_TO_TICKS(12));
    return ESP_FAIL;
  }

  const uint32_t effectiveTimeout = timeoutMs == 0 || timeoutMs == UINT32_MAX ? 80 : timeoutMs;
  const esp_err_t fillErr = micCapture.readForSr(out, len, bytesRead, effectiveTimeout);
  if (fillErr == ESP_OK && *bytesRead >= sizeof(int16_t)) {
    localWakeFillOkCount++;
    updateLiveMicStatsFromPcm16(
        static_cast<const int16_t*>(out),
        *bytesRead / sizeof(int16_t));
  } else {
    localWakeFillFailCount++;
  }
  return fillErr;
}

void localWakeEventCb(void* arg, sr_event_t event, int commandId, int phraseId) {
  (void)arg;
  if (event == SR_EVENT_TIMEOUT) {
    Serial.println("[WAKE] event timeout");
    if (localWakeReady && !localWakePaused) {
      sr_set_mode(LOCAL_WAKE_SR_MODE);
    }
    return;
  }
  if (event == SR_EVENT_WAKEWORD || event == SR_EVENT_WAKEWORD_CHANNEL) {
    Serial.println(
        String("[WAKE] event wakeword cmd=") + commandId +
        " phrase=" + phraseId);
#if ASSISTANT_LOCAL_WAKE_ACCEPT_WAKEWORD_EVENTS
    // Some panels surface wake detections as wakeword events instead of command
    // events. Treat them as wake candidates so speech still starts a cycle.
    localWakeCommandId = SR_CMD_WAKE_BOB;
    localWakePhraseId = phraseId;
    localWakeTriggerRms = localWakeLiveRms;
    localWakeTriggerPeak = localWakeLivePeak;
    localWakeTriggerAtMs = millis();
    localWakeTriggerPending = true;
#endif
    if (localWakeReady && !localWakePaused) {
      sr_set_mode(LOCAL_WAKE_SR_MODE);
    }
    return;
  }
  if (event != SR_EVENT_COMMAND) {
    return;
  }
  Serial.println(
      String("[WAKE] event command cmd=") + commandId +
      " phrase=" + phraseId);
  if (commandId <= 0) {
    return;
  }
  localWakeCommandId = commandId;
  localWakePhraseId = phraseId;
  localWakeTriggerRms = localWakeLiveRms;
  localWakeTriggerPeak = localWakeLivePeak;
  localWakeTriggerAtMs = millis();
  localWakeTriggerPending = true;
  if (localWakeReady && !localWakePaused) {
    sr_set_mode(LOCAL_WAKE_SR_MODE);
  }
}

#endif

bool startLocalWakeEngine(String& outError) {
  outError = "";
  localWakeTriggerPending = false;
  localWakeCommandId = -1;
  localWakePhraseId = -1;
  localWakeTriggerRms = 0.0f;
  localWakeTriggerPeak = 0.0f;
  localWakeNoiseFloorRms = 0.0f;
  localWakeNoiseFloorPeak = 0.0f;
  localWakeSuppressBurstCount = 0;
  localWakeSuppressLastAtMs = 0;

  if (!localWakeEnabled || !handsFreeEnabled) {
    return false;
  }

#if !ASSISTANT_HAS_LOCAL_SR
  outError = "ESP-SR unavailable";
  return false;
#else
  if (!audioReady) {
    outError = "audio not ready";
    return false;
  }
  if (localWakeReady) {
    return true;
  }
  if (!micCapture.prepareCaptureClock()) {
    outError = "capture clock setup failed";
    return false;
  }

  localWakePaused = false;
  localWakeStopRequested = false;
  localWakeReady = true;
  // Mark wake ready before sr_start so the fill callback can supply frames if
  // sr_start blocks during internal initialization.
  Serial.println("[WAKE] local wake detector ready");
  Serial.println("[WAKE] sr_start begin");
  const esp_err_t err = sr_start(
      localWakeFillCb,
      nullptr,
      SR_CHANNELS_STEREO,
      LOCAL_WAKE_SR_MODE,
      "MM",
      kLocalWakeCommands,
      sizeof(kLocalWakeCommands) / sizeof(kLocalWakeCommands[0]),
      localWakeEventCb,
      nullptr);
  const bool stopRequested = localWakeStopRequested;
  localWakeStopRequested = false;

  if (stopRequested) {
    localWakeReady = false;
    localWakePaused = false;
    localWakeTriggerPending = false;
    localWakeCommandId = -1;
    localWakePhraseId = -1;
    localWakeTriggerRms = 0.0f;
    localWakeTriggerPeak = 0.0f;
    return true;
  }

  if (err != ESP_OK) {
    localWakeReady = false;
    localWakePaused = false;
    localWakeTriggerPending = false;
    localWakeCommandId = -1;
    localWakePhraseId = -1;
    localWakeTriggerRms = 0.0f;
    localWakeTriggerPeak = 0.0f;
    outError = String("sr_start failed err: ") + err;
    return false;
  }
  // If sr_start returned without an explicit stop request, verify SR is still
  // active. Non-blocking implementations should pass this; unexpected exits fail.
  const esp_err_t pauseErr = sr_pause();
  if (pauseErr != ESP_OK) {
    localWakeReady = false;
    localWakePaused = false;
    localWakeTriggerPending = false;
    localWakeCommandId = -1;
    localWakePhraseId = -1;
    localWakeTriggerRms = 0.0f;
    localWakeTriggerPeak = 0.0f;
    outError = "sr exited unexpectedly";
    return false;
  }
  sr_resume();
  sr_set_mode(LOCAL_WAKE_SR_MODE);
  Serial.println("[WAKE] sr_start active");
  return true;
#endif
}

void stopLocalWakeEngine() {
#if ASSISTANT_HAS_LOCAL_SR
  localWakeStopRequested = true;
  if (localWakeReady) {
    sr_stop();
  }
#endif
  localWakeReady = false;
  localWakePaused = false;
  localWakeTriggerPending = false;
  localWakeCommandId = -1;
  localWakePhraseId = -1;
  localWakeTriggerRms = 0.0f;
  localWakeTriggerPeak = 0.0f;
  localWakeSuppressBurstCount = 0;
  localWakeSuppressLastAtMs = 0;
}

bool pauseLocalWakeEngine() {
#if ASSISTANT_HAS_LOCAL_SR
  if (!localWakeReady || localWakePaused) {
    return false;
  }
  if (sr_pause() == ESP_OK) {
    localWakePaused = true;
    return true;
  }
  Serial.println("[WAKE] pause failed; forcing wake rearm");
  stopLocalWakeEngine();
  localWakeNextStartAtMs = millis() + 900;
#endif
  return false;
}

void resumeLocalWakeEngine() {
#if ASSISTANT_HAS_LOCAL_SR
  if (!handsFreeEnabled || !localWakeEnabled) {
    return;
  }
  if (localWakeReady && localWakePaused) {
    if (!micCapture.prepareCaptureClock()) {
      Serial.println("[WAKE] resume failed: capture clock");
      stopLocalWakeEngine();
      if (!localWakeStartInProgress) {
        queueLocalWakeStart("resume clock fail");
      }
      return;
    }
    const esp_err_t resumeErr = sr_resume();
    if (resumeErr == ESP_OK) {
      localWakePaused = false;
      localWakeTriggerPending = false;
      localWakeCommandId = -1;
      localWakePhraseId = -1;
      localWakeTriggerRms = 0.0f;
      localWakeTriggerPeak = 0.0f;
      sr_set_mode(LOCAL_WAKE_SR_MODE);
      return;
    }
    Serial.println(String("[WAKE] resume failed err: ") + resumeErr);
    stopLocalWakeEngine();
    if (!localWakeStartInProgress) {
      queueLocalWakeStart("resume err");
    }
    return;
  }
  if (!localWakeReady && !localWakeStartInProgress) {
    queueLocalWakeStart("resume rearm");
  }
#endif
}

void queueLocalWakeStart(const char* reason) {
#if ASSISTANT_HAS_LOCAL_SR
  const uint32_t nowMs = millis();
  if (!localWakeEnabled || !handsFreeEnabled || localWakeReady || localWakeStartInProgress) {
    return;
  }
  if (localWakeNextStartAtMs > 0 && nowMs < localWakeNextStartAtMs) {
    return;
  }
  localWakeStartInProgress = true;
  Serial.println(String("[WAKE] local start begin: ") + reason);
  String wakeErr;
  const bool started = startLocalWakeEngine(wakeErr);
  localWakeStartInProgress = false;
  if (!started) {
    localWakeReady = false;
    localWakeNextStartAtMs = nowMs + ASSISTANT_LOCAL_WAKE_RETRY_BACKOFF_MS;
    Serial.println(
        String("[WAKE] local start retry: ") +
        (wakeErr.length() ? wakeErr : "start failed"));
    return;
  }
  localWakeNextStartAtMs = 0;
  Serial.println(String("[WAKE] local start ready: ") + reason);
#else
  (void)reason;
#endif
}

void handleLocalRepeatCommand() {
  if (lastReply.length() == 0) {
    setState(AssistantState::Idle, "Repeat: no last reply");
    return;
  }
  if (strlen(HA_TTS_ENGINE_ID) == 0) {
    setState(AssistantState::Idle, "Repeat: TTS disabled");
    return;
  }
  if (WiFi.status() != WL_CONNECTED) {
    setState(AssistantState::Idle, "Repeat: Wi-Fi offline");
    scheduleWifiReconnect(millis(), true, "local repeat while offline");
    return;
  }

  String authErr;
  if (!ensureHaAuthReady(authErr)) {
    setState(AssistantState::Idle, "Repeat auth failed");
    return;
  }

  struct LocalWakePauseGuard {
    bool paused = false;
    LocalWakePauseGuard() { paused = pauseLocalWakeEngine(); }
    ~LocalWakePauseGuard() {
      if (paused) {
        resumeLocalWakeEngine();
      }
    }
  } localWakePauseGuard;

  setState(AssistantState::Speaking, "Repeating last reply");
  drawScreen(true);

  String ttsUrl;
  String ttsErr;
  if (!homeAssistantTtsGetUrl(lastReply, ttsUrl, ttsErr)) {
    setState(AssistantState::Idle, "Repeat TTS URL failed");
    return;
  }
  if (!homeAssistantPlayTtsWav(ttsUrl, ttsErr)) {
    setState(AssistantState::Idle, "Repeat playback failed");
    return;
  }

  setState(AssistantState::Idle, "Ready");
}

void handleLocalStatusCommand() {
  String detail = "Wi-Fi ";
  if (WiFi.status() == WL_CONNECTED) {
    detail += "up ";
    detail += String(WiFi.RSSI());
    detail += "dBm";
  } else {
    detail += "down";
  }
  detail += " HF ";
  detail += (handsFreeEnabled ? "on" : "off");
  setState(AssistantState::Idle, clipText(detail, 48));
}

void pollLocalWakeHealth(uint32_t nowMs) {
#if ASSISTANT_HAS_LOCAL_SR
  if (!localWakeEnabled || !handsFreeEnabled) {
    return;
  }
  if ((nowMs - localWakeHealthLastPollMs) < 700) {
    return;
  }
  localWakeHealthLastPollMs = nowMs;

  if (stateBusy() || captureRequested || localWakeStartInProgress) {
    return;
  }
  if (!localWakeReady) {
    localWakeLastOkAdvanceMs = nowMs;
    return;
  }

  // If wake stays paused after a cycle, proactively resume it.
  if (localWakePaused) {
    if ((nowMs - localWakeLastRearmMs) > 900) {
      localWakeLastRearmMs = nowMs;
      Serial.println("[WAKE] health: paused while idle, resume");
      resumeLocalWakeEngine();
    }
    return;
  }

  const float rawPeak = micCapture.srRawPeakNorm();
  const float lowRawPeakMin =
      ASSISTANT_LOCAL_WAKE_HEALTH_RAWPK_MIN > 0.0005f
      ? ASSISTANT_LOCAL_WAKE_HEALTH_RAWPK_MIN
      : 0.0038f;
  if (rawPeak < lowRawPeakMin) {
    if (localWakeLowRawPeakStreak < 255) {
      localWakeLowRawPeakStreak++;
    }
  } else {
    localWakeLowRawPeakStreak = 0;
  }

  const uint8_t rawPeakStreakNeeded =
      ASSISTANT_LOCAL_WAKE_HEALTH_RAWPK_STREAK > 0
      ? ASSISTANT_LOCAL_WAKE_HEALTH_RAWPK_STREAK
      : 1;
  if (localWakeLowRawPeakStreak >= rawPeakStreakNeeded) {
    const uint32_t recoverCooldownMs =
        ASSISTANT_LOCAL_WAKE_HEALTH_RAWPK_RECOVER_COOLDOWN_MS > 1000
        ? ASSISTANT_LOCAL_WAKE_HEALTH_RAWPK_RECOVER_COOLDOWN_MS
        : 1000;
    if ((nowMs - localWakeLastMicRecoverMs) >= recoverCooldownMs) {
      localWakeLastMicRecoverMs = nowMs;
      localWakeLowRawPeakStreak = 0;
      Serial.println(
          String("[WAKE] health: low rawpk ") + String(rawPeak, 4) +
          ", re-probe mic enable");
      stopLocalWakeEngine();
      const bool switched = micCapture.recoverCaptureEnableIfLow(lowRawPeakMin);
      if (!micCapture.prepareCaptureClock()) {
        Serial.println("[WAKE] health: recover clock failed");
      }
      queueLocalWakeStart(switched ? "health rawpk switch" : "health rawpk rearm");
      return;
    }
  }

  const uint32_t okNow = localWakeFillOkCount;
  if (okNow != localWakeLastOkObserved) {
    localWakeLastOkObserved = okNow;
    localWakeLastOkAdvanceMs = nowMs;
    return;
  }
  if (localWakeLastOkAdvanceMs == 0) {
    localWakeLastOkAdvanceMs = nowMs;
    return;
  }

  const uint32_t stalledMs = nowMs - localWakeLastOkAdvanceMs;
  if (stalledMs > 2600 && (nowMs - localWakeLastRearmMs) > 1200) {
    localWakeLastRearmMs = nowMs;
    Serial.println(String("[WAKE] health: sr stall ") + stalledMs + "ms, rearm");
    stopLocalWakeEngine();
    localWakeNextStartAtMs = nowMs + 120;
    queueLocalWakeStart("health stall");
  }
#else
  (void)nowMs;
#endif
}

void updateLocalWakeNoiseFloor(uint32_t nowMs) {
#if ASSISTANT_HAS_LOCAL_SR
  if (!localWakeEnabled || !handsFreeEnabled || !localWakeReady || localWakePaused) {
    return;
  }
  if (stateBusy() || captureRequested || localWakeTriggerPending) {
    return;
  }
  if (localWakeLiveUpdatedMs == 0 || (nowMs - localWakeLiveUpdatedMs) > 320) {
    return;
  }

  const float rms = localWakeLiveRms;
  const float peak = localWakeLivePeak;
  if (!(rms > 0.0f) || !(peak > 0.0f)) {
    return;
  }

  if (localWakeNoiseFloorRms <= 0.0f || localWakeNoiseFloorPeak <= 0.0f) {
    localWakeNoiseFloorRms = rms;
    localWakeNoiseFloorPeak = peak;
    return;
  }

  float alpha = ASSISTANT_LOCAL_WAKE_NOISE_FLOOR_ALPHA;
  if (alpha < 0.001f || alpha > 0.45f) {
    alpha = 0.035f;
  }
  float maxRise = ASSISTANT_LOCAL_WAKE_NOISE_FLOOR_MAX_RISE;
  if (maxRise < 1.0f) {
    maxRise = 1.0f;
  }

  float rmsSample = rms;
  float peakSample = peak;
  const float rmsRiseCap = localWakeNoiseFloorRms * maxRise;
  const float peakRiseCap = localWakeNoiseFloorPeak * maxRise;
  if (rmsSample > rmsRiseCap) {
    rmsSample = rmsRiseCap;
  }
  if (peakSample > peakRiseCap) {
    peakSample = peakRiseCap;
  }

  localWakeNoiseFloorRms =
      (localWakeNoiseFloorRms * (1.0f - alpha)) + (rmsSample * alpha);
  localWakeNoiseFloorPeak =
      (localWakeNoiseFloorPeak * (1.0f - alpha)) + (peakSample * alpha);
#else
  (void)nowMs;
#endif
}

void pollLocalWakeTrigger(uint32_t nowMs) {
  if (sdRecorderActive) {
    return;
  }
  if (!handsFreeEnabled || !localWakeEnabled || !localWakeReady) {
    return;
  }
  const bool wakeAcceptingState =
      state == AssistantState::Idle || state == AssistantState::Error;
  if (!localWakeTriggerPending || captureRequested || !wakeAcceptingState) {
    return;
  }
  const int commandId = localWakeCommandId;
  const int phraseId = localWakePhraseId;
  const float triggerRms = localWakeTriggerRms;
  const float triggerPeak = localWakeTriggerPeak;
  localWakeTriggerPending = false;
  localWakeCommandId = -1;
  localWakePhraseId = -1;
  localWakeTriggerRms = 0.0f;
  localWakeTriggerPeak = 0.0f;

  if (nowMs < handsFreeCooldownUntilMs) {
    return;
  }

  Serial.println(
      String("[WAKE] local cmd=") + commandId +
      " phrase=" + phraseId);

  switch (commandId) {
    case SR_CMD_WAKE_BOB: {
      const float wakeRms = triggerRms > 0.0f ? triggerRms : localWakeLiveRms;
      const float wakePeak = triggerPeak > 0.0f ? triggerPeak : localWakeLivePeak;
      Serial.println(
          String("[WAKE] accept trigger rms=") + String(wakeRms, 4) +
          " pk=" + String(wakePeak, 4));
      localWakeSuppressBurstCount = 0;
      localWakeSuppressLastAtMs = 0;
      handsFreeCooldownUntilMs = nowMs + LOCAL_WAKE_COOLDOWN_MS;
      handsFreeVadActiveFrames = 0;
      requestCapture(CaptureRequestSource::Wake, "WAKE");
      return;
    }
    case SR_CMD_CANCEL:
      localWakeSuppressBurstCount = 0;
      localWakeSuppressLastAtMs = 0;
      handsFreeCooldownUntilMs = nowMs + LOCAL_WAKE_COOLDOWN_MS;
      handsFreeVadActiveFrames = 0;
      captureRequested = false;
      captureSource = CaptureRequestSource::Unknown;
      setState(AssistantState::Idle, "Canceled");
      return;
    case SR_CMD_REPEAT:
      localWakeSuppressBurstCount = 0;
      localWakeSuppressLastAtMs = 0;
      handsFreeCooldownUntilMs = nowMs + LOCAL_WAKE_COOLDOWN_MS;
      handsFreeVadActiveFrames = 0;
      handleLocalRepeatCommand();
      return;
    case SR_CMD_STATUS:
      localWakeSuppressBurstCount = 0;
      localWakeSuppressLastAtMs = 0;
      handsFreeCooldownUntilMs = nowMs + LOCAL_WAKE_COOLDOWN_MS;
      handsFreeVadActiveFrames = 0;
      handleLocalStatusCommand();
      return;
    default:
      localWakeSuppressBurstCount = 0;
      localWakeSuppressLastAtMs = 0;
      setState(AssistantState::Idle, "Unknown local command");
      return;
  }
}

void pollHandsFreeTrigger(uint32_t nowMs) {
  if (sdRecorderActive ||
      !handsFreeEnabled ||
      !audioReady ||
      captureRequested ||
      state != AssistantState::Idle) {
    return;
  }
  if (nowMs < handsFreeArmAtMs) {
    return;
  }
  if (nowMs < handsFreeCooldownUntilMs) {
    return;
  }

  if (localWakeEnabled && localWakeReady) {
#if ASSISTANT_LOCAL_WAKE_USE_VAD_FALLBACK
    // Keep VAD active as a fallback if requested.
#else
    return;
#endif
  }

  if ((nowMs - handsFreeVadLastPollMs) < HANDSFREE_VAD_POLL_INTERVAL_MS) {
    return;
  }
  handsFreeVadLastPollMs = nowMs;

  CaptureMetrics level;
  if (!micCapture.probeLevel(level, 128)) {
    handsFreeVadActiveFrames = 0;
    return;
  }
  handsFreeLastLevel = level;
  handsFreeLastLevelMs = nowMs;

  if (handsFreeNoiseRms <= 0.0f) {
    handsFreeNoiseRms = level.rmsNorm;
  } else {
    handsFreeNoiseRms = (handsFreeNoiseRms * 0.96f) + (level.rmsNorm * 0.04f);
  }

  float rmsTrigger = ASSISTANT_VAD_TRIGGER_RMS > 0.001f ? ASSISTANT_VAD_TRIGGER_RMS : 0.001f;
  float noiseMultiplier = ASSISTANT_VAD_NOISE_MULTIPLIER;
  if (noiseMultiplier < 1.05f || noiseMultiplier > 8.0f) {
    noiseMultiplier = 2.6f;
  }
  const float adaptiveTrigger = handsFreeNoiseRms * noiseMultiplier;
  if (adaptiveTrigger > rmsTrigger) {
    rmsTrigger = adaptiveTrigger;
  }
  const bool hot = level.rmsNorm >= rmsTrigger;
  if (hot) {
    if (handsFreeVadActiveFrames < 20) {
      handsFreeVadActiveFrames++;
    }
  } else if (handsFreeVadActiveFrames > 0) {
    handsFreeVadActiveFrames--;
  }

  const uint8_t neededFrames = ASSISTANT_VAD_TRIGGER_FRAMES > 0 ? ASSISTANT_VAD_TRIGGER_FRAMES : 1;
  if (handsFreeVadActiveFrames >= neededFrames) {
    handsFreeVadActiveFrames = 0;
    handsFreeCooldownUntilMs = nowMs + HANDSFREE_VAD_COOLDOWN_MS;
    Serial.println(
        String("[VAD] hands-free trigger rms=") + String(level.rmsNorm, 4) +
        " peak=" + String(level.peakNorm, 4));
    requestCapture(CaptureRequestSource::Vad, "VAD");
  }
}

void registerWatchdogStrike(const String& reason) {
  const uint32_t nowMs = millis();
  if (watchdogWindowStartMs == 0 || (nowMs - watchdogWindowStartMs) > WATCHDOG_STRIKE_WINDOW_MS) {
    watchdogWindowStartMs = nowMs;
    watchdogStrikeCount = 0;
  }
  watchdogStrikeCount++;
  Serial.println(String("[WDT] strike ") + watchdogStrikeCount + "/" + ASSISTANT_WATCHDOG_MAX_STRIKES + " | " + reason);

  if (watchdogStrikeCount >= ASSISTANT_WATCHDOG_MAX_STRIKES) {
    Serial.println("[WDT] max strikes reached, restarting");
    delay(80);
    ESP.restart();
  }
}

bool recoverAudioPipeline(const String& reason, bool restartWakeEngine) {
  Serial.println(String("[AUDIO] recover start | ") + reason);

  stopLocalWakeEngine();
  bool ended = true;
  bool codecReady = true;
  bool usedDriverRestart = false;

  if (micCapture.isReady()) {
    usedDriverRestart = micCapture.restartDriver();
    if (usedDriverRestart) {
      audioReady = true;
      if (!micCapture.prepareCaptureClock()) {
        audioReady = false;
      }
    }
  }

  if (!audioReady) {
    ended = micCapture.end();
    delay(AUDIO_RECOVERY_SETTLE_MS);
    codecReady = codec.begin(Wire, 0x18);
    const bool micReady = codecReady && micCapture.begin(codec, CAPTURE_SAMPLE_RATE);
    audioReady = micReady;
    if (audioReady) {
      micCapture.flushIoBuffers();
      if (!micCapture.prepareCaptureClock()) {
        audioReady = false;
      }
    }
  }

  if (!audioReady) {
    Serial.println(
        String("[AUDIO] recover failed | end=") + (ended ? "1" : "0") +
        " codec=" + (codecReady ? "1" : "0") +
        " driver_restart=" + (usedDriverRestart ? "1" : "0"));
    return false;
  }

  if (restartWakeEngine && localWakeEnabled) {
    queueLocalWakeStart("recover");
  }

  Serial.println(
      String("[AUDIO] recover ok | end=") + (ended ? "1" : "0") +
      " driver_restart=" + (usedDriverRestart ? "1" : "0"));
  return true;
}

void softRecoverRuntime(const String& reason) {
  registerWatchdogStrike(reason);
  captureRequested = false;
  captureSource = CaptureRequestSource::Unknown;
  invalidateHaAuthProbeCache();
  const bool audioRecovered = recoverAudioPipeline(reason, true);
  if (!audioRecovered) {
    setState(AssistantState::Error, "Recovery failed: audio pipeline");
    return;
  }
  setState(AssistantState::Idle, String("Recovered: ") + clipText(reason, 28));
}

void pollRuntimeHealth(uint32_t nowMs) {
  if ((nowMs - lastHealthPollMs) < RUNTIME_HEALTH_POLL_MS) {
    return;
  }
  lastHealthPollMs = nowMs;

  if (sdRecorderActive) {
    return;
  }

  if (stateBusy()) {
    const uint32_t busyMs = nowMs - stateEnteredAtMs;
    const uint32_t stageTimeoutMs = stateTimeoutMs(state);
    if (busyMs > stageTimeoutMs) {
      softRecoverRuntime(
          String("state timeout ") + stateName(state) +
          " " + String(busyMs) + "/" + String(stageTimeoutMs) + "ms");
      return;
    }
  }

  const size_t internalFree = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
  const bool lowHeap = internalFree < ASSISTANT_LOW_HEAP_THRESHOLD_BYTES;
  // Local SR keeps baseline internal heap lower while idle; only trigger
  // recovery from low-heap conditions when actively in a busy stage.
  if (lowHeap && stateBusy()) {
    if (lowHeapConsecutive < 10) {
      lowHeapConsecutive++;
    }
  } else if (lowHeapConsecutive > 0) {
    lowHeapConsecutive--;
  }

  if (lowHeapConsecutive >= 3) {
    lowHeapConsecutive = 0;
    softRecoverRuntime(String("low heap ") + internalFree);
  }
}

void stopSdRecorderSession(bool keepFile, const String& statusLine, const String& detailLine) {
  bool saved = false;
  String savedPath;
  const String workingPath = sdRecorderPath;

  if (sdRecorderFile) {
    if (keepFile && sdRecorderDataBytes > 0) {
      uint8_t wavHeader[44] = {0};
      writeWavHeader(wavHeader, sdRecorderDataBytes, CAPTURE_SAMPLE_RATE);
      if (sdRecorderFile.seek(0) &&
          sdRecorderFile.write(wavHeader, sizeof(wavHeader)) == sizeof(wavHeader)) {
        saved = true;
        savedPath = sdRecorderPath;
      }
    }
    sdRecorderFile.close();
  }

  if (!saved && workingPath.length() > 0) {
    SD_MMC.remove(workingPath);
  }

  sdRecorderActive = false;
  sdRecorderStopRequested = false;
  sdRecorderDataBytes = 0;
  sdRecorderStartedAtMs = 0;
  sdRecorderLastUiAtMs = 0;
  sdRecorderPath = "";

  if (sdRecorderWakeWasPaused) {
    resumeLocalWakeEngine();
    sdRecorderWakeWasPaused = false;
  }

  if (saved && savedPath.length() > 0) {
    lastSdCapturePath = savedPath;
    saveSdCaptureState();
    sdRecorderListDirty = true;
  }

  setState(AssistantState::Idle, detailLine);
  uiSetRecorderStatus(statusLine);
}

bool startSdRecorderSession() {
  if (sdRecorderActive) {
    return true;
  }
  if (!audioReady) {
    uiSetRecorderStatus("Audio not ready");
    return false;
  }
  if (!sdReady) {
    String sdErr;
    sdReady = initSdCard(sdErr);
    if (!sdReady) {
      uiSetRecorderStatus("SD mount failed: " + clipText(sdErr, 34));
      return false;
    }
  }
  if (!micCapture.prepareCaptureClock()) {
    uiSetRecorderStatus("Mic capture clock failed");
    return false;
  }

  sdRecorderPath = nextSdCapturePath();
  sdRecorderFile = SD_MMC.open(sdRecorderPath, FILE_WRITE);
  if (!sdRecorderFile) {
    uiSetRecorderStatus("File open failed");
    return false;
  }

  uint8_t wavHeader[44] = {0};
  writeWavHeader(wavHeader, 0, CAPTURE_SAMPLE_RATE);
  if (sdRecorderFile.write(wavHeader, sizeof(wavHeader)) != sizeof(wavHeader)) {
    sdRecorderFile.close();
    SD_MMC.remove(sdRecorderPath);
    uiSetRecorderStatus("WAV header write failed");
    return false;
  }

  sdRecorderWakeWasPaused = pauseLocalWakeEngine();
  sdRecorderDataBytes = 0;
  sdRecorderStartedAtMs = millis();
  sdRecorderLastUiAtMs = 0;
  sdRecorderStopRequested = false;
  sdRecorderActive = true;
  setState(AssistantState::Idle, "Recording to SD");
  uiSetRecorderStatus("Recording... tap Stop");
  return true;
}

void pollSdRecorderSession(uint32_t nowMs) {
  if (!sdRecorderActive) {
    return;
  }

  static const size_t kChunkSamples = 320;  // ~20ms @16kHz
  int16_t chunk[kChunkSamples] = {0};
  CaptureMetrics metrics{};
  if (!micCapture.captureBlocking(chunk, kChunkSamples, metrics)) {
    stopSdRecorderSession(false, "Recording failed", "SD record capture failed");
    return;
  }

  const size_t chunkBytes = kChunkSamples * sizeof(int16_t);
  if (!sdRecorderFile ||
      sdRecorderFile.write(reinterpret_cast<const uint8_t*>(chunk), chunkBytes) != chunkBytes) {
    stopSdRecorderSession(false, "SD write failed", "SD record write failed");
    return;
  }

  sdRecorderDataBytes += static_cast<uint32_t>(chunkBytes);
  lastCaptureRms = metrics.rmsNorm;
  lastCapturePeak = metrics.peakNorm;
  lastCaptureSamples = sdRecorderDataBytes / sizeof(int16_t);
  lastCaptureMs =
      static_cast<uint32_t>((static_cast<uint64_t>(lastCaptureSamples) * 1000ULL) / CAPTURE_SAMPLE_RATE);

  if ((nowMs - sdRecorderLastUiAtMs) >= 280) {
    sdRecorderLastUiAtMs = nowMs;
    const float sec = (nowMs - sdRecorderStartedAtMs) / 1000.0f;
    uiSetRecorderStatus(
        String("REC ") + String(sec, 1) + "s  rms " +
        String(metrics.rmsNorm, 4) + "  pk " + String(metrics.peakNorm, 4));
  }

  if (sdRecorderStopRequested) {
    stopSdRecorderSession(
        true,
        String("Saved ") + sdRecorderBaseName(sdRecorderPath.c_str()),
        "SD recording saved");
  }
}

void transcribeSelectedSdRecorder() {
  if (sdRecorderSelected < 0 || sdRecorderSelected >= sdRecorderFileCount) {
    uiSetRecorderStatus("No file selected");
    return;
  }

  if (!sdReady) {
    String sdErr;
    sdReady = initSdCard(sdErr);
    if (!sdReady) {
      uiSetRecorderStatus("SD mount failed: " + clipText(sdErr, 34));
      return;
    }
  }

  const String wavPath = String(sdRecorderFiles[sdRecorderSelected]);
  if (wavPath.length() == 0) {
    uiSetRecorderStatus("Selected path missing");
    return;
  }

  if (!isHomeAssistantConfigured()) {
    uiSetRecorderStatus("HA STT config missing");
    return;
  }
  if (WiFi.status() != WL_CONNECTED) {
    scheduleWifiReconnect(millis(), true, "manual STT from recorder");
    uiSetRecorderStatus("Wi-Fi offline");
    return;
  }

  String authErr;
  if (!ensureHaAuthReady(authErr)) {
    uiSetRecorderStatus("HA auth failed: " + clipText(authErr, 34));
    return;
  }

  setState(AssistantState::Transcribing, "Recorder STT");
  uiSetRecorderStatus("Transcribing " + String(sdRecorderBaseName(wavPath.c_str())));
  drawScreen(true);

  String transcript;
  String sttErr;
  if (!transcribeSdCapturePath(wavPath, transcript, sttErr)) {
    setState(AssistantState::Idle, "Recorder STT failed");
    uiSetRecorderStatus("STT failed: " + clipText(sttErr, 34));
    return;
  }

  String transcriptPath;
  String saveErr;
  const bool savedTranscript = saveTranscriptTextToSd(wavPath, transcript, transcriptPath, saveErr);
  setTranscript(transcript);
  appendNoteEntry("SD STT", transcript);
  setState(AssistantState::Idle, savedTranscript ? "Recorder STT saved" : "Recorder STT ready");
  if (savedTranscript) {
    uiSetRecorderStatus("Saved: " + clipText(transcriptPath, 42));
  } else {
    uiSetRecorderStatus("STT ok, save failed: " + clipText(saveErr, 28));
  }
}

void runRecordToSdOnly() {
  cycleCancelRequested = false;

  if (!audioReady) {
    setState(AssistantState::Error, "Audio not initialized");
    uiSetControlsStatus("Record failed: audio not ready");
    return;
  }
  if (!sdReady) {
    String sdErr;
    sdReady = initSdCard(sdErr);
    if (!sdReady) {
      setState(AssistantState::Error, "SD card not ready");
      uiSetControlsStatus("Record failed: " + clipText(sdErr, 38));
      return;
    }
    uiSetControlsStatus("SD mounted");
  }

  struct LocalWakePauseGuard {
    bool paused = false;
    LocalWakePauseGuard() { paused = pauseLocalWakeEngine(); }
    ~LocalWakePauseGuard() {
      if (paused) {
        resumeLocalWakeEngine();
      }
    }
  } localWakePauseGuard;

  listeningFrameRms = 0.0f;
  listeningFramePeak = 0.0f;
  listeningCapturedMs = 0;
  listeningSpeechStarted = false;
  listeningUiLastRefreshMs = 0;
  setState(AssistantState::Listening, "Recording to SD");
  uiSetControlsStatus("Recording...");
  drawScreen(true);

  size_t captureMaxSamples = captureBufferCapacity;
  const size_t configuredMaxSamples =
      static_cast<size_t>(CAPTURE_SAMPLE_RATE) * ASSISTANT_CAPTURE_MAX_SECONDS;
  if (configuredMaxSamples > 0 && configuredMaxSamples < captureMaxSamples) {
    captureMaxSamples = configuredMaxSamples;
  }
  if (captureMaxSamples < CAPTURE_SAMPLE_RATE / 2) {
    captureMaxSamples = CAPTURE_SAMPLE_RATE / 2;
  }

  CaptureVadConfig vad;
  vad.startRmsNorm = ASSISTANT_VAD_START_RMS;
  vad.stopRmsNorm = ASSISTANT_VAD_STOP_RMS;
  vad.frameMs = 20;
  vad.maxWaitMs = ASSISTANT_VAD_MAX_WAIT_MS;
  vad.trailingSilenceMs = ASSISTANT_VAD_TRAILING_SILENCE_MS;
  vad.minSpeechMs = ASSISTANT_VAD_MIN_SPEECH_MS;
  vad.preRollMs = ASSISTANT_VAD_PREROLL_MS;

  CaptureResult captureResult;
  if (!micCapture.captureVoiceCommand(
          captureBuffer,
          captureMaxSamples,
          vad,
          captureResult,
          listeningCaptureProgressCallback,
          nullptr,
          &cycleCancelRequested)) {
    if (recoverAudioPipeline("record sd capture stall", true)) {
      setState(AssistantState::Idle, "Recovered: record capture stall");
      uiSetControlsStatus("Recording recovered");
    } else {
      setState(AssistantState::Error, "Record failed: microphone capture");
      uiSetControlsStatus("Record failed");
    }
    return;
  }

  if (captureResult.canceled || cycleCancelRequested) {
    cycleCancelRequested = false;
    setState(AssistantState::Idle, "Recording canceled");
    uiSetControlsStatus("Recording canceled");
    return;
  }

  lastCaptureSamples = captureResult.sampleCount;
  lastCaptureMs = captureResult.speechMs;
  lastCaptureRms = captureResult.metrics.rmsNorm;
  lastCapturePeak = captureResult.metrics.peakNorm;

  if (captureResult.sampleCount == 0 || !captureResult.speechDetected) {
    setState(AssistantState::Idle, "No speech captured");
    uiSetControlsStatus("No speech captured");
    return;
  }

  String savePath;
  String saveErr;
  if (!saveCaptureToSd(captureBuffer, captureResult.sampleCount, savePath, saveErr)) {
    setState(AssistantState::Error, "SD save failed: " + clipText(saveErr, 38));
    uiSetControlsStatus("Save failed");
    return;
  }

  setState(AssistantState::Idle, "Saved: " + clipText(savePath, 34));
  uiSetControlsStatus("Saved to SD");
}

void runAssistantCycle(CaptureRequestSource triggerSource) {
  const bool appendTranscriptToNotes = notesVoiceCaptureAppendPending;
  notesVoiceCaptureAppendPending = false;
  cycleCancelRequested = false;
  const uint32_t cycleStartedMs = millis();
  lastCycleTotalMs = 0;
  lastCycleListeningMs = 0;
  lastCycleSttMs = 0;
  lastCycleThinkingMs = 0;
  lastCycleTtsUrlMs = 0;
  lastCyclePlaybackMs = 0;
  lastCycleResult = "running";

  const auto finishCycle = [&](const String& result, bool success) {
    lastCycleTotalMs = millis() - cycleStartedMs;
    lastCycleResult = clipText(result, 26);
    if (success) {
      successfulCycleCount++;
    }
    uiDirty = true;
  };
  const auto finishCanceled = [&](const char* stage) {
    cycleCancelRequested = false;
    setState(AssistantState::Idle, "Canceled");
    finishCycle(String("canceled ") + stage, false);
  };

  if (!audioReady) {
    setState(AssistantState::Error, "Audio not initialized");
    finishCycle("audio not ready", false);
    return;
  }

  const bool allowDeferredCaptureWithoutNetwork =
      ASSISTANT_SD_RECORD_ENABLED != 0 &&
      ASSISTANT_SD_TRANSCRIBE_DEFERRED != 0 &&
      sdReady;
  if (!allowDeferredCaptureWithoutNetwork) {
    if (WiFi.status() != WL_CONNECTED) {
      setState(AssistantState::Error, "Wi-Fi disconnected");
      scheduleWifiReconnect(millis(), true, "capture while offline");
      finishCycle("wifi disconnected", false);
      return;
    }

    if (!isHomeAssistantConfigured()) {
      setState(AssistantState::Error, "HA not configured in secrets.h");
      finishCycle("ha not configured", false);
      return;
    }

    String authErr;
    if (!ensureHaAuthReady(authErr)) {
      setState(AssistantState::Error, "HA auth failed: " + clipText(authErr, 45));
      finishCycle("ha auth failed", false);
      return;
    }
  }

  struct LocalWakePauseGuard {
    bool paused = false;
    LocalWakePauseGuard() { paused = pauseLocalWakeEngine(); }
    ~LocalWakePauseGuard() {
      if (paused) {
        resumeLocalWakeEngine();
      }
    }
  } localWakePauseGuard;

  const auto stageExpired = [&](AssistantState stage, uint32_t startedAtMs, const char* label) -> bool {
    const uint32_t elapsedMs = millis() - startedAtMs;
    const uint32_t timeoutMs = stateTimeoutMs(stage);
    if (elapsedMs <= timeoutMs) {
      return false;
    }
    softRecoverRuntime(
        String(label) + " timeout " + elapsedMs + "/" + timeoutMs + "ms");
    finishCycle(String(label) + " timeout", false);
    return true;
  };

  const bool handsFreeTriggered =
      triggerSource == CaptureRequestSource::Vad || triggerSource == CaptureRequestSource::Wake;

  listeningFrameRms = 0.0f;
  listeningFramePeak = 0.0f;
  listeningCapturedMs = 0;
  listeningSpeechStarted = false;
  listeningUiLastRefreshMs = 0;
  setState(AssistantState::Listening, "Capturing audio");
  const uint32_t listeningStartedMs = millis();
  drawScreen(true);

  size_t captureMaxSamples = captureBufferCapacity;
  size_t captureMaxSeconds = ASSISTANT_CAPTURE_MAX_SECONDS;
  if (handsFreeTriggered && ASSISTANT_HANDSFREE_CAPTURE_MAX_SECONDS > 0) {
    captureMaxSeconds = ASSISTANT_HANDSFREE_CAPTURE_MAX_SECONDS;
  }
  const size_t configuredMaxSamples =
      static_cast<size_t>(CAPTURE_SAMPLE_RATE) * captureMaxSeconds;
  if (configuredMaxSamples > 0 && configuredMaxSamples < captureMaxSamples) {
    captureMaxSamples = configuredMaxSamples;
  }
  if (captureMaxSamples < CAPTURE_SAMPLE_RATE / 2) {
    captureMaxSamples = CAPTURE_SAMPLE_RATE / 2;
  }

  CaptureVadConfig vad;
  vad.startRmsNorm = ASSISTANT_VAD_START_RMS;
  vad.stopRmsNorm = ASSISTANT_VAD_STOP_RMS;
  vad.frameMs = 20;
  vad.maxWaitMs = handsFreeTriggered ? ASSISTANT_HANDSFREE_VAD_MAX_WAIT_MS : ASSISTANT_VAD_MAX_WAIT_MS;
  vad.trailingSilenceMs = handsFreeTriggered ? ASSISTANT_HANDSFREE_VAD_TRAILING_SILENCE_MS : ASSISTANT_VAD_TRAILING_SILENCE_MS;
  vad.minSpeechMs = handsFreeTriggered ? ASSISTANT_HANDSFREE_VAD_MIN_SPEECH_MS : ASSISTANT_VAD_MIN_SPEECH_MS;
  vad.preRollMs = handsFreeTriggered ? ASSISTANT_HANDSFREE_VAD_PREROLL_MS : ASSISTANT_VAD_PREROLL_MS;

  Serial.println(
      String("[MIC] trigger=") + captureSourceName(triggerSource) +
      " max_seconds=" + String(captureMaxSamples / static_cast<float>(CAPTURE_SAMPLE_RATE), 1) +
      " vad_wait_ms=" + vad.maxWaitMs +
      " vad_tail_ms=" + vad.trailingSilenceMs);

  CaptureResult captureResult;
  if (!micCapture.captureVoiceCommand(
          captureBuffer,
          captureMaxSamples,
          vad,
          captureResult,
          listeningCaptureProgressCallback,
          nullptr,
          &cycleCancelRequested)) {
    if (recoverAudioPipeline("capture stall", true)) {
      setState(AssistantState::Idle, "Recovered: mic capture stall");
      finishCycle("mic stall recovered", false);
    } else {
      setState(AssistantState::Error, "Microphone capture failed");
      finishCycle("mic capture failed", false);
    }
    return;
  }

  if (captureResult.canceled || cycleCancelRequested) {
    finishCanceled("listen");
    return;
  }

  if (stageExpired(AssistantState::Listening, listeningStartedMs, "listening")) {
    return;
  }
  lastCycleListeningMs = millis() - listeningStartedMs;

  lastCaptureSamples = captureResult.sampleCount;
  lastCaptureMs = captureResult.speechMs;
  lastCaptureRms = captureResult.metrics.rmsNorm;
  lastCapturePeak = captureResult.metrics.peakNorm;
  Serial.println(
      String("[MIC] samples=") + lastCaptureSamples +
      " ms=" + lastCaptureMs +
      " rms=" + String(lastCaptureRms, 4) +
      " peak=" + String(lastCapturePeak, 4));

  if (!captureResult.speechDetected || captureResult.sampleCount == 0) {
    setState(AssistantState::Idle, "No speech detected");
    finishCycle("no speech", false);
    return;
  }
  if (captureResult.metrics.rmsNorm < CAPTURE_MIN_RMS &&
      captureResult.metrics.peakNorm < CAPTURE_MIN_PEAK) {
    setState(AssistantState::Idle, "Speech too quiet");
    finishCycle("speech too quiet", false);
    return;
  }

  String sdCapturePath;
  bool sdCaptureSaved = false;
  if (ASSISTANT_SD_RECORD_ENABLED != 0) {
    String sdSaveErr;
    if (saveCaptureToSd(captureBuffer, captureResult.sampleCount, sdCapturePath, sdSaveErr)) {
      sdCaptureSaved = true;
      Serial.println(String("[SD] saved capture: ") + sdCapturePath);
    } else {
      Serial.println(String("[SD] save failed: ") + sdSaveErr);
    }
  }

  if (ASSISTANT_SD_TRANSCRIBE_DEFERRED != 0 && sdCaptureSaved) {
    setPendingSdTranscribePath(sdCapturePath);
    setState(AssistantState::Idle, "Saved to SD (STT queued)");
    finishCycle("sd queued", true);
    return;
  }

  if (WiFi.status() != WL_CONNECTED) {
    if (sdCaptureSaved) {
      setPendingSdTranscribePath(sdCapturePath);
      scheduleWifiReconnect(millis(), true, "sd capture queued while offline");
      setState(AssistantState::Idle, "Wi-Fi offline: STT queued");
      finishCycle("sd queued offline", true);
      return;
    }
    setState(AssistantState::Error, "Wi-Fi disconnected");
    scheduleWifiReconnect(millis(), true, "capture while offline");
    finishCycle("wifi disconnected", false);
    return;
  }

  if (!isHomeAssistantConfigured()) {
    if (sdCaptureSaved) {
      setPendingSdTranscribePath(sdCapturePath);
      setState(AssistantState::Idle, "HA config missing: STT queued");
      finishCycle("sd queued no ha", true);
      return;
    }
    setState(AssistantState::Error, "HA not configured in secrets.h");
    finishCycle("ha not configured", false);
    return;
  }

  String authErr;
  if (!ensureHaAuthReady(authErr)) {
    if (sdCaptureSaved) {
      setPendingSdTranscribePath(sdCapturePath);
      setState(AssistantState::Idle, "HA auth failed: STT queued");
      finishCycle("sd queued auth", true);
      return;
    }
    setState(AssistantState::Error, "HA auth failed: " + clipText(authErr, 45));
    finishCycle("ha auth failed", false);
    return;
  }

  setState(AssistantState::Transcribing, "Sending to STT");
  const uint32_t transcribingStartedMs = millis();
  drawScreen(true);
  if (cycleCancelRequested) {
    finishCanceled("before stt");
    return;
  }

  size_t sttSampleCount = captureResult.sampleCount;
  size_t sttMaxSeconds = ASSISTANT_STT_UPLOAD_MAX_SECONDS;
  if (handsFreeTriggered &&
      ASSISTANT_STT_UPLOAD_MAX_SECONDS_HANDSFREE > 0 &&
      ASSISTANT_STT_UPLOAD_MAX_SECONDS_HANDSFREE < sttMaxSeconds) {
    sttMaxSeconds = ASSISTANT_STT_UPLOAD_MAX_SECONDS_HANDSFREE;
  }
  const size_t sttMaxSamples =
      static_cast<size_t>(CAPTURE_SAMPLE_RATE) * sttMaxSeconds;
  if (sttMaxSamples > 0 && sttSampleCount > sttMaxSamples) {
    Serial.println(
        String("[STT] trimming samples ") + sttSampleCount +
        " -> " + sttMaxSamples +
        " (" + String(sttMaxSamples / static_cast<float>(CAPTURE_SAMPLE_RATE), 1) +
        "s, trigger=" + captureSourceName(triggerSource) + ")");
    sttSampleCount = sttMaxSamples;
  }

  const size_t sttTrimmedCount = trimTrailingSilenceForStt(captureBuffer, sttSampleCount);
  if (sttTrimmedCount < sttSampleCount) {
    Serial.println(
        String("[STT] trim trailing silence ") + sttSampleCount +
        " -> " + sttTrimmedCount +
        " (" + String(sttTrimmedCount / static_cast<float>(CAPTURE_SAMPLE_RATE), 2) +
        "s)");
    sttSampleCount = sttTrimmedCount;
  }

  String transcript;
  String sttErr;
  if (!homeAssistantStt(captureBuffer, sttSampleCount, transcript, sttErr)) {
    if (sdCaptureSaved) {
      setPendingSdTranscribePath(sdCapturePath);
      setState(AssistantState::Idle, "STT failed: queued from SD");
      lastCycleSttMs = millis() - transcribingStartedMs;
      finishCycle("stt queued", true);
      return;
    }
    setState(AssistantState::Error, "STT failed: " + sttErr);
    lastCycleSttMs = millis() - transcribingStartedMs;
    finishCycle("stt failed", false);
    return;
  }
  if (cycleCancelRequested) {
    finishCanceled("stt");
    return;
  }
  if (stageExpired(AssistantState::Transcribing, transcribingStartedMs, "transcribing")) {
    return;
  }
  lastCycleSttMs = millis() - transcribingStartedMs;

  setTranscript(transcript);
  if (appendTranscriptToNotes) {
    appendNoteEntry("Voice", transcript);
  }
  setState(AssistantState::Thinking, "Calling conversation");
  const uint32_t thinkingStartedMs = millis();
  drawScreen(true);

  String reply;
  String convErr;
  if (!homeAssistantConversation(transcript, reply, convErr)) {
    setState(AssistantState::Error, "Conversation failed: " + clipText(convErr, 48));
    lastCycleThinkingMs = millis() - thinkingStartedMs;
    finishCycle("conversation failed", false);
    return;
  }
  if (cycleCancelRequested) {
    finishCanceled("conversation");
    return;
  }
  if (stageExpired(AssistantState::Thinking, thinkingStartedMs, "thinking")) {
    return;
  }
  lastCycleThinkingMs = millis() - thinkingStartedMs;

  setReply(reply);

  if (strlen(HA_TTS_ENGINE_ID) == 0) {
    setState(AssistantState::Idle, "Reply ready (TTS disabled)");
    finishCycle("ok (tts off)", true);
    return;
  }

  setState(AssistantState::Speaking, "Playing TTS");
  const uint32_t speakingStartedMs = millis();
  drawScreen(true);
  if (cycleCancelRequested) {
    finishCanceled("before tts");
    return;
  }

  String ttsUrl;
  String ttsErr;
  const uint32_t ttsUrlStartedMs = millis();
  if (!homeAssistantTtsGetUrl(reply, ttsUrl, ttsErr)) {
    setState(AssistantState::Error, "TTS URL failed: " + clipText(ttsErr, 50));
    lastCycleTtsUrlMs = millis() - ttsUrlStartedMs;
    finishCycle("tts url failed", false);
    return;
  }
  if (cycleCancelRequested) {
    finishCanceled("tts url");
    return;
  }
  lastCycleTtsUrlMs = millis() - ttsUrlStartedMs;
  if (stageExpired(AssistantState::Speaking, speakingStartedMs, "speaking(tts-url)")) {
    return;
  }

  const uint32_t playbackStartedMs = millis();
  if (!homeAssistantPlayTtsWav(ttsUrl, ttsErr)) {
    lastCyclePlaybackMs = millis() - playbackStartedMs;
    const bool likelyAudioStall =
        ttsErr.indexOf("playback failed") >= 0 ||
        ttsErr.indexOf("WAV stream timeout") >= 0 ||
        ttsErr.indexOf("WAV playback deadline") >= 0 ||
        ttsErr.indexOf("WAV parse deadline") >= 0;
    if (likelyAudioStall && recoverAudioPipeline("tts playback stall", true)) {
      setState(AssistantState::Idle, "Recovered: TTS playback stall");
      finishCycle("tts stall recovered", false);
      return;
    }
    setState(AssistantState::Error, "TTS playback failed: " + clipText(ttsErr, 44));
    finishCycle("tts playback failed", false);
    return;
  }
  if (cycleCancelRequested) {
    finishCanceled("playback");
    return;
  }
  lastCyclePlaybackMs = millis() - playbackStartedMs;
  if (stageExpired(AssistantState::Speaking, speakingStartedMs, "speaking(playback)")) {
    return;
  }

  setState(AssistantState::Idle, "Ready");
  finishCycle("ok", true);
}
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("[FW] HA Voice Core clean restart");
  Serial.println(
      String("[CFG] base_len=") + trimmedConfig(HA_BASE_URL).length() +
      " token_len=" + normalizedAccessTokenValue().length() +
      " stt_len=" + trimmedConfig(HA_STT_PROVIDER).length() +
      " tts_len=" + trimmedConfig(HA_TTS_ENGINE_ID).length());

  pinMode(PIN_BOOT_BUTTON, INPUT_PULLUP);
  pinMode(PIN_BAT_ADC, INPUT);
  pinMode(PIN_TFT_BL, OUTPUT);
  digitalWrite(PIN_TFT_BL, HIGH);
  analogReadResolution(12);
#if defined(ADC_11db)
  analogSetPinAttenuation(PIN_BAT_ADC, ADC_11db);
#endif

  new (&tft) TFT_eSPI(SCREEN_WIDTH, SCREEN_HEIGHT);
  tft.begin();
  tft.setRotation(0);
  tft.invertDisplay(ASSISTANT_TFT_INVERT_COLORS != 0);
  Serial.println(
      String("[UI] tft inversion=") +
      (ASSISTANT_TFT_INVERT_COLORS != 0 ? "on" : "off"));
  tft.fillScreen(TFT_BLACK);
  lv_init();
  Serial.println(
      String("[UI] lvgl cfg mem=") + LV_MEM_SIZE +
      " tick_custom=" + LV_TICK_CUSTOM +
      " color_depth=" + LV_COLOR_DEPTH);
  const size_t lvDrawPixelCount = SCREEN_WIDTH * 20;
  const size_t lvDrawBytes = lvDrawPixelCount * sizeof(lv_color_t);
  lvDrawPixels = static_cast<lv_color_t*>(
      heap_caps_malloc(lvDrawBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (!lvDrawPixels) {
    lvDrawPixels = static_cast<lv_color_t*>(
        heap_caps_malloc(lvDrawBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  }
  if (!lvDrawPixels) {
    Serial.println("[UI] LVGL draw buffer allocation failed");
    setState(AssistantState::Error, "UI draw buffer alloc failed");
    while (true) {
      delay(1000);
    }
  }
  Serial.println(
      String("[UI] lvbuf bytes=") + lvDrawBytes +
      " psram=" + (psramFound() ? "yes" : "no"));
  lv_disp_draw_buf_init(&lvDrawBuf, lvDrawPixels, nullptr, SCREEN_WIDTH * 20);

  static lv_disp_drv_t dispDrv;
  lv_disp_drv_init(&dispDrv);
  dispDrv.hor_res = SCREEN_WIDTH;
  dispDrv.ver_res = SCREEN_HEIGHT;
  dispDrv.flush_cb = lvglFlushCb;
  dispDrv.draw_buf = &lvDrawBuf;
  lv_disp_drv_register(&dispDrv);

#if ASSISTANT_PHYSICAL_INPUT_ENABLED
  static lv_indev_drv_t indevDrv;
  lv_indev_drv_init(&indevDrv);
  indevDrv.type = LV_INDEV_TYPE_POINTER;
  indevDrv.read_cb = lvglTouchReadCb;
  lv_indev_drv_register(&indevDrv);
#else
  Serial.println("[UI] Voice-only mode: touch input disabled");
#endif

  loadWifiConfig();
  loadTouchConfig();
  loadNotesData();
  loadSdCaptureState();
  reconnectSsid = configuredSsid;
  reconnectPassword = configuredPassword;

  {
    String sdErr;
    sdReady = initSdCard(sdErr);
    if (sdReady) {
      Serial.println("[SD] card ready");
      if (pendingSdTranscribePath.length() > 0) {
        Serial.println(String("[SD] pending deferred STT: ") + pendingSdTranscribePath);
      }
    } else {
      Serial.println(String("[SD] init failed: ") + sdErr);
    }
  }

#if ASSISTANT_PHYSICAL_INPUT_ENABLED
  touchReady = touch.begin(PIN_TOUCH_SDA, PIN_TOUCH_SCL, PIN_TOUCH_RST, PIN_TOUCH_INT, 100000, false);
  if (!touchReady) {
    Serial.println("[UI] Touch init failed; launcher will be display-only");
  } else {
    Serial.println("[UI] Touch init ok");
  }
#else
  touchReady = false;
  Serial.println("[UI] Voice-only mode: BOOT button + touch disabled");
#endif
  buildUi();
  refreshSdRecorderFileList(false);
  if (!sdReady) {
    uiSetRecorderStatus("Insert SD card to record");
  }
#if ASSISTANT_PHYSICAL_INPUT_ENABLED == 0
  uiSetControlsStatus("Voice-only mode active");
#endif
  uiRefreshNotesPathLabel();
  if (notesText.length() > 0) {
    uiSetNotesStatus("Draft loaded");
  }
  uiReady = true;
#if !LV_TICK_CUSTOM
  lvTickLastMs = millis();
#endif
  uiDirty = true;
  drawScreen(true);
  Serial.println(String("[UI] flush count after first draw=") + lvFlushCount);

  const bool codecReady = codec.begin(Wire, 0x18);
  audioReady = codecReady && micCapture.begin(codec, CAPTURE_SAMPLE_RATE);
  if (!audioReady) {
    setState(AssistantState::Error, "Audio init failed");
  }
  logMemoryStats("boot");

  captureBuffer = nullptr;
  captureBufferCapacity = 0;
  captureBufferInPsram = false;

  if (psramFound()) {
    const size_t psramFree = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    const size_t reserveBytes = 1024 * 1024;
    const size_t preferredSamples =
        static_cast<size_t>(CAPTURE_SAMPLE_RATE) * static_cast<size_t>(ASSISTANT_CAPTURE_MAX_SECONDS);
    size_t targetBytes = preferredSamples * sizeof(int16_t);
    const size_t usableBytes = psramFree > reserveBytes ? (psramFree - reserveBytes) : (psramFree / 2);
    if (targetBytes > usableBytes) {
      targetBytes = usableBytes;
    }
    targetBytes -= (targetBytes % sizeof(int16_t));

    int16_t* psramCapture = nullptr;
    if (targetBytes >= (CAPTURE_SAMPLES * sizeof(int16_t) * 2)) {
      psramCapture = static_cast<int16_t*>(
          heap_caps_malloc(targetBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    }
    if (psramCapture) {
      captureBuffer = psramCapture;
      captureBufferCapacity = targetBytes / sizeof(int16_t);
      captureBufferInPsram = true;
      Serial.println(
          String("[MIC] PSRAM capture samples=") + captureBufferCapacity +
          " seconds=" + String(captureBufferCapacity / static_cast<float>(CAPTURE_SAMPLE_RATE), 1));
    }
  }

  if (!captureBuffer) {
    const size_t fallbackBytes = CAPTURE_SAMPLES * sizeof(int16_t);
    captureBuffer = static_cast<int16_t*>(
        heap_caps_malloc(fallbackBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (!captureBuffer) {
      captureBuffer = static_cast<int16_t*>(
          heap_caps_malloc(fallbackBytes, MALLOC_CAP_8BIT));
    }
    if (captureBuffer) {
      captureBufferCapacity = CAPTURE_SAMPLES;
      captureBufferInPsram = false;
      Serial.println(
          String("[MIC] internal capture samples=") + captureBufferCapacity +
          " seconds=" + String(captureBufferCapacity / static_cast<float>(CAPTURE_SAMPLE_RATE), 1));
    }
  }

  if (!captureBuffer || captureBufferCapacity < (CAPTURE_SAMPLE_RATE / 2)) {
    Serial.println("[MIC] capture buffer allocation failed");
    setState(AssistantState::Error, "Capture buffer alloc failed");
    while (true) {
      delay(1000);
    }
  }

  Serial.println(
      String("[AI] capture_mode=VAD max_seconds=") +
      String(captureBufferCapacity / static_cast<float>(CAPTURE_SAMPLE_RATE), 1) +
      " psram=" + (captureBufferInPsram ? "yes" : "no"));
  logMemoryStats("post-buffer");

  handsFreeEnabled = (ASSISTANT_ENABLE_HANDS_FREE != 0);
  localWakeEnabled = handsFreeEnabled && (ASSISTANT_LOCAL_WAKE_ENABLED != 0);
  handsFreeArmAtMs = millis() + 8000;
  Serial.println(String("[WAKE] hands-free ") + (handsFreeEnabled ? "enabled" : "disabled"));
  Serial.println(String("[WAKE] local detector ") + (localWakeEnabled ? "enabled" : "disabled"));
  Serial.println(String("[WAKE] sr gain ") + String(ASSISTANT_LOCAL_WAKE_DIGITAL_GAIN, 2));
#if ASSISTANT_HAS_LOCAL_SR
  Serial.println("[WAKE] phrase: mr bob");
  Serial.println("[WAKE] mode: command");
#endif

  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);
  WiFi.setSleep(false);
  registerWifiEventDebugHandlers();
  configTzTime(DEVICE_TZ, "pool.ntp.org", "time.nist.gov", "time.google.com");
  Serial.println(String("[TIME] tz=") + DEVICE_TZ);
  wifiLastStatus = WiFi.status();

  if (configuredSsid.length() > 0) {
    setState(AssistantState::ConnectingWiFi, String("Connecting ") + configuredSsid);
    if (connectToWifi(configuredSsid, configuredPassword, WIFI_CONNECT_TIMEOUT_MS)) {
      setState(AssistantState::Idle, "Ready");
    } else {
      setState(AssistantState::Idle, "Wi-Fi offline");
      scheduleWifiReconnect(millis(), true, "boot connect failed");
    }
  } else {
    setState(AssistantState::Error, "Set Wi-Fi in secrets.h or saved config");
  }

  if (WiFi.status() == WL_CONNECTED) {
    uiActionRefreshTodo = true;
    uiActionRefreshCalendar = true;
  }

  if (!isHomeAssistantConfigured()) {
    setState(AssistantState::Error, "Set HA_BASE_URL/HA_ACCESS_TOKEN/HA_STT_PROVIDER");
  }

  if (localWakeEnabled) {
    // Start local SR after Wi-Fi boot work to reduce internal-RAM contention.
    queueLocalWakeStart("post-boot");
  }

  drawScreen(true);
}

void loop() {
  const uint32_t nowMs = millis();

  pollBootButton(nowMs);
  updateLocalWakeNoiseFloor(nowMs);
  pollLocalWakeTrigger(nowMs);
  pollLocalWakeHealth(nowMs);
  pollHandsFreeTrigger(nowMs);
  pollWifiConnection(nowMs);
  pollRuntimeHealth(nowMs);
  pollDeferredSdTranscription(nowMs);
  pollSdRecorderSession(nowMs);
  if ((nowMs - touchDebugLastStatsMs) >= 3000) {
    touchDebugLastStatsMs = nowMs;
#if ASSISTANT_PHYSICAL_INPUT_ENABLED
    Serial.println(
        String("[TOUCH] poll=") + touchDebugReadCalls +
        " press=" + touchDebugPressCount +
        " ready=" + (touchReady ? "1" : "0") +
        " p=" + (touchMapProfile() + 1) +
        " rawX[" + touchRawMinX + "," + touchRawMaxX + "]" +
        " rawY[" + touchRawMinY + "," + touchRawMaxY + "]");
    touchDebugReadCalls = 0;
#endif
  }
  if (localWakeEnabled &&
      handsFreeEnabled &&
      !localWakeReady &&
      !localWakeStartInProgress &&
      !stateBusy() &&
      !captureRequested) {
    queueLocalWakeStart("idle ensure");
  }
  if (localWakeEnabled && (nowMs - lastWakeStatsLogMs) >= 3000) {
    lastWakeStatsLogMs = nowMs;
    const uint32_t clip = micCapture.srClipSamples();
    const float liveGain = micCapture.srCurrentGain();
    const float rawPeak = micCapture.srRawPeakNorm();
    Serial.println(
        String("[WAKE] stats ready=") + (localWakeReady ? "1" : "0") +
        " paused=" + (localWakePaused ? "1" : "0") +
        " ok=" + localWakeFillOkCount +
        " fail=" + localWakeFillFailCount +
        " clip=" + clip +
        " gain=" + String(liveGain, 2) +
        " cfg=" + String(ASSISTANT_LOCAL_WAKE_DIGITAL_GAIN, 2) +
        " nrms=" + String(localWakeNoiseFloorRms, 4) +
        " npk=" + String(localWakeNoiseFloorPeak, 4) +
        " rms=" + String(localWakeLiveRms, 4) +
        " pk=" + String(localWakeLivePeak, 4) +
        " rawpk=" + String(rawPeak, 4));
    if (clip > 0) {
      micCapture.resetSrClipSamples();
    }
  }

  if (uiActionCapture) {
    uiActionCapture = false;
    if (stateBusy()) {
      cycleCancelRequested = true;
      uiSetControlsStatus("Stop requested");
    } else {
      cycleCancelRequested = false;
      requestCapture(CaptureRequestSource::Unknown, "UI");
      uiSetControlsStatus("Starting...");
    }
  }

  if (uiActionRepeat) {
    uiActionRepeat = false;
    if (stateBusy()) {
      uiSetControlsStatus("Wait for current response");
    } else {
      uiSetControlsStatus("Playing last reply");
      handleLocalRepeatCommand();
    }
  }

  if (uiActionWifiRetry) {
    uiActionWifiRetry = false;
    if (stateBusy()) {
      uiSetControlsStatus("Reconnect after current response");
    } else {
      if (WiFi.status() == WL_CONNECTED) {
        WiFi.disconnect();
      }
      scheduleWifiReconnect(nowMs, true, "manual UI reconnect");
      setState(AssistantState::ConnectingWiFi, "Manual Wi-Fi reconnect");
      uiSetControlsStatus("Reconnecting Wi-Fi");
    }
  }

  if (uiActionConfigWifiOpen) {
    uiActionConfigWifiOpen = false;
    uiShowConfigWifiSubmenu(true);
  }

  if (uiActionConfigWifiClose) {
    uiActionConfigWifiClose = false;
    uiShowConfigWifiSubmenu(false);
  }

  if (uiActionConfigWifiForget) {
    uiActionConfigWifiForget = false;
    clearWifiConfig();

    configuredSsid = "";
    configuredPassword = "";
    reconnectSsid = "";
    reconnectPassword = "";
    wifiProfileFromPrefs = false;
    wifiFallbackToSecretsAttempted = false;
    wifiAuthFailureStreak = 0;
    wifiConnectTargetRotate = 0;
    wifiReconnectFailures = 0;
    wifiReconnectPending = false;
    wifiNextRetryAtMs = 0;
    invalidateHaAuthProbeCache();

    if (uiTaConfigWifiSsid) {
      lv_textarea_set_text(uiTaConfigWifiSsid, "");
    }
    if (uiTaConfigWifiPassword) {
      lv_textarea_set_text(uiTaConfigWifiPassword, "");
    }
    uiSetConfigWifiKeyboardVisible(false, nullptr);
    uiActionConfigWifiSelectAp = -1;
    uiWifiScanCount = 0;
    uiRenderConfigWifiApList();

    if (WiFi.status() == WL_CONNECTED) {
      WiFi.disconnect(false, false);
      delay(80);
    }

    setState(AssistantState::Idle, "Wi-Fi profile cleared");
    uiSetControlsStatus("Wi-Fi profile cleared");
    uiSetConfigWifiStatus("Saved Wi-Fi removed. Enter new credentials.");
    Serial.println("[WIFI] saved profile removed via Settings");
  }

  if (uiActionConfigWifiScan) {
    uiActionConfigWifiScan = false;
    uiActionConfigWifiSelectAp = -1;
    uiWifiScanCount = 0;
    for (uint8_t i = 0; i < UI_WIFI_SCAN_RESULT_MAX; ++i) {
      uiWifiScanSsid[i] = "";
      uiWifiScanRssi[i] = -127;
      uiWifiScanSecure[i] = false;
    }
    uiRenderConfigWifiApList();
    uiSetConfigWifiStatus("Scanning nearby APs...");
    Serial.println("[WIFI_UI] AP scan start");

    const int count = WiFi.scanNetworks(false, true);
    if (count < 0) {
      uiSetConfigWifiStatus(String("AP scan failed (") + count + ")");
      Serial.println(String("[WIFI_UI] AP scan failed code=") + count);
    } else {
      for (int i = 0; i < count; ++i) {
        String ssid = WiFi.SSID(i);
        ssid.replace("\r", "");
        ssid.replace("\n", "");
        ssid.trim();
        if (ssid.length() == 0) {
          continue;
        }

        const int32_t rssi = WiFi.RSSI(i);
        const bool secure = WiFi.encryptionType(i) != WIFI_AUTH_OPEN;

        int8_t existingIndex = -1;
        for (uint8_t slot = 0; slot < uiWifiScanCount; ++slot) {
          if (uiWifiScanSsid[slot] == ssid) {
            existingIndex = static_cast<int8_t>(slot);
            break;
          }
        }

        if (existingIndex >= 0) {
          if (rssi > uiWifiScanRssi[existingIndex]) {
            uiWifiScanRssi[existingIndex] = rssi;
            uiWifiScanSecure[existingIndex] = secure;
            int8_t bubble = existingIndex;
            while (bubble > 0 && uiWifiScanRssi[bubble] > uiWifiScanRssi[bubble - 1]) {
              const String swapSsid = uiWifiScanSsid[bubble - 1];
              const int32_t swapRssi = uiWifiScanRssi[bubble - 1];
              const bool swapSecure = uiWifiScanSecure[bubble - 1];
              uiWifiScanSsid[bubble - 1] = uiWifiScanSsid[bubble];
              uiWifiScanRssi[bubble - 1] = uiWifiScanRssi[bubble];
              uiWifiScanSecure[bubble - 1] = uiWifiScanSecure[bubble];
              uiWifiScanSsid[bubble] = swapSsid;
              uiWifiScanRssi[bubble] = swapRssi;
              uiWifiScanSecure[bubble] = swapSecure;
              --bubble;
            }
          }
          continue;
        }

        uint8_t insertAt = uiWifiScanCount;
        for (uint8_t slot = 0; slot < uiWifiScanCount; ++slot) {
          if (rssi > uiWifiScanRssi[slot]) {
            insertAt = slot;
            break;
          }
        }
        if (insertAt >= UI_WIFI_SCAN_RESULT_MAX) {
          continue;
        }

        const int end = uiWifiScanCount < UI_WIFI_SCAN_RESULT_MAX
                            ? static_cast<int>(uiWifiScanCount)
                            : static_cast<int>(UI_WIFI_SCAN_RESULT_MAX - 1);
        for (int shift = end; shift > static_cast<int>(insertAt); --shift) {
          uiWifiScanSsid[shift] = uiWifiScanSsid[shift - 1];
          uiWifiScanRssi[shift] = uiWifiScanRssi[shift - 1];
          uiWifiScanSecure[shift] = uiWifiScanSecure[shift - 1];
        }

        uiWifiScanSsid[insertAt] = ssid;
        uiWifiScanRssi[insertAt] = rssi;
        uiWifiScanSecure[insertAt] = secure;
        if (uiWifiScanCount < UI_WIFI_SCAN_RESULT_MAX) {
          uiWifiScanCount++;
        }
      }

      if (uiWifiScanCount == 0) {
        uiSetConfigWifiStatus("No APs found. Move closer and scan again.");
        Serial.println("[WIFI_UI] AP scan found no visible SSIDs");
      } else {
        uiSetConfigWifiStatus("Scan complete. Tap an AP then enter password.");
        Serial.println(
            String("[WIFI_UI] AP scan complete showing=") + uiWifiScanCount +
            " total=" + count);
        for (uint8_t i = 0; i < uiWifiScanCount; ++i) {
          Serial.println(
              String("[WIFI_UI] ap[") + i +
              "] '" + uiWifiScanSsid[i] +
              "' rssi=" + uiWifiScanRssi[i] +
              " secure=" + (uiWifiScanSecure[i] ? "1" : "0"));
        }
      }
    }
    WiFi.scanDelete();
    uiRenderConfigWifiApList();
  }

  if (uiActionConfigWifiSelectAp >= 0) {
    const int8_t selectedIndex = uiActionConfigWifiSelectAp;
    uiActionConfigWifiSelectAp = -1;

    if (selectedIndex >= 0 &&
        selectedIndex < static_cast<int8_t>(uiWifiScanCount) &&
        uiTaConfigWifiSsid) {
      const String selectedSsid = uiWifiScanSsid[selectedIndex];
      String previousSsid = String(lv_textarea_get_text(uiTaConfigWifiSsid));
      previousSsid.replace("\r", "");
      previousSsid.replace("\n", "");
      previousSsid.trim();

      lv_textarea_set_text(uiTaConfigWifiSsid, selectedSsid.c_str());
      if (uiTaConfigWifiPassword && previousSsid != selectedSsid) {
        lv_textarea_set_text(uiTaConfigWifiPassword, "");
      }

      uiSetConfigWifiStatus(String("Selected: ") + clipText(selectedSsid, 28) + ". Enter password.");
      if (uiTaConfigWifiPassword) {
        uiSetConfigWifiKeyboardVisible(true, uiTaConfigWifiPassword);
      } else {
        uiSetConfigWifiKeyboardVisible(true, uiTaConfigWifiSsid);
      }
    }
  }

  if (uiActionConfigWifiSave || uiActionConfigWifiConnect) {
    const bool connectRequested = uiActionConfigWifiConnect;
    uiActionConfigWifiSave = false;
    uiActionConfigWifiConnect = false;

    if (!uiTaConfigWifiSsid || !uiTaConfigWifiPassword) {
      uiSetConfigWifiStatus("Wi-Fi editor unavailable");
    } else {
      String ssid = String(lv_textarea_get_text(uiTaConfigWifiSsid));
      String password = String(lv_textarea_get_text(uiTaConfigWifiPassword));
      ssid.replace("\r", "");
      ssid.replace("\n", "");
      password.replace("\r", "");
      password.replace("\n", "");
      ssid.trim();

      if (ssid.length() == 0) {
        uiSetConfigWifiStatus("SSID is required");
      } else {
        configuredSsid = ssid;
        configuredPassword = password;
        wifiProfileFromPrefs = true;
        wifiFallbackToSecretsAttempted = false;
        reconnectSsid = configuredSsid;
        reconnectPassword = configuredPassword;
        saveWifiConfig(configuredSsid, configuredPassword);
        invalidateHaAuthProbeCache();
        uiSetConfigWifiStatus(String("Saved profile: ") + clipText(configuredSsid, 34));

        if (connectRequested) {
          if (stateBusy()) {
            uiSetConfigWifiStatus("Saved. Connect after current task");
          } else {
            if (WiFi.status() == WL_CONNECTED) {
              WiFi.disconnect(false, false);
              delay(80);
            }
            wifiReconnectFailures = 0;
            wifiReconnectPending = false;
            wifiNextRetryAtMs = 0;
            scheduleWifiReconnect(nowMs, true, "settings wifi connect");
            setState(AssistantState::ConnectingWiFi, String("Connecting ") + clipText(configuredSsid, 24));
            uiSetControlsStatus("Reconnecting Wi-Fi");
            uiSetConfigWifiStatus(String("Connecting ") + clipText(configuredSsid, 34));
          }
        }
      }
    }
  }

  if (uiActionRecoverAudio) {
    uiActionRecoverAudio = false;
    if (stateBusy()) {
      uiSetControlsStatus("Fix audio after current response");
    } else {
      uiSetControlsStatus("Fixing audio...");
      softRecoverRuntime("manual UI recovery");
    }
  }

  if (uiActionRecordToSd) {
    uiActionRecordToSd = false;
    if (stateBusy() && !sdRecorderActive) {
      uiSetRecorderStatus("Wait for current task");
    } else {
      uiNavigateToTab(UI_TAB_INDEX_RECORDER, true, LV_ANIM_ON);
    }
  }

  if (uiActionRecorderToggle) {
    uiActionRecorderToggle = false;
    if (sdRecorderActive) {
      sdRecorderStopRequested = true;
      uiSetRecorderStatus("Stopping recording...");
    } else if (stateBusy()) {
      uiSetRecorderStatus("Wait for current task");
    } else if (!startSdRecorderSession()) {
      // start function sets status
    }
  }

  if (uiActionRecorderRefresh) {
    uiActionRecorderRefresh = false;
    if (sdRecorderActive) {
      uiSetRecorderStatus("Stop recording before scan");
    } else if (!sdReady) {
      String sdErr;
      sdReady = initSdCard(sdErr);
      if (!sdReady) {
        uiSetRecorderStatus("SD mount failed: " + clipText(sdErr, 34));
      } else {
        refreshSdRecorderFileList(true);
        uiSetRecorderStatus("SD scan complete");
      }
    } else {
      refreshSdRecorderFileList(true);
      uiSetRecorderStatus("SD scan complete");
    }
  }

  if (uiActionRecorderPrevFile) {
    uiActionRecorderPrevFile = false;
    if (!sdRecorderActive && sdRecorderFileCount > 0) {
      if (sdRecorderSelected <= 0) {
        sdRecorderSelected = sdRecorderFileCount - 1;
      } else {
        sdRecorderSelected--;
      }
      uiRefreshSdRecorderLabels();
    }
  }

  if (uiActionRecorderNextFile) {
    uiActionRecorderNextFile = false;
    if (!sdRecorderActive && sdRecorderFileCount > 0) {
      if (sdRecorderSelected < 0 || sdRecorderSelected >= (sdRecorderFileCount - 1)) {
        sdRecorderSelected = 0;
      } else {
        sdRecorderSelected++;
      }
      uiRefreshSdRecorderLabels();
    }
  }

  if (uiActionRecorderTranscribe) {
    uiActionRecorderTranscribe = false;
    if (sdRecorderActive) {
      uiSetRecorderStatus("Stop recording before STT");
    } else if (stateBusy()) {
      uiSetRecorderStatus("Wait for current task");
    } else {
      transcribeSelectedSdRecorder();
    }
  }

  if (sdRecorderListDirty && !sdRecorderActive) {
    refreshSdRecorderFileList(true);
  }

  if (uiActionTouchCycleMap) {
    uiActionTouchCycleMap = false;
    const uint8_t nextProfile = cycleTouchMapProfile();
    const String mapText = touchMapProfileText();
    Serial.println(String("[TOUCH] profile -> ") + mapText);
    uiSetControlsStatus(String("Touch map ") + String(nextProfile + 1) + "/2");
    uiSetNotesStatus(mapText);
    uiDirty = true;
  }

  if (uiActionNotesNew) {
    uiActionNotesNew = false;
    uiBeginNewNoteDraft(ASSISTANT_MANUAL_TEXT_INPUT_ENABLED != 0);
    saveNotesData();
  }

  if (uiActionNotesVoiceCapture) {
    uiActionNotesVoiceCapture = false;
    if (stateBusy()) {
      cycleCancelRequested = true;
      uiSetNotesStatus("Stop requested");
    } else {
      notesVoiceCaptureAppendPending = true;
      cycleCancelRequested = false;
      requestCapture(CaptureRequestSource::Unknown, "NOTES");
      uiSetNotesStatus("Listening...");
    }
  }

  if (uiActionNotesToggleKeyboard) {
    uiActionNotesToggleKeyboard = false;
#if ASSISTANT_MANUAL_TEXT_INPUT_ENABLED
    uiShowNotesKeyboard(!notesKeyboardVisible);
#else
    uiShowNotesKeyboard(false);
    uiSetNotesStatus("Manual typing disabled; use voice");
#endif
  }

  if (uiActionNotesSave) {
    uiActionNotesSave = false;
    String savedPath;
    String saveErr;
    if (!saveNotesDraftToSd(savedPath, saveErr)) {
      uiSetNotesStatus("Save failed: " + clipText(saveErr, 34));
    } else {
      uiRefreshNotesPathLabel();
      uiSetNotesStatus("Saved " + clipText(savedPath, 34));
    }
  }

  if (uiActionRefreshTodo) {
    uiActionRefreshTodo = false;
    if (stateBusy()) {
      uiSetTodoStatus("Waiting for voice response...");
    } else {
      uiSyncTodoInProgress = true;
      uiDirty = true;
      drawScreen(true);
      refreshTodoFromHa();
      uiSyncTodoInProgress = false;
      uiLastSyncCompletedAtMs = millis();
      uiDirty = true;
    }
  }

  if (uiActionRefreshCalendar) {
    uiActionRefreshCalendar = false;
    if (stateBusy()) {
      uiSetCalendarStatus("Waiting for voice response...");
    } else {
      uiSyncCalendarInProgress = true;
      uiDirty = true;
      drawScreen(true);
      refreshCalendarFromHa();
      uiSyncCalendarInProgress = false;
      uiLastSyncCompletedAtMs = millis();
      uiDirty = true;
    }
  }

  if (uiActionNotesAddTranscript) {
    uiActionNotesAddTranscript = false;
    appendNoteEntry("STT", lastTranscript);
  }

  if (uiActionNotesAddReply) {
    uiActionNotesAddReply = false;
    appendNoteEntry("Reply", lastReply);
  }

  if (uiActionNotesClear) {
    uiActionNotesClear = false;
    notesText = "";
    notesActivePath = "";
    if (uiTaNotesEditor) {
      lv_textarea_set_text(uiTaNotesEditor, "");
    }
    saveNotesData();
    uiRefreshNotesPathLabel();
    uiSetNotesStatus("Notes cleared");
  }

  if (captureRequested && (state == AssistantState::Idle || state == AssistantState::Error)) {
    const CaptureRequestSource triggerSource = captureSource;
    captureRequested = false;
    captureSource = CaptureRequestSource::Unknown;
    runAssistantCycle(triggerSource);
  }

  drawScreen(false);
  delay(6);
}
