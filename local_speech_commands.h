#pragma once

#include <ESP_SR.h>

enum LocalSpeechCommandId : int {
  LOCAL_SR_CMD_CANCEL = 0,
  LOCAL_SR_CMD_REPEAT = 1,
  LOCAL_SR_CMD_STATUS = 2,
  LOCAL_SR_CMD_SHOW_TODAY = 3,
  LOCAL_SR_CMD_SHOW_TASKS = 4,
  LOCAL_SR_CMD_SYNC_NOW = 5,
  LOCAL_SR_CMD_START_RECORDING = 6,
  LOCAL_SR_CMD_SAVE_NOTE = 7,
};

// Generated from the ESP_SR helper tool so the phoneme strings stay in the
// format expected by Espressif's command-mode recognizer.
static const sr_cmd_t kLocalSpeechCommands[] = {
    {0, "cancel", "KaNScL"},
    {0, "stop", "STnP"},
    {0, "nevermind", "NfVkMiND"},
    {1, "repeat", "RgPmT"},
    {2, "status", "STaTcS"},
    {3, "show today", "sb TcDd"},
    {4, "show tasks", "sb TaSKS"},
    {5, "sync now", "SglK Nt"},
    {6, "start recording", "STnRT RcKeRDgl"},
    {7, "save note", "SdV NbT"},
};

constexpr size_t kLocalSpeechCommandCount =
    sizeof(kLocalSpeechCommands) / sizeof(kLocalSpeechCommands[0]);
