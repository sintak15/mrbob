#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\local_speech_commands.h"
#pragma once

#include <ESP_SR.h>

enum LocalSpeechCommandId : int {
  LOCAL_SR_CMD_WAKE_BOB = 0,
  LOCAL_SR_CMD_CANCEL = 1,
  LOCAL_SR_CMD_REPEAT = 2,
  LOCAL_SR_CMD_STATUS = 3,
  LOCAL_SR_CMD_SHOW_TODAY = 4,
  LOCAL_SR_CMD_SHOW_TASKS = 5,
  LOCAL_SR_CMD_SYNC_NOW = 6,
  LOCAL_SR_CMD_START_RECORDING = 7,
  LOCAL_SR_CMD_SAVE_NOTE = 8,
};

// Generated from the ESP_SR helper tool so the phoneme strings stay in the
// format expected by Espressif's command-mode recognizer.
static const sr_cmd_t kLocalSpeechCommands[] = {
    {0, "ok bob", "bKd BnB"},
    {0, "hey bob", "hd BnB"},
    {0, "mr bob", "MgSTk BnB"},
    {1, "cancel", "KaNScL"},
    {1, "stop", "STnP"},
    {1, "nevermind", "NfVkMiND"},
    {1, "ok bob cancel", "bKd BnB KaNScL"},
    {1, "ok bob stop", "bKd BnB STnP"},
    {1, "ok bob nevermind", "bKd BnB NfVkMiND"},
    {2, "repeat", "RgPmT"},
    {2, "ok bob repeat", "bKd BnB RgPmT"},
    {3, "status", "STaTcS"},
    {3, "ok bob status", "bKd BnB STaTcS"},
    {4, "show today", "sb TcDd"},
    {4, "ok bob show today", "bKd BnB sb TcDd"},
    {5, "show tasks", "sb TaSKS"},
    {5, "ok bob show tasks", "bKd BnB sb TaSKS"},
    {6, "sync now", "SglK Nt"},
    {6, "ok bob sync now", "bKd BnB SglK Nt"},
    {7, "start recording", "STnRT RcKeRDgl"},
    {7, "ok bob start recording", "bKd BnB STnRT RcKeRDgl"},
    {8, "save note", "SdV NbT"},
    {8, "ok bob save note", "bKd BnB SdV NbT"},
};

constexpr size_t kLocalSpeechCommandCount =
    sizeof(kLocalSpeechCommands) / sizeof(kLocalSpeechCommands[0]);
