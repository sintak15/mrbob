#pragma once

#include <cstdint>
#include <cstddef> // For size_t
#include "types.h" // For CompanionStatus

// I2C address of the companion MCU
// I2C address of the touch controller (on the same bus)
#define TOUCH_ADDR     0x38

// Functions to interact with the companion MCU
bool companion_probe();
bool companion_present();
size_t companion_status_len();
size_t companion_last_read_len();
bool companion_ping(uint8_t* out_rc = nullptr);
bool companion_touch_ping(uint8_t* out_rc = nullptr);
bool companion_read_status(CompanionStatus* out);
bool companion_set_target(uint8_t channel, const uint8_t bssid[6]);
bool companion_start_pmkid();
bool companion_stop_all();
bool companion_clear_result();