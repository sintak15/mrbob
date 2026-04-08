#ifndef WIFI_ATTACKS_H
#define WIFI_ATTACKS_H

#include <Arduino.h>
#include <vector>
#include <WString.h>
#include "psram_allocator.h"

void startDeauthFlood(const uint8_t* target_bssid, const uint8_t* target_sta);
void startBeaconFlood(uint32_t count, const std::vector<String, PsramAllocator<String>>& ssids);
void stopFloods();

#endif // WIFI_ATTACKS_H