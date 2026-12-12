#pragma once
#include <stdint.h>
// Device identity reported to hosts. The id is stable and the same over every link (it is
// also the BLE name); the label is a user-chosen name kept in flash (NVS).

const char* deviceId();                 // "sensorium-XXXX" from the MAC
const char* deviceLabel();              // user label, or the id if none is set
bool setDeviceLabel(const char* label); // "" clears it; max 31 chars

// Small persisted settings (NVS), e.g. "screen". Keys up to 15 chars.
uint32_t settingU32(const char* key, uint32_t def);
bool setSettingU32(const char* key, uint32_t value);
