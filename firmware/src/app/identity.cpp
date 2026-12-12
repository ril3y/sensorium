#include "identity.h"

#include <Arduino.h>
#include <Preferences.h>
#include <esp_mac.h>
#include <string.h>

namespace {
char gId[24];
char gLabel[32];
bool gLoaded = false;

void load() {
    if (gLoaded) return;
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_BT);
    snprintf(gId, sizeof gId, "sensorium-%02X%02X", mac[4], mac[5]);
    Preferences p;
    if (p.begin("sensorium", true)) {
        p.getString("label", gLabel, sizeof gLabel);
        p.end();
    }
    gLoaded = true;
}
}  // namespace

const char* deviceId() { load(); return gId; }

const char* deviceLabel() {
    load();
    return gLabel[0] ? gLabel : gId;
}

bool setDeviceLabel(const char* label) {
    load();
    if (!label || strlen(label) >= sizeof gLabel) return false;
    Preferences p;
    if (!p.begin("sensorium", false)) return false;
    bool ok = label[0] ? p.putString("label", label) > 0 : p.remove("label") || true;
    p.end();
    if (ok) strlcpy(gLabel, label, sizeof gLabel);
    return ok;
}

uint32_t settingU32(const char* key, uint32_t def) {
    Preferences p;
    if (!p.begin("sensorium", true)) return def;
    uint32_t v = p.getUInt(key, def);
    p.end();
    return v;
}

bool setSettingU32(const char* key, uint32_t value) {
    Preferences p;
    if (!p.begin("sensorium", false)) return false;
    bool ok = p.putUInt(key, value) > 0;
    p.end();
    return ok;
}
