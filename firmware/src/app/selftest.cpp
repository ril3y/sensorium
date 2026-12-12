#include "selftest.h"
#include <Arduino.h>
#include "hal/board.h"
#include "drivers/bus/i2c_bus.h"
#include "drivers/imu/imu.h"
#include "drivers/power/power.h"
#include "drivers/mic/mic.h"

void runSelftest(Board& b, JsonObject out) {
    if (I2cBus* bus = b.i2c()) {
        JsonArray found = out["i2c"].to<JsonArray>();
        bus->scan([&](uint8_t a) {
            char s[6];
            snprintf(s, sizeof s, "0x%02X", a);
            found.add(s);
        });
    }
    JsonObject imu = out["imu"].to<JsonObject>();
    if (Imu* i = b.imu()) {
        imu["ok"] = true;
        imu["chip"] = i->name();
        imu["who_am_i"] = i->whoAmI();
    } else {
        imu["ok"] = false;
    }
    JsonObject pw = out["power"].to<JsonObject>();
    pw["ok"] = b.power() != nullptr;
    if (Power* p = b.power()) pw["chip"] = p->name();

    JsonObject mic = out["mic"].to<JsonObject>();
    mic["ok"] = b.mic() != nullptr;
    if (Mic* m = b.mic()) mic["chip"] = m->name();
}
