#include "m5pm1.h"

#include <Arduino.h>

namespace {
constexpr uint8_t REG_ID = 0x00, REG_PWR_SRC = 0x04, REG_WAKE_SRC = 0x05, REG_PWR_CFG = 0x06,
                  REG_HOLD_CFG = 0x07, REG_I2C_CFG = 0x09, REG_WDT_CNT = 0x0A, REG_SYS_CMD = 0x0C,
                  REG_GPIO_MODE = 0x10, REG_GPIO_OUT = 0x11, REG_GPIO_IN = 0x12, REG_GPIO_DRV = 0x13,
                  REG_GPIO_FUNC0 = 0x16, REG_GPIO_FUNC1 = 0x17, REG_WAKE_EN = 0x18, REG_WAKE_CFG = 0x19,
                  REG_VBAT = 0x22, REG_VIN = 0x24, REG_5VINOUT = 0x26, REG_TIM_CNT = 0x38,
                  REG_TIM_CFG = 0x3C, REG_TIM_KEY = 0x3D, REG_IRQ_STATUS1 = 0x40, REG_IRQ_STATUS2 = 0x41,
                  REG_IRQ_STATUS3 = 0x42, REG_BTN_STATUS = 0x48, REG_BTN_CFG1 = 0x49;
constexpr uint8_t PWR_CFG_CHG_EN = 0x01;
constexpr uint8_t HOLD_LDO = 0x20;
constexpr uint8_t CMD_SHUTDOWN = 0xA1, CMD_DOWNLOAD = 0xA3;
constexpr uint8_t TIM_ACTION_POWER_ON = 0x03, TIM_ARM = 0x08, TIM_RELOAD = 0xA5;

// Rough single-cell LiPo state of charge from resting voltage.
int percentFromVolts(float v) {
    static const float kV[] = {3.30f, 3.60f, 3.70f, 3.75f, 3.80f, 3.85f, 3.95f, 4.05f, 4.15f};
    static const int kP[] = {0, 5, 15, 30, 45, 55, 70, 85, 100};
    if (v <= kV[0]) return 0;
    for (size_t i = 1; i < sizeof kV / sizeof *kV; ++i) {
        if (v < kV[i]) return kP[i - 1] + (int)((v - kV[i - 1]) / (kV[i] - kV[i - 1]) * (kP[i] - kP[i - 1]));
    }
    return 100;
}
}  // namespace

bool M5pm1::rd(uint8_t reg, uint8_t& v) {
    // The PM1 can miss a transaction now and then; retry a few times.
    for (int i = 0; i < 3; ++i) {
        if (bus_.readReg(addr_, reg, v)) return true;
        delay(1);
    }
    return false;
}
bool M5pm1::rd16(uint8_t reg, uint16_t& v) {
    uint8_t b[2];
    for (int i = 0; i < 3; ++i) {
        if (bus_.readRegs(addr_, reg, b, 2)) { v = (uint16_t)(b[1] << 8 | b[0]); return true; }   // mV, all 16 bits (5 V needs 13)
        delay(1);
    }
    return false;
}
bool M5pm1::wr(uint8_t reg, uint8_t v) {
    for (int i = 0; i < 3; ++i) {
        if (bus_.writeReg(addr_, reg, v)) return true;
        delay(1);
    }
    return false;
}
bool M5pm1::upd(uint8_t reg, uint8_t mask, uint8_t value) {
    uint8_t cur;
    return rd(reg, cur) && wr(reg, (cur & ~mask) | (value & mask));
}

bool M5pm1::begin() {
    uint8_t id;
    if (!rd(REG_ID, id)) return false;
    rd(REG_WAKE_SRC, wake_);
    wake_ &= 0x7F;
    wr(REG_WAKE_SRC, 0x00);           // write-0-to-clear
    wr(REG_I2C_CFG, 0x10);            // 400 kHz, never sleep on I2C idle
    wr(REG_WDT_CNT, 0x00);            // watchdog off
    wr(REG_TIM_CFG, 0x00);            // cancel any wake timer from before the power-off
    wr(REG_TIM_KEY, TIM_RELOAD);
    wr(REG_WAKE_EN, 0x00);            // no GPIO wake while running
    upd(REG_HOLD_CFG, HOLD_LDO, 0);
    wr(REG_IRQ_STATUS1, 0); wr(REG_IRQ_STATUS2, 0); wr(REG_IRQ_STATUS3, 0);
    setCharging(true);                // CHG_EN clears itself on every reset
    if (chgPin_ >= 0) gpioInput(chgPin_);
    ok_ = true;
    return true;
}

const char* M5pm1::wakeName(uint8_t b) {
    if (b & kWakeGpio) return "gpio";
    if (b & kWakeTimer) return "timer";
    if (b & kWakePowerButton) return "power_button";
    if (b & kWakeResetButton) return "reset_button";
    if (b & kWakeVin) return "usb_plugged";
    if (b & kWakeCommand) return "reset_command";
    if (b & kWake5vInOut) return "5v_port";
    return "reset";
}

bool M5pm1::setFunction(uint8_t pin, uint8_t fn) {
    if (pin > 4) return false;
    if (pin == 4) return upd(REG_GPIO_FUNC1, 0x03, fn);
    return upd(REG_GPIO_FUNC0, 0x03 << (pin * 2), fn << (pin * 2));
}

bool M5pm1::gpioOutput(uint8_t pin, bool high) {
    if (pin > 4) return false;
    uint8_t m = 1 << pin;
    return setFunction(pin, 0) && upd(REG_GPIO_DRV, m, 0) && upd(REG_GPIO_OUT, m, high ? m : 0) &&
           upd(REG_GPIO_MODE, m, m);
}

bool M5pm1::gpioInput(uint8_t pin) {
    if (pin > 4) return false;
    return setFunction(pin, 0) && upd(REG_GPIO_MODE, 1 << pin, 0);
}

bool M5pm1::gpioRead(uint8_t pin, bool& high) {
    uint8_t v;
    if (pin > 4 || !rd(REG_GPIO_IN, v)) return false;
    high = v & (1 << pin);
    return true;
}

bool M5pm1::setCharging(bool enable) { return upd(REG_PWR_CFG, PWR_CFG_CHG_EN, enable ? PWR_CFG_CHG_EN : 0); }

bool M5pm1::setSingleClickReset(bool enable) { return upd(REG_BTN_CFG1, 0x01, enable ? 0 : 1); }

uint8_t M5pm1::takeButtonClicks() {
    uint8_t v;
    if (!rd(REG_IRQ_STATUS3, v)) return 0;
    uint8_t pending = v & 0x05;   // bit0 single, bit2 double (bit1 = wake event, keep)
    if (!pending) return 0;
    wr(REG_IRQ_STATUS3, v & ~pending & 0x07);
    return (pending & 0x01 ? 1 : 0) | (pending & 0x04 ? 2 : 0);
}

bool M5pm1::readButton(bool& down, bool& pressedSince) {
    uint8_t v;
    if (!rd(REG_BTN_STATUS, v)) return false;
    down = v & 0x01;
    pressedSince = v & 0x80;
    return true;
}

bool M5pm1::read(PowerStatus& s) {
    uint16_t vbat = 0, vin = 0, v5 = 0;
    uint8_t src = 0, cfg = 0;
    if (!rd16(REG_VBAT, vbat) || !rd16(REG_VIN, vin) || !rd(REG_PWR_SRC, src)) return false;
    rd(REG_PWR_CFG, cfg);
    if (rd16(REG_5VINOUT, v5)) s.port5vV = v5 / 1000.0f;
    srcBits_ = src;
    s.batteryV = vbat / 1000.0f;
    s.batteryPresent = vbat > 2500;
    s.vbusV = vin / 1000.0f;
    s.externalPower = (src & 0x01) || vin > 4000;
    s.charging = false;
    if (chgPin_ >= 0 && (cfg & PWR_CFG_CHG_EN) && s.externalPower) {
        bool high = true;
        if (gpioRead(chgPin_, high)) s.charging = !high;   // CHG_STAT low = charging
    }
    s.percentEstimate = s.batteryPresent ? percentFromVolts(s.batteryV) : -1;
    return true;
}

bool M5pm1::powerOff(uint32_t timerS, int wakeGpio, bool keepLdo) {
    wr(REG_IRQ_STATUS1, 0); wr(REG_IRQ_STATUS2, 0); wr(REG_IRQ_STATUS3, 0);
    wr(REG_WAKE_SRC, 0x00);
    if (timerS) {
        uint8_t cnt[4] = {(uint8_t)timerS, (uint8_t)(timerS >> 8), (uint8_t)(timerS >> 16),
                          (uint8_t)((timerS >> 24) & 0x7F)};
        if (!bus_.writeRegs(addr_, REG_TIM_CNT, cnt, 4)) return false;
        if (!wr(REG_TIM_CFG, TIM_ARM | TIM_ACTION_POWER_ON)) return false;
    }
    if (wakeGpio >= 0 && wakeGpio <= 4) {
        uint8_t m = 1 << wakeGpio;
        if (!upd(REG_GPIO_MODE, m, 0) ||              // input
            !setFunction(wakeGpio, 2) ||              // WAKE function
            !upd(REG_WAKE_CFG, m, 0) ||               // falling edge
            !upd(REG_WAKE_EN, m, m)) return false;
    }
    if (keepLdo && !upd(REG_HOLD_CFG, HOLD_LDO, HOLD_LDO)) return false;
    delay(5);
    return wr(REG_SYS_CMD, CMD_SHUTDOWN);
}

bool M5pm1::enterDownloadMode() { return wr(REG_SYS_CMD, CMD_DOWNLOAD); }
