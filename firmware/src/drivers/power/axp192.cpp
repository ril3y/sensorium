#include "axp192.h"

namespace {
constexpr uint8_t POWER_STATUS   = 0x00;
constexpr uint8_t CHARGE_STATUS  = 0x01;
constexpr uint8_t POWER_OUT_CTRL = 0x12;   // bit2 LDO2, bit3 LDO3 enable
constexpr uint8_t LDO23_V        = 0x28;   // high nibble LDO2, low nibble LDO3
constexpr uint8_t VBUS_V         = 0x5A;
constexpr uint8_t TEMP_INTERNAL  = 0x5E;
constexpr uint8_t BAT_V          = 0x78;
constexpr uint8_t BAT_CHARGE_I   = 0x7A;
constexpr uint8_t BAT_DISCHG_I   = 0x7C;
constexpr uint8_t ADC_EN1        = 0x82;
constexpr uint8_t ADC_EN2        = 0x83;
constexpr uint8_t GPIO0_CTRL     = 0x90;
constexpr uint8_t GPIO0_LDO_V    = 0x91;

int percentFromVoltage(float v) {
    // Crude single-cell LiPo curve; good enough for a status display.
    if (v <= 3.30f) return 0;
    if (v >= 4.15f) return 100;
    return (int)((v - 3.30f) / (4.15f - 3.30f) * 100.0f + 0.5f);
}
}  // namespace

bool Axp192::begin() {
    uint8_t dummy;
    if (!bus_.readReg(addr_, POWER_STATUS, dummy)) return false;
    bool ok = bus_.writeReg(addr_, ADC_EN1, 0xFF);        // all battery/VBUS/ACIN ADCs
    ok &= bus_.updateReg(addr_, ADC_EN2, 0x80, 0x80);     // internal temperature ADC
    return ok;
}

bool Axp192::setGpio0Ldo(bool on, uint16_t mV) {
    if (!on) return bus_.updateReg(addr_, GPIO0_CTRL, 0x07, 0x07);  // floating
    if (mV < 1800) mV = 1800;
    if (mV > 3300) mV = 3300;
    uint8_t code = (mV - 1800) / 100;                      // 1.8-3.3 V, 100 mV steps
    bool ok = bus_.updateReg(addr_, GPIO0_LDO_V, 0xF0, code << 4);
    ok &= bus_.updateReg(addr_, GPIO0_CTRL, 0x07, 0x02);  // LDO mode
    return ok;
}

bool Axp192::setLdo(uint8_t n, bool on, uint16_t mV) {
    if (n != 2 && n != 3) return false;
    const uint8_t enBit = n == 2 ? 0x04 : 0x08;
    if (!on) return bus_.updateReg(addr_, POWER_OUT_CTRL, enBit, 0);
    if (mV < 1800) mV = 1800;
    if (mV > 3300) mV = 3300;
    uint8_t code = (mV - 1800) / 100;
    bool ok = n == 2 ? bus_.updateReg(addr_, LDO23_V, 0xF0, code << 4)
                     : bus_.updateReg(addr_, LDO23_V, 0x0F, code);
    ok &= bus_.updateReg(addr_, POWER_OUT_CTRL, enBit, enBit);
    return ok;
}

bool Axp192::read12(uint8_t reg, uint16_t& v) {
    uint8_t b[2];
    if (!bus_.readRegs(addr_, reg, b, 2)) return false;
    v = (b[0] << 4) | (b[1] & 0x0F);
    return true;
}

bool Axp192::read13(uint8_t reg, uint16_t& v) {
    uint8_t b[2];
    if (!bus_.readRegs(addr_, reg, b, 2)) return false;
    v = (b[0] << 5) | (b[1] & 0x1F);
    return true;
}

bool Axp192::read(PowerStatus& s) {
    uint8_t pwr, chg;
    uint16_t bv, ci, di, vb, t;
    if (!bus_.readReg(addr_, POWER_STATUS, pwr)) return false;
    if (!bus_.readReg(addr_, CHARGE_STATUS, chg)) return false;
    if (!read12(BAT_V, bv) || !read13(BAT_CHARGE_I, ci) || !read13(BAT_DISCHG_I, di) ||
        !read12(VBUS_V, vb) || !read12(TEMP_INTERNAL, t))
        return false;

    s.batteryPresent = chg & 0x20;
    s.charging       = chg & 0x40;
    s.externalPower  = pwr & 0xA0;          // ACIN (bit7) or VBUS (bit5)
    s.batteryV       = bv * 1.1e-3f;
    s.chargeMa       = ci * 0.5f;
    s.dischargeMa    = di * 0.5f;
    s.vbusV          = vb * 1.7e-3f;
    s.pmicTempC      = t * 0.1f - 144.7f;
    s.percentEstimate = s.batteryPresent ? percentFromVoltage(s.batteryV) : -1;
    return true;
}
