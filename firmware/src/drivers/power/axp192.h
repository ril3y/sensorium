#pragma once
#include "power.h"
#include "drivers/bus/i2c_bus.h"

class Axp192 : public Power {
public:
    static constexpr uint8_t kDefaultAddr = 0x34;

    Axp192(I2cBus& bus, uint8_t addr = kDefaultAddr) : bus_(bus), addr_(addr) {}

    const char* name() const override { return "AXP192"; }
    // Enables the ADCs only. Does NOT touch the DC-DC/LDO rails that keep the board alive.
    bool begin() override;
    bool read(PowerStatus& s) override;

    // AXP192 GPIO0 used as a low-noise LDO output (the board decides what it powers).
    bool setGpio0Ldo(bool on, uint16_t mV = 3300);
    // LDO2 / LDO3 rails (n = 2 or 3), 1.8-3.3 V. What they feed is board wiring.
    bool setLdo(uint8_t n, bool on, uint16_t mV = 3000);

private:
    bool read12(uint8_t reg, uint16_t& v);  // 8 high bits + 4 low bits
    bool read13(uint8_t reg, uint16_t& v);  // 8 high bits + 5 low bits

    I2cBus& bus_;
    uint8_t addr_;
};
