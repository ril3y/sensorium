#pragma once
#include "imu.h"
#include "drivers/bus/i2c_bus.h"

class Mpu6886 : public Imu {
public:
    static constexpr uint8_t kDefaultAddr = 0x68;
    static constexpr uint8_t kWhoAmIValue = 0x19;

    Mpu6886(I2cBus& bus, uint8_t addr = kDefaultAddr) : bus_(bus), addr_(addr) {}

    const char* name() const override { return "MPU6886"; }
    bool begin() override;
    uint8_t whoAmI() override;
    bool identityOk() override { return whoAmI() == kWhoAmIValue; }

    bool setAccelRangeG(uint8_t g) override;
    bool setGyroRangeDps(uint16_t dps) override;
    float accelLsbPerG() const override { return accelLsbPerG_; }
    float gyroLsbPerDps() const override { return gyroLsbPerDps_; }

    bool readRaw(ImuRawSample& s) override;
    bool read(ImuSample& s) override;

private:
    I2cBus& bus_;
    uint8_t addr_;
    float accelLsbPerG_ = 4096.0f;   // +-8 g
    float gyroLsbPerDps_ = 16.4f;    // +-2000 dps
};
