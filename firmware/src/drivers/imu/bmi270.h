#pragma once
// Bosch BMI270 6-axis IMU over I2C. Needs its 8 KB config blob uploaded at power-up.
// Reports in the board's frame: the board passes an axis map for how the chip is mounted.

#include "imu.h"
#include "drivers/bus/i2c_bus.h"

// out[i] = sign[i] * chip[src[i]]
struct ImuAxisMap {
    uint8_t src[3];
    int8_t  sign[3];
};
constexpr ImuAxisMap kImuAxisIdentity = {{0, 1, 2}, {1, 1, 1}};

class Bmi270 : public Imu {
public:
    static constexpr uint8_t kDefaultAddr = 0x68;
    static constexpr uint8_t kChipId = 0x24;

    Bmi270(I2cBus& bus, uint8_t addr = kDefaultAddr, ImuAxisMap map = kImuAxisIdentity)
        : bus_(bus), addr_(addr), map_(map) {}

    const char* name() const override { return "BMI270"; }
    bool begin() override;
    uint8_t whoAmI() override;
    bool identityOk() override { return whoAmI() == kChipId; }

    bool setAccelRangeG(uint8_t g) override;
    bool setGyroRangeDps(uint16_t dps) override;
    float accelLsbPerG() const override { return 32768.0f / accelRange_; }
    float gyroLsbPerDps() const override { return 32768.0f / gyroRange_; }
    uint8_t accelRangeG() const override { return accelRange_; }
    uint16_t gyroRangeDps() const override { return gyroRange_; }

    bool readRaw(ImuRawSample& s) override;
    bool read(ImuSample& s) override;

    bool armMotionWake(float thresholdG, uint32_t durationMs) override;
    uint8_t lastAnyMotionOutConf() const { return lastAnyMotionOutConf_; }   // diagnostics

    const uint16_t* streamRates() const override;
    bool streamStart(uint32_t rateHz, bool gyro) override;
    int streamRead(int16_t* dst, size_t maxFrames) override;
    void streamStop() override;
    uint32_t streamOverflows() const override { return overflows_; }

private:
    bool uploadConfig();
    void remap(int16_t& x, int16_t& y, int16_t& z) const;

    I2cBus& bus_;
    uint8_t addr_;
    ImuAxisMap map_;
    uint8_t accelRange_ = 8;
    uint16_t gyroRange_ = 2000;
    bool streamGyro_ = false;
    uint32_t overflows_ = 0;
    uint8_t lastAnyMotionOutConf_ = 0;
};
