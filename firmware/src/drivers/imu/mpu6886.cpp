#include "mpu6886.h"
#include <Arduino.h>

namespace {
// MPU6886 register map (subset)
constexpr uint8_t SMPLRT_DIV   = 0x19;
constexpr uint8_t CONFIG       = 0x1A;
constexpr uint8_t GYRO_CONFIG  = 0x1B;
constexpr uint8_t ACCEL_CONFIG = 0x1C;
constexpr uint8_t ACCEL_CONFIG2= 0x1D;
constexpr uint8_t FIFO_EN      = 0x23;
constexpr uint8_t INT_PIN_CFG  = 0x37;
constexpr uint8_t INT_ENABLE   = 0x38;
constexpr uint8_t ACCEL_XOUT_H = 0x3B;
constexpr uint8_t USER_CTRL    = 0x6A;
constexpr uint8_t PWR_MGMT_1   = 0x6B;
constexpr uint8_t WHO_AM_I     = 0x75;

inline int16_t be16(const uint8_t* p) { return (int16_t)((p[0] << 8) | p[1]); }
}  // namespace

bool Mpu6886::begin() {
    if (!bus_.probe(addr_) || !identityOk()) return false;   // probe first: absent on some boards
    bool ok = true;
    ok &= bus_.writeReg(addr_, PWR_MGMT_1, 0x00);  delay(10);
    ok &= bus_.writeReg(addr_, PWR_MGMT_1, 0x80);  delay(10);  // reset
    ok &= bus_.writeReg(addr_, PWR_MGMT_1, 0x01);  delay(10);  // auto clock select
    ok &= bus_.writeReg(addr_, CONFIG, 0x01);                  // gyro DLPF 176 Hz
    ok &= bus_.writeReg(addr_, SMPLRT_DIV, 0x00);              // 1 kHz internal rate
    ok &= bus_.writeReg(addr_, ACCEL_CONFIG2, 0x00);
    ok &= bus_.writeReg(addr_, INT_ENABLE, 0x00);
    ok &= bus_.writeReg(addr_, USER_CTRL, 0x00);
    ok &= bus_.writeReg(addr_, FIFO_EN, 0x00);
    ok &= bus_.writeReg(addr_, INT_PIN_CFG, 0x22);
    ok &= setAccelRangeG(8);
    ok &= setGyroRangeDps(2000);
    delay(10);
    return ok;
}

uint8_t Mpu6886::whoAmI() {
    uint8_t v = 0;
    bus_.readReg(addr_, WHO_AM_I, v);
    return v;
}

bool Mpu6886::setAccelRangeG(uint8_t g) {
    uint8_t fs;
    switch (g) {
        case 2:  fs = 0; break;
        case 4:  fs = 1; break;
        case 8:  fs = 2; break;
        case 16: fs = 3; break;
        default: return false;
    }
    if (!bus_.writeReg(addr_, ACCEL_CONFIG, fs << 3)) return false;
    accelLsbPerG_ = 16384.0f / (1 << fs);
    return true;
}

bool Mpu6886::setGyroRangeDps(uint16_t dps) {
    uint8_t fs;
    switch (dps) {
        case 250:  fs = 0; break;
        case 500:  fs = 1; break;
        case 1000: fs = 2; break;
        case 2000: fs = 3; break;
        default: return false;
    }
    if (!bus_.writeReg(addr_, GYRO_CONFIG, fs << 3)) return false;
    gyroLsbPerDps_ = 131.0f / (1 << fs);
    return true;
}

bool Mpu6886::readRaw(ImuRawSample& s) {
    uint8_t b[14];
    if (!bus_.readRegs(addr_, ACCEL_XOUT_H, b, sizeof b)) return false;
    s.ax = be16(b + 0);  s.ay = be16(b + 2);  s.az = be16(b + 4);
    s.temp = be16(b + 6);
    s.gx = be16(b + 8);  s.gy = be16(b + 10); s.gz = be16(b + 12);
    return true;
}

bool Mpu6886::read(ImuSample& s) {
    ImuRawSample r;
    if (!readRaw(r)) return false;
    s.ax = r.ax / accelLsbPerG_;  s.ay = r.ay / accelLsbPerG_;  s.az = r.az / accelLsbPerG_;
    s.gx = r.gx / gyroLsbPerDps_; s.gy = r.gy / gyroLsbPerDps_; s.gz = r.gz / gyroLsbPerDps_;
    s.tempC = r.temp / 326.8f + 25.0f;
    return true;
}
