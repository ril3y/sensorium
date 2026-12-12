#include "i2c_bus.h"

bool I2cBus::begin(int sda, int scl, uint32_t hz) {
    if (!mutex_) mutex_ = xSemaphoreCreateMutex();
    return wire_.begin(sda, scl, hz);
}

bool I2cBus::probe(uint8_t addr) {
    Lock l(mutex_);
    wire_.beginTransmission(addr);
    return wire_.endTransmission() == 0;
}

bool I2cBus::readRegs(uint8_t addr, uint8_t reg, uint8_t* buf, size_t len) {
    Lock l(mutex_);
    wire_.beginTransmission(addr);
    wire_.write(reg);
    if (wire_.endTransmission(false) != 0) return false;
    if (wire_.requestFrom(addr, (uint8_t)len) != len) return false;
    for (size_t i = 0; i < len; ++i) buf[i] = wire_.read();
    return true;
}

bool I2cBus::writeReg(uint8_t addr, uint8_t reg, uint8_t value) {
    Lock l(mutex_);
    wire_.beginTransmission(addr);
    wire_.write(reg);
    wire_.write(value);
    return wire_.endTransmission() == 0;
}

bool I2cBus::updateReg(uint8_t addr, uint8_t reg, uint8_t mask, uint8_t value) {
    uint8_t cur;
    if (!readReg(addr, reg, cur)) return false;
    return writeReg(addr, reg, (cur & ~mask) | (value & mask));
}

bool I2cBus::writeRegs(uint8_t addr, uint8_t reg, const uint8_t* buf, size_t len) {
    if (len > kMaxWrite) return false;
    Lock l(mutex_);
    wire_.beginTransmission(addr);
    wire_.write(reg);
    wire_.write(buf, len);
    return wire_.endTransmission() == 0;
}

void I2cBus::setClock(uint32_t hz) {
    Lock l(mutex_);
    wire_.setClock(hz);
}
