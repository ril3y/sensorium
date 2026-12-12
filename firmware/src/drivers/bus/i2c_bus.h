#pragma once
// Thread-safe wrapper around one I2C peripheral.
// Every device driver talks to the bus only through this class, so the bus can be
// shared between cores/tasks (e.g. IMU, RTC and PMIC on one internal bus).

#include <Arduino.h>
#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

class I2cBus {
public:
    explicit I2cBus(TwoWire& wire) : wire_(wire) {}

    bool begin(int sda, int scl, uint32_t hz);

    bool probe(uint8_t addr);
    bool readRegs(uint8_t addr, uint8_t reg, uint8_t* buf, size_t len);
    bool readReg(uint8_t addr, uint8_t reg, uint8_t& value) { return readRegs(addr, reg, &value, 1); }
    bool writeReg(uint8_t addr, uint8_t reg, uint8_t value);
    // Writes len bytes starting at reg in one transaction (len <= kMaxWrite).
    bool writeRegs(uint8_t addr, uint8_t reg, const uint8_t* buf, size_t len);
    static constexpr size_t kMaxWrite = 120;   // Wire's buffer is 128 bytes
    void setClock(uint32_t hz);
    bool updateReg(uint8_t addr, uint8_t reg, uint8_t mask, uint8_t value);

    // Calls fn(addr) for every responding 7-bit address. Returns the count found.
    template <typename Fn>
    int scan(Fn fn) {
        int found = 0;
        for (uint8_t a = 0x08; a < 0x78; ++a) {
            if (probe(a)) { fn(a); ++found; }
        }
        return found;
    }

private:
    class Lock {
    public:
        explicit Lock(SemaphoreHandle_t m) : m_(m) { xSemaphoreTake(m_, portMAX_DELAY); }
        ~Lock() { xSemaphoreGive(m_); }
    private:
        SemaphoreHandle_t m_;
    };

    TwoWire& wire_;
    SemaphoreHandle_t mutex_ = nullptr;
};
