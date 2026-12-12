#pragma once
// Abstract IMU. Boards hand out an Imu*; nothing above the driver layer knows the part.

#include <math.h>
#include <stdint.h>

struct ImuRawSample {
    int16_t ax, ay, az;   // accel, raw LSB
    int16_t gx, gy, gz;   // gyro, raw LSB
    int16_t temp;         // die temperature, raw
};

struct ImuSample {
    float ax, ay, az;     // g
    float gx, gy, gz;     // deg/s
    float tempC;
};

class Imu {
public:
    virtual ~Imu() = default;

    virtual const char* name() const = 0;
    virtual bool begin() = 0;
    virtual uint8_t whoAmI() = 0;
    virtual bool identityOk() = 0;

    // Full-scale ranges. Return false if the value is not supported.
    virtual bool setAccelRangeG(uint8_t g) = 0;      // 2, 4, 8, 16
    virtual bool setGyroRangeDps(uint16_t dps) = 0;  // 250, 500, 1000, 2000

    virtual float accelLsbPerG() const = 0;
    virtual float gyroLsbPerDps() const = 0;

    virtual uint8_t accelRangeG() const { return (uint8_t)lroundf(32768.0f / accelLsbPerG()); }
    virtual uint16_t gyroRangeDps() const { return (uint16_t)lroundf(32768.0f / gyroLsbPerDps()); }

    virtual bool readRaw(ImuRawSample& s) = 0;
    virtual bool read(ImuSample& s) = 0;

    // Configures the chip to keep sensing at low power and pulse its interrupt pin (active
    // low) on motion above thresholdG lasting durationMs. Used for wake-on-motion while the
    // MCU is off. Returns false if unsupported.
    virtual bool armMotionWake(float /*thresholdG*/, uint32_t /*durationMs*/) { return false; }

    // High-rate streaming through the chip's FIFO, for vibration capture.
    // Frames are int16 in the board frame: accel x,y,z then (if gyro) gyro x,y,z.
    // Supported rates (Hz), ascending, 0-terminated; nullptr if streaming is unsupported.
    virtual const uint16_t* streamRates() const { return nullptr; }
    virtual bool streamStart(uint32_t /*rateHz*/, bool /*gyro*/) { return false; }
    // Moves up to maxFrames buffered frames into dst. Returns frames read (0 = none yet),
    // or -1 on a bus error. Never blocks for long.
    virtual int streamRead(int16_t* /*dst*/, size_t /*maxFrames*/) { return -1; }
    virtual void streamStop() {}
    // Times the FIFO was found full since streamStart (frames may have been lost).
    virtual uint32_t streamOverflows() const { return 0; }
};
