#include "bmi270.h"

#include <Arduino.h>
#include "bmi270_config.h"

namespace {
constexpr uint8_t REG_CHIP_ID = 0x00, REG_DATA_ACC = 0x0C, REG_INTERNAL_STATUS = 0x21,
                  REG_TEMP = 0x22, REG_FIFO_LENGTH = 0x24, REG_FIFO_DATA = 0x26,
                  REG_FIFO_DOWNS = 0x45, REG_FIFO_CONFIG_0 = 0x48, REG_FIFO_CONFIG_1 = 0x49, REG_FEAT_PAGE = 0x2F, REG_FEATURES = 0x30, REG_ACC_CONF = 0x40,
                  REG_ACC_RANGE = 0x41, REG_GYR_CONF = 0x42, REG_GYR_RANGE = 0x43,
                  REG_INT1_IO_CTRL = 0x53, REG_INT2_IO_CTRL = 0x54, REG_INT_LATCH = 0x55,
                  REG_INT1_MAP_FEAT = 0x56, REG_INT2_MAP_FEAT = 0x57, REG_INIT_CTRL = 0x59,
                  REG_INIT_ADDR_0 = 0x5B, REG_INIT_DATA = 0x5E, REG_PWR_CONF = 0x7C,
                  REG_PWR_CTRL = 0x7D, REG_CMD = 0x7E;
constexpr uint8_t CMD_SOFT_RESET = 0xB6, CMD_FIFO_FLUSH = 0xB0;
constexpr size_t kFifoBytes = 2048;
constexpr uint8_t ACC_CONF_100HZ_PERF = 0xA8;   // perf mode, normal bandwidth, 100 Hz
constexpr uint8_t ACC_CONF_50HZ_LOWPOWER = 0x07; // low-power (averaging) mode, 50 Hz
constexpr uint8_t GYR_CONF_200HZ_PERF = 0xE9;
constexpr uint8_t ANY_MOTION_PAGE = 1, ANY_MOTION_OFFSET = 0x0C;
}  // namespace

uint8_t Bmi270::whoAmI() {
    uint8_t v = 0;
    bus_.readReg(addr_, REG_CHIP_ID, v);
    return v;
}

bool Bmi270::uploadConfig() {
    bus_.writeReg(addr_, REG_INIT_CTRL, 0x00);
    const size_t total = sizeof kBmi270ConfigFile;
    for (size_t i = 0; i < total; i += I2cBus::kMaxWrite) {
        size_t n = total - i < I2cBus::kMaxWrite ? total - i : I2cBus::kMaxWrite;
        uint8_t addr[2] = {(uint8_t)((i / 2) & 0x0F), (uint8_t)((i / 2) >> 4)};
        if (!bus_.writeRegs(addr_, REG_INIT_ADDR_0, addr, 2)) return false;
        if (!bus_.writeRegs(addr_, REG_INIT_DATA, kBmi270ConfigFile + i, n)) return false;
    }
    bus_.writeReg(addr_, REG_INIT_CTRL, 0x01);
    for (int i = 0; i < 30; ++i) {   // datasheet: init completes within 20 ms
        delay(5);
        uint8_t st = 0;
        if (bus_.readReg(addr_, REG_INTERNAL_STATUS, st) && (st & 0x0F) == 0x01) return true;
    }
    return false;
}

bool Bmi270::begin() {
    if (!identityOk() && !identityOk()) return false;   // first access after power-up may NACK
    bus_.writeReg(addr_, REG_CMD, CMD_SOFT_RESET);
    delay(3);
    whoAmI();                                         // dummy read after reset
    bus_.writeReg(addr_, REG_PWR_CONF, 0x00);         // advanced power save off
    delay(1);
    if (!uploadConfig()) return false;
    bus_.writeReg(addr_, REG_PWR_CTRL, 0x0E);         // accel + gyro + temperature on
    bus_.writeReg(addr_, REG_ACC_CONF, ACC_CONF_100HZ_PERF);
    bus_.writeReg(addr_, REG_GYR_CONF, GYR_CONF_200HZ_PERF);
    setAccelRangeG(8);
    setGyroRangeDps(2000);
    // Interrupt outputs off while running (they only matter for wake-on-motion).
    bus_.writeReg(addr_, REG_INT1_IO_CTRL, 0x00);
    bus_.writeReg(addr_, REG_INT2_IO_CTRL, 0x00);
    delay(20);
    return true;
}

bool Bmi270::setAccelRangeG(uint8_t g) {
    uint8_t code;
    switch (g) {
        case 2: code = 0; break;
        case 4: code = 1; break;
        case 8: code = 2; break;
        case 16: code = 3; break;
        default: return false;
    }
    if (!bus_.writeReg(addr_, REG_ACC_RANGE, code)) return false;
    accelRange_ = g;
    return true;
}

bool Bmi270::setGyroRangeDps(uint16_t dps) {
    uint8_t code;
    switch (dps) {
        case 2000: code = 0; break;
        case 1000: code = 1; break;
        case 500: code = 2; break;
        case 250: code = 3; break;
        case 125: code = 4; break;
        default: return false;
    }
    if (!bus_.writeReg(addr_, REG_GYR_RANGE, code)) return false;
    gyroRange_ = dps;
    return true;
}

void Bmi270::remap(int16_t& x, int16_t& y, int16_t& z) const {
    const int16_t in[3] = {x, y, z};
    int16_t out[3];
    for (int i = 0; i < 3; ++i) {
        int32_t v = in[map_.src[i]] * map_.sign[i];
        out[i] = v > 32767 ? 32767 : (int16_t)v;   // -(-32768) saturates
    }
    x = out[0]; y = out[1]; z = out[2];
}

bool Bmi270::readRaw(ImuRawSample& s) {
    uint8_t b[12];
    if (!bus_.readRegs(addr_, REG_DATA_ACC, b, sizeof b)) return false;
    auto w = [&](int i) { return (int16_t)(b[i + 1] << 8 | b[i]); };
    s.ax = w(0); s.ay = w(2); s.az = w(4);
    s.gx = w(6); s.gy = w(8); s.gz = w(10);
    remap(s.ax, s.ay, s.az);
    remap(s.gx, s.gy, s.gz);
    uint8_t t[2];
    s.temp = bus_.readRegs(addr_, REG_TEMP, t, 2) ? (int16_t)(t[1] << 8 | t[0]) : (int16_t)0x8000;
    return true;
}

bool Bmi270::read(ImuSample& s) {
    ImuRawSample r;
    if (!readRaw(r)) return false;
    const float a = accelLsbPerG(), g = gyroLsbPerDps();
    s.ax = r.ax / a; s.ay = r.ay / a; s.az = r.az / a;
    s.gx = r.gx / g; s.gy = r.gy / g; s.gz = r.gz / g;
    s.tempC = r.temp == (int16_t)0x8000 ? NAN : 23.0f + r.temp / 512.0f;
    return true;
}

bool Bmi270::armMotionWake(float thresholdG, uint32_t durationMs) {
    // Any-motion feature, feature page 1, offset 0x0C (two 16-bit words):
    //   word 1: duration in 20 ms steps [12:0], x/y/z select [15:13]
    //   word 2: threshold in 1/2048 g [10:0], out_conf [14:11], enable [15]
    // out_conf comes from the config file loaded in begin() and routes the feature to
    // INT_STATUS_0 / the pin maps; zeroing it silences the feature. So, like Bosch's
    // driver, read the page, change only duration/axes/threshold/enable, write it all back.
    uint32_t dur = durationMs / 20;
    if (dur < 1) dur = 1;
    if (dur > 0x1FFF) dur = 0x1FFF;
    uint32_t thr = (uint32_t)lroundf(thresholdG * 2048.0f);
    if (thr < 1) thr = 1;
    if (thr > 0x7FF) thr = 0x7FF;

    if (!bus_.writeReg(addr_, REG_PWR_CONF, 0x00)) return false;   // feature regs need power save off
    delay(1);
    uint8_t page[16];
    if (!bus_.writeReg(addr_, REG_FEAT_PAGE, ANY_MOTION_PAGE)) return false;
    if (!bus_.readRegs(addr_, REG_FEATURES, page, sizeof page)) return false;
    uint16_t w1 = page[ANY_MOTION_OFFSET] | page[ANY_MOTION_OFFSET + 1] << 8;
    uint16_t w2 = page[ANY_MOTION_OFFSET + 2] | page[ANY_MOTION_OFFSET + 3] << 8;
    uint16_t outConf = (w2 >> 11) & 0x0F;
    if (outConf == 0) outConf = 7;                    // never leave the output disabled
    lastAnyMotionOutConf_ = outConf;
    w1 = (uint16_t)(dur | 0xE000);                    // x, y, z selected
    w2 = (uint16_t)(0x8000 | outConf << 11 | thr);    // enable, routing, threshold
    page[ANY_MOTION_OFFSET] = (uint8_t)w1;
    page[ANY_MOTION_OFFSET + 1] = (uint8_t)(w1 >> 8);
    page[ANY_MOTION_OFFSET + 2] = (uint8_t)w2;
    page[ANY_MOTION_OFFSET + 3] = (uint8_t)(w2 >> 8);
    bool ok = bus_.writeRegs(addr_, REG_FEATURES, page, sizeof page);
    ok = bus_.writeReg(addr_, REG_FEAT_PAGE, 0) && ok;
    if (!ok) return false;
    // Accel only, low-power 50 Hz (the feature engine runs at 50 Hz).
    // Route any-motion to both interrupt pins (whichever the board wires), active low,
    // push-pull, non-latched: each detection is a low pulse.
    ok = bus_.writeReg(addr_, REG_ACC_CONF, ACC_CONF_50HZ_LOWPOWER) &&
         bus_.writeReg(addr_, REG_PWR_CTRL, 0x04) &&
         bus_.writeReg(addr_, REG_INT_LATCH, 0x00) &&
         bus_.writeReg(addr_, REG_INT1_MAP_FEAT, 0x40) &&
         bus_.writeReg(addr_, REG_INT2_MAP_FEAT, 0x40) &&
         bus_.writeReg(addr_, REG_INT1_IO_CTRL, 0x08) &&
         bus_.writeReg(addr_, REG_INT2_IO_CTRL, 0x08) &&
         bus_.writeReg(addr_, REG_PWR_CONF, 0x01);    // advanced power save on
    return ok;
}

// ---- FIFO streaming ----

const uint16_t* Bmi270::streamRates() const {
    static const uint16_t rates[] = {25, 50, 100, 200, 400, 800, 1600, 0};
    return rates;
}

bool Bmi270::streamStart(uint32_t rateHz, bool gyro) {
    uint8_t odr;
    switch (rateHz) {   // same ODR code for accel and gyro
        case 25: odr = 0x06; break;
        case 50: odr = 0x07; break;
        case 100: odr = 0x08; break;
        case 200: odr = 0x09; break;
        case 400: odr = 0x0A; break;
        case 800: odr = 0x0B; break;
        case 1600: odr = 0x0C; break;
        default: return false;
    }
    streamGyro_ = gyro;
    overflows_ = 0;
    bool ok = true;
    ok &= bus_.writeReg(addr_, REG_PWR_CONF, 0x00);
    ok &= bus_.writeReg(addr_, REG_PWR_CTRL, 0x0E);
    ok &= bus_.writeReg(addr_, REG_ACC_CONF, 0xA0 | odr);      // perf mode, normal bandwidth
    ok &= bus_.writeReg(addr_, REG_GYR_CONF, 0xE0 | odr);      // perf + low-noise, normal bw
    ok &= bus_.writeReg(addr_, REG_FIFO_DOWNS, 0x88);          // filtered data, no downsampling
    ok &= bus_.writeReg(addr_, REG_FIFO_CONFIG_0, 0x00);       // stream mode (keep newest)
    ok &= bus_.writeReg(addr_, REG_FIFO_CONFIG_1, gyro ? 0xC0 : 0x40);   // headerless
    ok &= bus_.writeReg(addr_, REG_CMD, CMD_FIFO_FLUSH);
    if (!ok) streamStop();   // don't leave the FIFO on / the ODR changed
    return ok;
}

int Bmi270::streamRead(int16_t* dst, size_t maxFrames) {
    const size_t frameBytes = streamGyro_ ? 12 : 6;
    uint8_t lb[2];
    if (!bus_.readRegs(addr_, REG_FIFO_LENGTH, lb, 2)) return -1;
    size_t len = (size_t)(lb[1] & 0x3F) << 8 | lb[0];
    if (len + frameBytes > kFifoBytes) overflows_++;
    size_t frames = len / frameBytes;
    if (frames > maxFrames) frames = maxFrames;

    // FIFO_DATA doesn't auto-increment: each burst read pops the next bytes.
    const size_t perRead = (I2cBus::kMaxWrite / frameBytes) * frameBytes;   // 120 bytes
    uint8_t b[I2cBus::kMaxWrite];
    size_t done = 0;
    while (done < frames) {
        size_t n = (frames - done) * frameBytes;
        if (n > perRead) n = perRead;
        if (!bus_.readRegs(addr_, REG_FIFO_DATA, b, n)) return done ? (int)done : -1;
        for (size_t o = 0; o < n; o += frameBytes) {
            auto w = [&](size_t i) { return (int16_t)(b[o + i + 1] << 8 | b[o + i]); };
            // Headerless frame order is gyro then accel; we emit accel first.
            size_t acc = streamGyro_ ? 6 : 0;
            int16_t* f = dst + done * (streamGyro_ ? 6 : 3);
            f[0] = w(acc); f[1] = w(acc + 2); f[2] = w(acc + 4);
            remap(f[0], f[1], f[2]);
            if (streamGyro_) {
                f[3] = w(0); f[4] = w(2); f[5] = w(4);
                remap(f[3], f[4], f[5]);
            }
            done++;
        }
    }
    return (int)done;
}

void Bmi270::streamStop() {
    bus_.writeReg(addr_, REG_FIFO_CONFIG_1, 0x00);
    bus_.writeReg(addr_, REG_CMD, CMD_FIFO_FLUSH);
    bus_.writeReg(addr_, REG_ACC_CONF, ACC_CONF_100HZ_PERF);
    bus_.writeReg(addr_, REG_GYR_CONF, GYR_CONF_200HZ_PERF);
}
