#include "es8311_audio.h"

#include <Arduino.h>
#include <math.h>

bool Es8311Audio::initCodec() {
    // Clock: MCLK taken from BCLK (reg 0x01 bit7), x8 multiplier (reg 0x02) = 256 fs.
    static const uint8_t kInit[][2] = {
        {0x00, 0x80},   // reset off, power on (slave mode)
        {0x01, 0xBF},   // MCLK = BCLK; clocks on for ADC and DAC
        {0x02, 0x18},   // pre-multiplier x8
        {0x0D, 0x01},   // power up analog circuits
        {0x0E, 0x02},   // enable PGA and ADC modulator
        {0x12, 0x00},   // power up DAC
        {0x13, 0x10},   // enable output to the speaker driver
        {0x14, 0x10},   // mic input MIC1P/MIC1N, PGA gain 0 dB
        {0x1C, 0x6A},   // ADC equalizer bypass, remove DC in the digital domain
        {0x32, 0xBF},   // DAC volume 0 dB
        {0x37, 0x08},   // DAC equalizer bypass
    };
    for (auto& r : kInit) {
        if (!wr(r[0], r[1])) return false;
    }
    return setGainDb(gainDb_);
}

bool Es8311Audio::setGainDb(float db) {
    if (db < 0 || db > maxGainDb()) return false;
    // ADC digital volume: 0xBF = 0 dB, 0.5 dB per step, 0xFF = +32 dB.
    uint8_t v = (uint8_t)(0xBF + lroundf(db * 2));
    if (!wr(0x17, v)) return false;
    gainDb_ = db;
    return true;
}

bool Es8311Audio::begin(uint32_t rate) {
    if (running_) end();
    if (!codecOk_) codecOk_ = initCodec();
    if (!codecOk_) return false;

    i2s_config_t cfg = {};
    cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX | I2S_MODE_RX);
    cfg.sample_rate = rate;
    cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
    cfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
    cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
    cfg.dma_buf_count = kDmaBufCount;
    cfg.dma_buf_len = kDmaBufLen;
    cfg.tx_desc_auto_clear = true;          // silence when no tone is being written
    cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;
    cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
    if (i2s_driver_install(port_, &cfg, 8, &events_) != ESP_OK) return false;

    i2s_pin_config_t pins = {};
    pins.mck_io_num = pins_.mclk;
    pins.bck_io_num = pins_.bclk;
    pins.ws_io_num = pins_.ws;
    pins.data_out_num = pins_.dout;
    pins.data_in_num = pins_.din;
    if (i2s_set_pin(port_, &pins) != ESP_OK) {
        i2s_driver_uninstall(port_);
        return false;
    }
    i2s_zero_dma_buffer(port_);
    rate_ = rate;
    running_ = true;
    return true;
}

void Es8311Audio::end() {
    if (!running_) return;
    i2s_driver_uninstall(port_);
    events_ = nullptr;
    running_ = false;
}

size_t Es8311Audio::read(int16_t* buf, size_t maxSamples, uint32_t timeoutMs) {
    if (!running_) return 0;
    i2s_event_t ev;
    while (events_ && xQueueReceive(events_, &ev, 0) == pdTRUE) {
        if (ev.type == I2S_EVENT_RX_Q_OVF) dropped_ += kDmaBufLen;
    }
    size_t got = 0;
    while (got < maxSamples) {
        size_t want = maxSamples - got;
        if (want > kDmaBufLen) want = kDmaBufLen;
        size_t bytes = 0;
        i2s_read(port_, frames_, want * 2 * sizeof(int16_t), &bytes, pdMS_TO_TICKS(timeoutMs));
        size_t n = bytes / (2 * sizeof(int16_t));
        for (size_t i = 0; i < n; ++i) buf[got + i] = frames_[2 * i + slot_];
        got += n;
        if (n < want) break;
    }
    return got;
}

bool Es8311Audio::tone(uint32_t hz, uint32_t ms, float amplitude) {
    if (!running_ || hz == 0 || hz >= rate_ / 2) return false;
    if (amplitude > 1) amplitude = 1;
    constexpr size_t kChunk = 256;
    int16_t out[2 * kChunk];
    const size_t total = (uint64_t)rate_ * ms / 1000;
    const float step = 2.0f * (float)M_PI * hz / rate_;
    const float amp = amplitude * 32767.0f;
    const size_t ramp = rate_ / 200;   // 5 ms fade in/out against clicks
    if (amp_) amp_(ampCtx_, true);
    float phase = 0;
    for (size_t done = 0; done < total;) {
        size_t n = total - done < kChunk ? total - done : kChunk;
        for (size_t i = 0; i < n; ++i) {
            size_t k = done + i;
            float env = 1.0f;
            if (k < ramp) env = (float)k / ramp;
            else if (total - k < ramp) env = (float)(total - k) / ramp;
            int16_t v = (int16_t)(sinf(phase) * amp * env);
            out[2 * i] = out[2 * i + 1] = v;
            phase += step;
            if (phase > 2.0f * (float)M_PI) phase -= 2.0f * (float)M_PI;
        }
        size_t written = 0;
        i2s_write(port_, out, n * 2 * sizeof(int16_t), &written, pdMS_TO_TICKS(1000));
        done += n;
    }
    // Let the DMA drain before switching the amplifier off.
    delay((kDmaBufCount * kDmaBufLen * 1000) / rate_ + 10);
    if (amp_) amp_(ampCtx_, false);
    return true;
}
