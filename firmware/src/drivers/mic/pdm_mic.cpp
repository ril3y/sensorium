#include "pdm_mic.h"


bool PdmMic::begin(uint32_t sampleRateHz) {
    if (running_) end();

    i2s_config_t cfg = {};
    cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_PDM);
    cfg.sample_rate = sampleRateHz;
    cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
    cfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;   // stereo; read() keeps one slot
    cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
    cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
    cfg.dma_buf_count = kDmaBufCount;
    cfg.dma_buf_len = kDmaBufLen;

    i2s_pin_config_t pins = {};
    pins.mck_io_num = I2S_PIN_NO_CHANGE;
    pins.bck_io_num = I2S_PIN_NO_CHANGE;
    pins.ws_io_num = clk_;            // PDM clock is driven on the WS pin
    pins.data_out_num = I2S_PIN_NO_CHANGE;
    pins.data_in_num = data_;

    if (i2s_driver_install(port_, &cfg, 8, &events_) != ESP_OK) return false;
    if (i2s_set_pin(port_, &pins) != ESP_OK) { i2s_driver_uninstall(port_); return false; }
    i2s_zero_dma_buffer(port_);
    rate_ = sampleRateHz;
    running_ = true;
    return true;
}

void PdmMic::end() {
    if (!running_) return;
    i2s_driver_uninstall(port_);
    events_ = nullptr;
    running_ = false;
}

size_t PdmMic::read(int16_t* buf, size_t maxSamples, uint32_t timeoutMs) {
    if (!running_) return 0;
    // The driver posts RX_Q_OVF when a DMA buffer was overwritten before we read it.
    i2s_event_t ev;
    while (events_ && xQueueReceive(events_, &ev, 0) == pdTRUE) {
        if (ev.type == I2S_EVENT_RX_Q_OVF) dropped_ += kDmaBufLen;
    }
    // Read whole stereo frames and keep the first slot of each.
    size_t got = 0;
    while (got < maxSamples) {
        size_t want = maxSamples - got;
        if (want > kDmaBufLen) want = kDmaBufLen;
        size_t bytes = 0;
        i2s_read(port_, frames_, want * 2 * sizeof(int16_t), &bytes, pdMS_TO_TICKS(timeoutMs));
        size_t n = bytes / (2 * sizeof(int16_t));
        for (size_t i = 0; i < n; ++i) buf[got + i] = frames_[2 * i];
        got += n;
        if (n < want) break;   // timeout
    }
    return got;
}
