#include "audio_acquisition.h"
#include <Arduino.h>
#include <esp_timer.h>
#include "drivers/mic/mic.h"

bool AudioAcquisition::begin(Mic& mic, uint32_t rateHz, size_t ringSamples, int core) {
    mic_ = &mic;
    core_ = core;
    if (!ring_.begin(ringSamples)) return false;
    if (!mic_->begin(rateHz)) return false;
    rate_ = rateHz;
    ready_ = startTask();
    return ready_;
}

bool AudioAcquisition::setRate(uint32_t rateHz) {
    if (!ready_) return false;     // never set up (no ring): nothing to restart
    stopTask();
    bool ok = mic_->begin(rateHz);
    if (ok) rate_ = rateHz;
    else mic_->begin(rate_);       // fall back to the previous rate
    ring_.reset();
    gen_ = gen_ + 1;
    // Without its task the mic is stopped: report failure even if the rate itself was fine.
    if (!startTask()) return false;
    return ok;
}

uint32_t AudioAcquisition::dropped() const { return mic_ ? mic_->droppedSamples() : 0; }

bool AudioAcquisition::startTask() {
    stopReq_ = false;
    running_ = true;
    if (xTaskCreatePinnedToCore(taskEntry, "acq_audio", 4096, this, configMAX_PRIORITIES - 2,
                                &task_, core_) != pdPASS) {
        running_ = false;
        return false;
    }
    return true;
}

void AudioAcquisition::stopTask() {
    if (!running_) return;
    stopReq_ = true;
    while (running_) vTaskDelay(pdMS_TO_TICKS(2));
    task_ = nullptr;
}

void AudioAcquisition::taskEntry(void* self) {
    static_cast<AudioAcquisition*>(self)->run();
}

void AudioAcquisition::run() {
    static int16_t block[256];
    while (!stopReq_) {
        size_t n = mic_->read(block, 256, 50);
        if (n) ring_.write(block, n, esp_timer_get_time());
    }
    running_ = false;
    vTaskDelete(nullptr);
}
