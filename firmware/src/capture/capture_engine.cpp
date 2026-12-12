#include "capture_engine.h"
#include <Arduino.h>
#include <string.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include "acq/audio_acquisition.h"
#include "core/mem.h"

bool CaptureEngine::begin(AudioAcquisition& acq, size_t maxBytes, size_t reserveBytes) {
    acq_ = &acq;
    constexpr size_t kMinBytes = 8 * 1024;
    if (hasPsram()) {
        // PSRAM holds the raw buffer, so the internal heap (stacks, JSON, BLE) is untouched.
        constexpr size_t kPsramSpare = 256 * 1024;   // PSRAM left for other large buffers
        size_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);
        size_t bytes = largest > kPsramSpare ? largest - kPsramSpare : 0;
        if (bytes > maxBytes) bytes = maxBytes;
        bytes &= ~(size_t)1023;
        buf_ = bytes >= kMinBytes ? (int16_t*)heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM) : nullptr;
        capSamples_ = buf_ ? bytes / sizeof(int16_t) : 0;
        return true;
    }
    size_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
    size_t bytes = largest > reserveBytes ? largest - reserveBytes : 0;
    if (bytes > maxBytes) bytes = maxBytes;
    bytes &= ~(size_t)1023;
    // Also require reserveBytes of heap to remain free afterwards.
    for (; bytes >= kMinBytes; bytes -= 4096) {
        buf_ = (int16_t*)malloc(bytes);
        if (!buf_) continue;
        if (heap_caps_get_free_size(MALLOC_CAP_8BIT) >= reserveBytes) break;
        free(buf_);
        buf_ = nullptr;
    }
    capSamples_ = buf_ ? bytes / sizeof(int16_t) : 0;
    return true;
}

uint32_t CaptureEngine::maxPretriggerMs() const {
    uint32_t r = acq_->rateHz();
    return r ? (uint32_t)((uint64_t)acq_->ring().usableHistory() * 1000 / r) / 2 : 0;
}

const char* CaptureEngine::capture(uint32_t durationMs, uint32_t pretriggerMs, SampleSink* sink,
                                   uint64_t anchor) {
    busy_ = true;
    const char* err = captureImpl(durationMs, pretriggerMs, sink, anchor);
    busy_ = false;
    return err;
}

const char* CaptureEngine::captureImpl(uint32_t durationMs, uint32_t pretriggerMs, SampleSink* sink,
                                       uint64_t anchor) {
    if (!acq_) return "capture engine not started";
    const uint32_t rate = acq_->rateHz();
    const SampleRing& ring = acq_->ring();
    if (durationMs > kMaxDurationMs) return "duration too long (max 60000 ms)";
    if (pretriggerMs > maxPretriggerMs()) return "pretrigger too long";
    size_t pre = (uint64_t)pretriggerMs * rate / 1000;
    size_t n = (uint64_t)durationMs * rate / 1000 + pre;
    if (n == 0) return "duration must be > 0";

    info_.valid = false;
    uint32_t drops0 = acq_->dropped();
    uint64_t head = acq_->head();
    if (anchor < head) head = anchor;
    if (pre > head) pre = head;  // not enough history yet (just booted / rate change)
    n = (uint64_t)durationMs * rate / 1000 + pre;
    uint64_t start = head - pre;
    int64_t t0 = ring.timeOf(start, rate);

    size_t copied = 0;
    uint32_t deadline = millis() + durationMs + 1000;
    while (copied < n) {
        uint64_t have = acq_->head() - (start + copied);
        if (have == 0) {
            if ((int32_t)(millis() - deadline) > 0) return "timeout waiting for samples";
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
        size_t chunk = n - copied;
        if (chunk > have) chunk = have;
        // While the raw buffer has room, read straight into it; afterwards via stage_.
        int16_t* dst;
        if (copied < capSamples_) {
            dst = buf_ + copied;
            if (chunk > capSamples_ - copied) chunk = capSamples_ - copied;
            if (chunk > 2048) chunk = 2048;
        } else {
            dst = stage_;
            if (chunk > kStage) chunk = kStage;
        }
        if (!ring.read(start + copied, dst, chunk)) return "ring overrun during capture";
        if (sink) sink->push(dst, chunk);
        copied += chunk;
    }

    info_.id = nextId_++;
    info_.sensor = "mic";
    info_.channels = 1;
    info_.fromRing = true;
    info_.lsbPerUnit[0] = info_.lsbPerUnit[1] = 0;
    info_.startIdx = start;
    info_.gen = acq_->generation();
    info_.samples = n;
    info_.rawSamples = n < capSamples_ ? n : capSamples_;
    info_.pretriggerSamples = pre;
    info_.rateHz = rate;
    info_.t0Us = t0;
    info_.dropped = acq_->dropped() - drops0;
    info_.valid = true;
    return nullptr;
}

const char* CaptureEngine::captureFrames(FrameSource& src, const char* sensor, uint32_t durationMs,
                                         FrameSink* sink) {
    busy_ = true;
    const char* err = nullptr;
    const uint32_t rate = src.rateHz();
    const uint8_t ch = src.channels();
    const size_t n = (uint64_t)durationMs * rate / 1000;
    const size_t capFrames = capSamples_ / ch;
    const size_t stageFrames = kStage / ch;
    info_.valid = false;

    if (durationMs > kMaxDurationMs) err = "duration too long (max 60000 ms)";
    else if (n == 0) err = "duration too short for this rate";
    else if (!src.start()) err = "sensor failed to start streaming";
    else {
        int64_t t0 = esp_timer_get_time();
        size_t copied = 0;
        uint32_t lastData = millis();
        while (copied < n) {
            int16_t* dst;
            size_t room;
            if (copied < capFrames) { dst = buf_ + copied * ch; room = capFrames - copied; }
            else { dst = stage_; room = stageFrames; }
            if (room > n - copied) room = n - copied;
            if (room > stageFrames) room = stageFrames;   // keep each block bounded
            int got = src.read(dst, room);
            if (got < 0) { err = "sensor read failed"; break; }
            if (got == 0) {
                if (millis() - lastData > 500) { err = "sensor stopped producing data"; break; }
                vTaskDelay(pdMS_TO_TICKS(4));
                continue;
            }
            lastData = millis();
            if (sink) sink->push(dst, got, ch);
            copied += got;
        }
        src.stop();
        if (!err) {
            info_.id = nextId_++;
            info_.sensor = sensor;
            info_.channels = ch;
            info_.fromRing = false;
            info_.startIdx = 0;
            info_.samples = n;
            info_.rawSamples = n < capFrames ? n : capFrames;
            info_.pretriggerSamples = 0;
            info_.rateHz = rate;
            info_.t0Us = t0;
            info_.dropped = src.overflows();
            info_.valid = true;
        }
    }
    busy_ = false;
    return err;
}

uint64_t CaptureEngine::mark(const char* label) {
    Marker& m = markers_[markerNext_];
    m.idx = acq_ ? acq_->head() : 0;
    m.gen = acq_ ? acq_->generation() : 0;
    m.tUs = esp_timer_get_time();
    strlcpy(m.label, label ? label : "", sizeof m.label);
    markerNext_ = (markerNext_ + 1) % kMaxMarkers;
    if (markerCount_ < kMaxMarkers) ++markerCount_;
    return m.idx;
}
