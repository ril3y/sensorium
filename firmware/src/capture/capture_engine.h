#pragma once
// Captures out of the acquisition ring, with pre-trigger and event markers.
//
// A capture streams every sample, as it arrives, to a SampleSink (the on-device analysis),
// so its length is not limited by RAM. Raw samples are also kept, up to the raw buffer's
// size, for fetch: short captures keep everything, long ones keep their first part.
// Owned and called by the protocol task only (single caller, no locking).

#include <stddef.h>
#include <stdint.h>

class AudioAcquisition;

struct Marker {
    uint64_t idx;        // absolute sample index in the audio acquisition ring
    uint32_t gen;        // acquisition generation idx belongs to (indices restart on rate change)
    int64_t  tUs;        // device time (esp_timer), for captures not taken from the ring
    char label[24];
};

struct CaptureInfo {
    bool     valid = false;
    const char* sensor = "mic";      // "mic" (ring-based) or "imu" (streamed from the chip)
    uint8_t  channels = 1;           // int16 values per frame (interleaved)
    bool     fromRing = true;        // startIdx refers to the audio ring
    uint32_t gen = 0;                // acquisition generation startIdx belongs to
    float    lsbPerUnit[2] = {0, 0}; // imu: accel LSB per g, gyro LSB per dps
    uint32_t id = 0;
    uint64_t startIdx = 0;
    size_t   samples = 0;            // total frames analysed (a frame = one value per channel)
    size_t   rawSamples = 0;         // of those, frames kept in the raw buffer (from the start)
    size_t   pretriggerSamples = 0;
    uint32_t rateHz = 0;
    int64_t  t0Us = 0;               // device time of the first sample
    uint32_t dropped = 0;            // mic: samples dropped; imu: FIFO overflow events
    bool rawComplete() const { return rawSamples == samples; }
};

// Receives capture samples in order, in blocks, as they are read from the ring.
class SampleSink {
public:
    virtual ~SampleSink() = default;
    virtual void push(const int16_t* x, size_t n) = 0;
};

// A multi-channel source that is read on demand (no history, so no pretrigger).
class FrameSource {
public:
    virtual ~FrameSource() = default;
    virtual uint32_t rateHz() const = 0;
    virtual uint8_t channels() const = 0;
    virtual bool start() = 0;
    virtual int read(int16_t* dst, size_t maxFrames) = 0;   // frames, 0 = none yet, -1 = error
    virtual void stop() = 0;
    virtual uint32_t overflows() const = 0;
};

// Receives interleaved frames (channels values each) in order.
class FrameSink {
public:
    virtual ~FrameSink() = default;
    virtual void push(const int16_t* frames, size_t n, uint8_t channels) = 0;
};

class CaptureEngine {
public:
    static constexpr size_t kMaxMarkers = 32;
    static constexpr uint32_t kMaxDurationMs = 60000;

    // Allocates the raw buffer: up to maxBytes, never more than the largest free heap block
    // minus reserveBytes (kept for task stacks, JSON and analysis scratch). Call once the
    // radio stacks and UI are up. A zero-size raw buffer still allows analysis captures.
    bool begin(AudioAcquisition& acq, size_t maxBytes, size_t reserveBytes);
    size_t bufferBytes() const { return capSamples_ * sizeof(int16_t); }
    size_t maxRawSamples() const { return capSamples_; }
    uint32_t maxPretriggerMs() const;

    // Blocks for about durationMs, streaming samples to sink (may be nullptr).
    // Returns nullptr on success, else an error message.
    // anchor: ring index the capture is measured from (pretrigger counts back from it);
    // default = now. A trigger passes the index it fired at, so later delays don't shift it.
    const char* capture(uint32_t durationMs, uint32_t pretriggerMs, SampleSink* sink,
                        uint64_t anchor = UINT64_MAX);
    // Streams durationMs of frames from src (e.g. the IMU FIFO) into the raw buffer and sink.
    // info() describes the result; the caller fills lsbPerUnit.
    const char* captureFrames(FrameSource& src, const char* sensor, uint32_t durationMs, FrameSink* sink);
    size_t maxRawFrames(uint8_t channels) const { return capSamples_ / channels; }

    // True while capture() runs. Safe to read from other tasks (status display).
    bool busy() const { return busy_; }
    uint32_t lastId() const { return nextId_ - 1; }

    const CaptureInfo& info() const { return info_; }
    const int16_t* samples() const { return buf_; }   // info().rawSamples frames, interleaved
    CaptureInfo& mutableInfo() { return info_; }

    // Marks "now" in the live stream; captures report markers that fall inside them.
    uint64_t mark(const char* label);
    // Calls fn(marker, ms from capture start) for each marker inside the current capture.
    template <typename Fn>
    void forEachMarkerInCapture(Fn fn) const {
        if (!info_.valid || !info_.rateHz) return;
        uint64_t end = info_.startIdx + info_.samples;
        int64_t spanUs = (int64_t)info_.samples * 1000000 / info_.rateHz;
        for (size_t i = 0; i < markerCount_; ++i) {
            const Marker& m = markers_[i];
            if (info_.fromRing) {
                if (m.gen == info_.gen && m.idx >= info_.startIdx && m.idx < end)
                    fn(m, (m.idx - info_.startIdx) * 1000.0f / info_.rateHz);
            } else if (m.tUs >= info_.t0Us && m.tUs < info_.t0Us + spanUs) {
                fn(m, (m.tUs - info_.t0Us) / 1000.0f);
            }
        }
    }

private:
    const char* captureImpl(uint32_t durationMs, uint32_t pretriggerMs, SampleSink* sink, uint64_t anchor);

    static constexpr size_t kStage = 1024;   // block size once the raw buffer is full

    volatile bool busy_ = false;
    AudioAcquisition* acq_ = nullptr;
    int16_t* buf_ = nullptr;
    size_t capSamples_ = 0;
    int16_t stage_[kStage];
    CaptureInfo info_;
    volatile uint32_t nextId_ = 1;
    Marker markers_[kMaxMarkers];
    size_t markerCount_ = 0, markerNext_ = 0;
};
