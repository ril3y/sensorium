#pragma once
// Continuous audio acquisition: a task pinned to the acquisition core pulls PCM from a
// Mic into a SampleRing. Captures, streaming and DSP read from the ring by sample index.

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "core/sample_ring.h"

class Mic;

class AudioAcquisition {
public:
    bool begin(Mic& mic, uint32_t rateHz, size_t ringSamples, int core);
    // Stops the task, restarts the mic at the new rate and clears the ring.
    bool setRate(uint32_t rateHz);

    uint32_t rateHz() const { return rate_; }
    const SampleRing& ring() const { return ring_; }
    uint64_t head() const { return ring_.head(); }
    uint32_t dropped() const;
    bool running() const { return running_; }
    // True once begin() fully succeeded (ring allocated, mic started, task running at least
    // once). Without it nothing may use the mic.
    bool ready() const { return ready_; }
    // Bumped whenever sample indices restart from 0 (rate change), so an old index (e.g. a
    // marker) is never matched against a new recording.
    uint32_t generation() const { return gen_; }

private:
    static void taskEntry(void* self);
    void run();
    bool startTask();
    void stopTask();

    Mic* mic_ = nullptr;
    SampleRing ring_;
    TaskHandle_t task_ = nullptr;
    volatile bool stopReq_ = false;
    bool ready_ = false;
    volatile uint32_t gen_ = 0;
    volatile bool running_ = false;
    uint32_t rate_ = 0;
    int core_ = 1;
};
