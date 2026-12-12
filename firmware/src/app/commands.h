#pragma once
// The device command set (docs/project-plan.md section 7.1), transport-independent.

#include "proto/session.h"
#include "capture/capture_engine.h"
#include "dsp/stream_analyzer.h"

class Board;
class AudioAcquisition;
class UiOutput;
class ImuLease;

class CommandHandler : public RequestHandler {
public:
    CommandHandler(Board& b, AudioAcquisition& acq, CaptureEngine& cap)
        : board_(b), acq_(acq), cap_(cap) {}
    void handle(Session& s, JsonDocument& req, JsonDocument& resp) override;
    // Optional on-device UI (text banner, views). Set before the protocol task starts.
    void setUi(UiOutput* ui) { ui_ = ui; }
    // Shared with the UI's vibration view: IMU captures take it so the two never stream at once.
    void setImuLease(ImuLease* l) { imuLease_ = l; }
    // Links the device listens on, reported by hello (address = e.g. the BLE name).
    void setGovernor(class CpuGovernor* g) { gov_ = g; }
    void addLink(const char* name, const char* address) {
        if (linkCount_ < kMaxLinks) links_[linkCount_++] = {name, address};
    }
    // Watches: device-side triggers (app/watches.cpp). Call from the protocol task between
    // requests; returns true and fills ev with the next event to send (cleared first). A
    // watch with a capture runs it here, so this can block for the capture's duration.
    bool pollWatches(JsonDocument& ev);

private:
    void hello(JsonDocument& resp);
    void status(Session& s, JsonDocument& resp);
    void configure(JsonDocument& req, JsonDocument& resp);
    void capture(JsonDocument& req, JsonDocument& resp);
    void analyze(JsonDocument& req, JsonDocument& resp);
    void fetch(Session& s, JsonDocument& req, JsonDocument& resp);
    void screenshot(Session& s, JsonDocument& resp);
    uint32_t shotId_ = 0;
    void mark(JsonDocument& req, JsonDocument& resp);
    void output(JsonDocument& req, JsonDocument& resp);
    void read(JsonDocument& req, JsonDocument& resp);
    void power(JsonDocument& req, JsonDocument& resp);
    void readMicLevel(JsonObject out, uint32_t windowMs);
    void readChip(JsonObject out);
    // The mic, only if its acquisition is running (ring allocated): else treat it as absent.
    class Mic* usableMic() const;
    class CpuGovernor* gov_ = nullptr;
    bool micLevelDb(uint32_t windowMs, float& rmsDb, float& peakDb);

    // ---- watches (app/watches.cpp) ----
    void watch(JsonDocument& req, JsonDocument& resp);
    void watchesCaps(JsonObject out);
    static constexpr int kMaxWatches = 4;
    static constexpr size_t kWatchCapJson = 320;
    enum WatchSensor : uint8_t { kWMic, kWImu };
    enum WatchMetric : uint8_t { kLevelDb, kPeakDb, kMotionG, kAccelG, kTiltDeg, kRotationDps };
    struct Watch {
        bool used = false, enabled = false, above = true, repeat = true, armed = true;
        bool showAlert = true;
        uint8_t id = 0, sensor = kWMic, metric = kLevelDb;
        uint32_t capMs = 0;   // triggered capture length incl. pretrigger (0 = none)
        char name[16] = {};
        float threshold = 0, hysteresis = 0;
        uint32_t windowMs = 100, forMs = 0, holdoffMs = 2000, beepHz = 0;
        char capJson[kWatchCapJson] = {};   // capture request to run on trigger ("" = none)
        // state
        uint32_t condSinceMs = 0, lastEvalMs = 0, lastFireMs = 0, count = 0;
        bool condActive = false, evaluated = false;
        float value = NAN, lastFireValue = NAN;
        float ref[3] = {0, 0, 0};   // tilt: gravity direction when armed (unit vector)
        bool haveRef = false;
    };
    void describeWatch(const Watch& w, JsonObject o, uint32_t now) const;
    bool evalWatch(Watch& w, uint32_t now, float& value);
    void sampleImu(uint32_t now);
    Watch watches_[kMaxWatches];
    uint8_t nextWatchId_ = 1;
    uint32_t nextEvalMs_ = 0, nextImuMs_ = 0;
    // Fired triggers waiting to be sent (and their captures run), oldest first.
    struct Fired {
        uint8_t slot, id;
        uint32_t count, uptimeMs;
        float value;
        uint64_t anchor;      // audio sample index at the trigger (pretrigger counts from it)
        bool eventSent;       // trigger event out; the capture (if any) is next
    };
    static constexpr int kFiredQ = 8;
    Fired fired_[kFiredQ];
    int firedHead_ = 0, firedCount_ = 0;
    uint32_t firedDropped_ = 0;
    uint64_t captureAnchor_ = UINT64_MAX;   // set while a triggered capture runs
    uint32_t lastImuOkMs_ = 0;
    void resetImuHistory() { imuHistFill_ = 0; imuBaseInit_ = false; }
    // IMU history for watch metrics, sampled at 100 Hz by register reads.
    struct ImuPoint { float dev, mag, rot, u[3]; };   // u: unit gravity direction
    static constexpr size_t kImuHist = 256;   // 2.56 s
    ImuPoint imuHist_[kImuHist];
    size_t imuHistPos_ = 0, imuHistFill_ = 0;
    float imuBase_[3] = {0, 0, 0};
    bool imuBaseInit_ = false;
    void readPower(JsonObject out);

    struct AnalysisReq {
        bool stats, spectrum, peaks, bands;
        size_t fftSize;
        bool needsSpectrum() const { return spectrum || peaks || bands; }
    };
    bool parseAnalysis(JsonDocument& req, JsonDocument& resp, AnalysisReq& a, size_t defaultFft = 1024);
    // Writes the requested outputs from analysis_ (the last capture's streamed analysis).
    void emitOutputs(JsonDocument& req, JsonDocument& resp, const AnalysisReq& a);

    // Feeds capture samples into analysis_ as they stream out of the ring.
    struct AnalyzerSink : SampleSink {
        dsp::StreamAnalyzer* a = nullptr;
        void push(const int16_t* x, size_t n) override { a->push(x, n); }
    };
    void describeCapture(JsonObject out);

    // IMU (vibration) capture.
    void captureImu(JsonDocument& req, JsonDocument& resp);
    void analyzeImu(JsonDocument& req, JsonDocument& resp);
    void emitImuOutputs(JsonDocument& req, JsonDocument& resp, const AnalysisReq& a);
    bool beginImuAnalysis(size_t fftSize, bool spectrum, bool accel, bool gyro);
    static size_t imuDefaultFft(size_t frames);
    bool an0HasSpectrum() const { return imuAnCount_ && imuAn_[0].hasSpectrum(); }
    struct ImuSink : FrameSink {
        dsp::StreamAnalyzer* an = nullptr;
        bool accel = true, gyro = false;
        void push(const int16_t* frames, size_t n, uint8_t channels) override;
    };
    static constexpr size_t kImuMaxAn = 7;   // x, y, z, mag, gx, gy, gz
    dsp::StreamAnalyzer imuAn_[kImuMaxAn];
    size_t imuAnCount_ = 0;
    bool imuAccel_ = true, imuGyro_ = false;
    uint32_t imuInfoId_ = 0;

    Board& board_;
    AudioAcquisition& acq_;
    CaptureEngine& cap_;
    UiOutput* ui_ = nullptr;
    ImuLease* imuLease_ = nullptr;
    dsp::StreamAnalyzer analysis_;   // result of the last capture (or analyze over raw)
    static constexpr size_t kMaxLinks = 4;
    struct LinkInfo { const char* name; const char* address; } links_[kMaxLinks] = {};
    size_t linkCount_ = 0;
};
