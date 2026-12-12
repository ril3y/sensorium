// Watches: device-side triggers. A host arms a rule ("mic level above -30 dBFS for 200 ms",
// "motion above 0.05 g", "tilt above 45 deg", "accel below 0.3 g" = free fall, "level below
// -60 dBFS for 5 s" = machine stopped) and the device checks it continuously from the
// protocol task, with or without a host attached. When a rule fires the device sends a
// "trigger" event, can show a banner and beep, and can run a capture whose analysis comes
// back as a "trigger_capture" event (mic captures include audio from before the trigger).
// Each watch keeps its trigger count, last trigger and live value, so a host that connects
// later can see what happened (watch action=list).
//
// Rules live in RAM: they are lost on restart or power-off.

#include "commands.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "hal/board.h"
#include "acq/audio_acquisition.h"
#include "drivers/imu/imu.h"
#include "proto/frame.h"
#include "ui_output.h"

namespace {

constexpr uint32_t kEvalMs = 20;     // rules are checked at 50 Hz
constexpr uint32_t kImuSampleMs = 10;
constexpr uint32_t kMaxGapMs = 200;
constexpr uint32_t kMaxTriggeredCaptureMs = 3000;  // incl. pretrigger: requests wait meanwhile, and
                                                   // the host's request timeout is 5 s  // a longer pause in checking (e.g. a capture) breaks continuity

inline float r1(float v) { return roundf(v * 10.0f) / 10.0f; }
inline float r3(float v) { return roundf(v * 1000.0f) / 1000.0f; }

void error(JsonDocument& resp, const char* msg) {
    resp["ok"] = false;
    resp["error"] = msg;
}

struct MetricInfo {
    const char* name;
    uint8_t sensor;          // CommandHandler::WatchSensor
    const char* unit;
    float defHysteresis;
    uint32_t defWindowMs;
};
// Order matches CommandHandler::WatchMetric.
const MetricInfo kMetrics[] = {
    {"level_db", 0, "dbfs", 3.0f, 100},     // mic RMS over the window
    {"peak_db", 0, "dbfs", 3.0f, 50},       // mic peak over the window
    {"motion_g", 1, "g", 0.0f, 200},        // max |accel - slow baseline| (gravity removed)
    {"accel_g", 1, "g", 0.05f, 100},        // |accel| incl. gravity: max (above) / min (below)
    {"tilt_deg", 1, "deg", 5.0f, 200},      // angle from the orientation when armed (window mean)
    {"rotation_dps", 1, "dps", 0.0f, 200},  // max |gyro|
};
constexpr int kMetricCount = sizeof kMetrics / sizeof *kMetrics;

int metricByName(const char* n) {
    for (int i = 0; i < kMetricCount; ++i)
        if (!strcmp(n, kMetrics[i].name)) return i;
    return -1;
}

}  // namespace

void CommandHandler::watchesCaps(JsonObject o) {
    o["max"] = kMaxWatches;
    JsonObject m = o["metrics"].to<JsonObject>();
    for (int i = 0; i < kMetricCount; ++i) {
        const MetricInfo& mi = kMetrics[i];
        bool have = mi.sensor == kWMic ? board_.mic() != nullptr : board_.imu() != nullptr;
        if (!have) continue;
        JsonObject e = m[mi.name].to<JsonObject>();
        e["sensor"] = mi.sensor == kWMic ? "mic" : "imu";
        e["unit"] = mi.unit;
    }
    JsonArray win = o["window_ms_range"].to<JsonArray>();
    win.add(10);
    win.add(2500);
}

void CommandHandler::describeWatch(const Watch& w, JsonObject o, uint32_t now) const {
    const MetricInfo& mi = kMetrics[w.metric];
    o["id"] = w.id;
    if (w.name[0]) o["name"] = w.name;
    o["sensor"] = w.sensor == kWMic ? "mic" : "imu";
    o["metric"] = mi.name;
    o["unit"] = mi.unit;
    o["direction"] = w.above ? "above" : "below";
    o["threshold"] = r3(w.threshold);
    o["hysteresis"] = r3(w.hysteresis);
    o["window_ms"] = w.windowMs;
    o["for_ms"] = w.forMs;
    o["holdoff_ms"] = w.holdoffMs;
    o["repeat"] = w.repeat;
    o["enabled"] = w.enabled;
    o["armed"] = w.armed;
    if (!isnan(w.value)) o["value"] = r3(w.value);
    o["count"] = w.count;
    if (w.count) {
        o["last_trigger_ms_ago"] = now - w.lastFireMs;
        o["last_trigger_value"] = r3(w.lastFireValue);
    }
    if (w.capJson[0]) {
        JsonDocument cap;
        if (!deserializeJson(cap, w.capJson)) o["capture"] = cap.as<JsonObject>();
    }
    if (w.showAlert || w.beepHz) {
        JsonObject a = o["alert"].to<JsonObject>();
        a["show"] = w.showAlert;
        if (w.beepHz) a["beep_hz"] = w.beepHz;
    }
}

void CommandHandler::watch(JsonDocument& req, JsonDocument& resp) {
    const char* action = req["action"] | "list";
    const uint32_t now = millis();

    if (!strcmp(action, "list")) {
        JsonArray arr = resp["watches"].to<JsonArray>();
        for (const Watch& w : watches_)
            if (w.used) describeWatch(w, arr.add<JsonObject>(), now);
        return;
    }
    if (!strcmp(action, "clear")) {
        for (Watch& w : watches_) w = Watch();
        firedCount_ = 0;
        resetImuHistory();
        resp["cleared"] = true;
        return;
    }
    if (!strcmp(action, "remove")) {
        int id = req["id"] | -1;
        for (int i = 0; i < kMaxWatches; ++i) {
            if (watches_[i].used && watches_[i].id == id) {
                watches_[i] = Watch();   // queued triggers of this slot are dropped (id check)
                resp["removed"] = id;
                return;
            }
        }
        return error(resp, "no watch with that id");
    }
    if (!strcmp(action, "rebase")) {   // tilt watches: take the current orientation as the reference
        for (Watch& w : watches_) w.haveRef = false;
        resp["rebased"] = true;
        return;
    }
    if (strcmp(action, "add")) return error(resp, "action must be add, remove, list, clear or rebase");

    // ---- add: validate everything, then install ----
    const char* metricName = req["metric"] | "";
    int mi = metricByName(metricName);
    if (mi < 0) return error(resp, "unknown metric (see hello watch.metrics)");
    const MetricInfo& info = kMetrics[mi];
    if (info.sensor == kWMic && !board_.mic()) return error(resp, "no mic");
    if (info.sensor == kWImu && !board_.imu()) return error(resp, "no imu");
    if (req["threshold"].isNull()) return error(resp, "threshold is required");
    const char* dir = req["direction"] | "above";
    if (strcmp(dir, "above") && strcmp(dir, "below")) return error(resp, "direction must be above or below");
    uint32_t windowMs = req["window_ms"] | info.defWindowMs;
    if (windowMs < 10 || windowMs > 2500) return error(resp, "window_ms must be 10-2500");
    if (info.sensor == kWMic && acq_.rateHz() &&
        (uint64_t)windowMs * acq_.rateHz() / 1000 > acq_.ring().usableHistory())
        return error(resp, "window_ms longer than the audio history on this board");
    uint32_t forMs = req["for_ms"] | 0;
    if (forMs > 600000) return error(resp, "for_ms must be 0-600000");
    uint32_t holdoffMs = req["holdoff_ms"] | 2000;
    if (holdoffMs > 3600000) return error(resp, "holdoff_ms must be 0-3600000");
    const char* name = req["name"] | "";
    if (strlen(name) > 15) return error(resp, "name too long (max 15)");
    float thr = req["threshold"];
    float hyst = req["hysteresis"].isNull()
                     ? (info.defHysteresis > 0 ? info.defHysteresis : fabsf(thr) * 0.2f)
                     : req["hysteresis"].as<float>();
    if (hyst < 0) return error(resp, "hysteresis must be >= 0");

    char capJson[kWatchCapJson] = {};
    uint32_t capMs = 0;
    JsonVariant cap = req["capture"];
    if (!cap.isNull()) {
        if (!cap.is<JsonObject>()) return error(resp, "capture must be an object (capture parameters)");
        JsonDocument c;
        c.set(cap);
        if (c["sensor"].isNull()) c["sensor"] = info.sensor == kWMic ? "mic" : "imu";
        const char* cs = c["sensor"] | "";
        if (!strcmp(cs, "mic") && !board_.mic()) return error(resp, "capture: no mic");
        if (!strcmp(cs, "imu") && !board_.imu()) return error(resp, "capture: no imu");
        if (strcmp(cs, "mic") && strcmp(cs, "imu")) return error(resp, "capture.sensor must be mic or imu");
        uint32_t d = c["duration_ms"] | 1000;
        uint32_t pre = c["pretrigger_ms"] | 0;
        if (d == 0) return error(resp, "capture.duration_ms must be > 0");
        if (d + pre > kMaxTriggeredCaptureMs)
            return error(resp, "a triggered capture is limited to 3000 ms incl. pretrigger (requests wait meanwhile)");
        if (!strcmp(cs, "imu")) {
            if (!board_.imu()->streamRates()) return error(resp, "capture: this imu can't stream");
            if (pre) return error(resp, "capture: imu captures have no pretrigger");
        } else if (pre > cap_.maxPretriggerMs()) {
            return error(resp, "capture.pretrigger_ms longer than the audio history");
        }
        capMs = d + pre;
        if (c["outputs"].isNull()) {
            JsonArray o = c["outputs"].to<JsonArray>();
            o.add("stats");
            o.add("peaks");
        }
        c.remove("cmd");
        if (measureJson(c) >= kWatchCapJson) return error(resp, "capture parameters too long");
        serializeJson(c, capJson, sizeof capJson);
    }
    uint32_t beepHz = req["alert"]["beep_hz"] | 0;
    if (beepHz && !board_.hasBuzzer()) return error(resp, "alert.beep_hz: no buzzer");
    bool show = req["alert"]["show"] | true;

    int slot = -1;
    for (int i = 0; i < kMaxWatches; ++i)
        if (!watches_[i].used) { slot = i; break; }
    if (slot < 0) return error(resp, "all watch slots in use (remove one first)");

    if (info.sensor == kWImu) {   // fresh history: nothing from before this watch was armed
        bool otherImu = false;
        for (const Watch& o : watches_) otherImu |= o.used && o.enabled && o.sensor == kWImu;
        if (!otherImu) resetImuHistory();
    }
    Watch& w = watches_[slot];
    w = Watch();
    w.used = w.enabled = w.armed = true;
    for (;;) {   // next id that no live watch uses (ids are 1-255)
        uint8_t id = nextWatchId_++;
        if (nextWatchId_ == 0) nextWatchId_ = 1;
        bool taken = id == 0;
        for (const Watch& o : watches_) taken |= o.used && o.id == id;
        if (!taken) { w.id = id; break; }
    }
    w.sensor = info.sensor;
    w.metric = (uint8_t)mi;
    strlcpy(w.name, name, sizeof w.name);
    w.above = !strcmp(dir, "above");
    w.threshold = thr;
    w.hysteresis = hyst;
    w.windowMs = windowMs;
    w.forMs = forMs;
    w.holdoffMs = holdoffMs;
    w.repeat = req["repeat"] | true;
    w.showAlert = show;
    w.beepHz = beepHz;
    memcpy(w.capJson, capJson, sizeof capJson);
    w.capMs = capMs;
    describeWatch(w, resp["watch"].to<JsonObject>(), now);
}

// ---- evaluation --------------------------------------------------------------------------

void CommandHandler::sampleImu(uint32_t now) {
    if ((int32_t)(now - nextImuMs_) < 0) return;
    if (now - nextImuMs_ > kMaxGapMs) {   // sampling paused: old history and baseline are stale
        imuHistFill_ = 0;
        imuBaseInit_ = false;
    }
    nextImuMs_ = now + kImuSampleMs;
    Imu* imu = board_.imu();
    ImuSample s;
    if (!imu || !imu->read(s)) return;
    lastImuOkMs_ = now;
    const float a[3] = {s.ax, s.ay, s.az};
    if (!imuBaseInit_) {
        for (int i = 0; i < 3; ++i) imuBase_[i] = a[i];
        imuBaseInit_ = true;
    }
    // Slow baseline (~1 s) follows gravity and orientation; motion is what departs from it.
    float dev2 = 0;
    for (int i = 0; i < 3; ++i) {
        float d = a[i] - imuBase_[i];
        dev2 += d * d;
        imuBase_[i] += 0.01f * d;
    }
    float mag = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    ImuPoint& p = imuHist_[imuHistPos_];
    p.dev = sqrtf(dev2);
    p.mag = mag;
    for (int i = 0; i < 3; ++i) p.u[i] = mag > 0.05f ? a[i] / mag : 0;
    p.rot = sqrtf(s.gx * s.gx + s.gy * s.gy + s.gz * s.gz);
    imuHistPos_ = (imuHistPos_ + 1) % kImuHist;
    if (imuHistFill_ < kImuHist) ++imuHistFill_;
}

bool CommandHandler::evalWatch(Watch& w, uint32_t now, float& value) {
    if (w.sensor == kWMic) {
        float rms, peak;
        if (!micLevelDb(w.windowMs, rms, peak)) return false;
        value = w.metric == kPeakDb ? peak : rms;
        return true;
    }
    if (now - lastImuOkMs_ > 5 * kImuSampleMs) return false;   // reads failing: history is stale
    size_t n = w.windowMs / kImuSampleMs;
    if (n < 1) n = 1;
    if (n > imuHistFill_) n = imuHistFill_;
    if (n == 0) return false;
    if (w.metric == kTiltDeg) {
        float u[3] = {0, 0, 0};
        for (size_t i = 0; i < n; ++i) {
            const ImuPoint& p = imuHist_[(imuHistPos_ + kImuHist - 1 - i) % kImuHist];
            for (int k = 0; k < 3; ++k) u[k] += p.u[k];
        }
        float l = sqrtf(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
        if (l < 1e-3f) return false;
        for (int k = 0; k < 3; ++k) u[k] /= l;
        if (!w.haveRef) {   // the resting orientation is taken at the first evaluation
            if (n < w.windowMs / kImuSampleMs) return false;
            memcpy(w.ref, u, sizeof u);
            w.haveRef = true;
        }
        float c = u[0] * w.ref[0] + u[1] * w.ref[1] + u[2] * w.ref[2];
        if (c > 1) c = 1;
        if (c < -1) c = -1;
        value = acosf(c) * 180.0f / (float)M_PI;
        return true;
    }
    float acc = 0, mx = -1e9f, mn = 1e9f;
    for (size_t i = 0; i < n; ++i) {
        const ImuPoint& p = imuHist_[(imuHistPos_ + kImuHist - 1 - i) % kImuHist];
        float v = w.metric == kMotionG ? p.dev : w.metric == kAccelG ? p.mag : p.rot;
        acc += v;
        if (v > mx) mx = v;
        if (v < mn) mn = v;
    }
    (void)acc;
    if (w.metric == kAccelG) value = w.above ? mx : mn;   // impact vs. free fall
    else value = mx;
    return true;
}

bool CommandHandler::pollWatches(JsonDocument& ev) {
    if (firedCount_ == 0) {
        bool any = false, anyImu = false;
        for (const Watch& w : watches_) {
            any |= w.used && w.enabled;
            anyImu |= w.used && w.enabled && w.sensor == kWImu;
        }
        if (!any) return false;
        const uint32_t now = millis();
        if (anyImu) sampleImu(now);
        if ((int32_t)(now - nextEvalMs_) < 0) return false;
        nextEvalMs_ = now + kEvalMs;

        // Evaluate every rule on this same moment; queue all that fire.
        for (int i = 0; i < kMaxWatches; ++i) {
            Watch& w = watches_[i];
            if (!w.used || !w.enabled) continue;
            // Continuity: a failed evaluation or a long gap since the last one resets for_ms.
            if (w.evaluated && now - w.lastEvalMs > kMaxGapMs) w.condActive = false;
            float v;
            if (!evalWatch(w, now, v)) {
                w.condActive = false;
                continue;
            }
            w.evaluated = true;
            w.lastEvalMs = now;
            w.value = v;
            const bool cond = w.above ? v > w.threshold : v < w.threshold;
            if (!w.armed) {   // re-arm once the value is back past the hysteresis band
                if (w.above ? v < w.threshold - w.hysteresis : v > w.threshold + w.hysteresis) w.armed = true;
                continue;
            }
            if (!cond) { w.condActive = false; continue; }
            if (!w.condActive) {
                w.condActive = true;
                w.condSinceMs = now;
            }
            if (now - w.condSinceMs < w.forMs) continue;
            if (w.count && now - w.lastFireMs < w.holdoffMs) continue;

            // ---- fire: record now, effects and events follow ----
            w.count++;
            w.lastFireMs = now;
            w.lastFireValue = v;
            w.armed = false;
            w.condActive = false;
            if (!w.repeat) w.enabled = false;
            char label[24];
            snprintf(label, sizeof label, "trigger:%s", w.name[0] ? w.name : "watch");
            const uint64_t anchor = cap_.mark(label);   // the audio sample index of this moment
            if (firedCount_ == kFiredQ) {
                ++firedDropped_;
                continue;
            }
            fired_[(firedHead_ + firedCount_++) % kFiredQ] = Fired{(uint8_t)i, w.id, w.count, now, v, anchor, false};
        }
        if (firedCount_ == 0) return false;
    }

    Fired& f = fired_[firedHead_];
    Watch& w = watches_[f.slot];
    if (!w.used || w.id != f.id) {   // removed since it fired
        firedHead_ = (firedHead_ + 1) % kFiredQ;
        --firedCount_;
        return pollWatches(ev);
    }
    const MetricInfo& mi = kMetrics[w.metric];
    auto pop = [&]() {
        firedHead_ = (firedHead_ + 1) % kFiredQ;
        --firedCount_;
    };

    if (!f.eventSent) {
        // Stage 1: the trigger event, banner and beep.
        const bool hasCap = w.capJson[0] != 0;
        if (w.showAlert && ui_) {
            char msg[64];
            snprintf(msg, sizeof msg, "ALERT %s: %s %.*f %s", w.name[0] ? w.name : mi.name, mi.name,
                     w.metric == kMotionG || w.metric == kAccelG ? 3 : 1, f.value, mi.unit);
            ui_->showText(msg, 5000, "warn");
        }
        // The beep blocks ~150 ms; a pending mic capture would also record it, so skip it there.
        if (w.beepHz && !(hasCap && w.sensor == kWMic)) board_.beep(w.beepHz, 150);
        ev.clear();
        ev["event"] = "trigger";
        ev["watch"] = w.id;
        if (w.name[0]) ev["name"] = w.name;
        ev["sensor"] = w.sensor == kWMic ? "mic" : "imu";
        ev["metric"] = mi.name;
        ev["unit"] = mi.unit;
        ev["value"] = r3(f.value);
        ev["threshold"] = r3(w.threshold);
        ev["direction"] = w.above ? "above" : "below";
        ev["count"] = f.count;
        ev["uptime_ms"] = f.uptimeMs;
        if (firedDropped_) ev["dropped_triggers"] = firedDropped_;
        ev["capture"] = hasCap;   // true: a trigger_capture event follows
        if (hasCap) {
            ev["capture_ms"] = w.capMs;
            f.eventSent = true;
        } else {
            pop();
        }
        return true;
    }

    // Stage 2: the capture, anchored at the trigger's audio sample.
    Fired done = f;
    pop();
    JsonDocument req, resp;
    if (deserializeJson(req, w.capJson)) return false;
    req["cmd"] = "capture";
    resp["ok"] = true;
    captureAnchor_ = done.anchor;
    capture(req, resp);
    captureAnchor_ = UINT64_MAX;
    ev.clear();
    ev["event"] = "trigger_capture";
    ev["watch"] = w.id;
    if (w.name[0]) ev["name"] = w.name;
    ev["trigger"] = done.count;
    if (!(resp["ok"] | false)) {
        ev["error"] = resp["error"] | "capture failed";
        return true;
    }
    resp.remove("ok");
    resp.remove("cmd");
    // Events are single frames: measure before copying. Too large (many spectrum bins) or
    // out of memory: send just the capture description; the host can analyze that capture.
    const bool fits = !resp.overflowed() && measureJson(resp) + 160 < proto::kMaxPayload;
    if (fits) ev["result"] = resp;
    if (!fits || ev.overflowed()) {
        ev.remove("result");
        ev["truncated"] = true;
        ev["capture"] = resp["capture"];
    }
    return true;
}
