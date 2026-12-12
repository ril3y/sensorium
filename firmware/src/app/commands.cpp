#include "commands.h"
#include "cpu_governor.h"
#include "dsp/dsp.h"

#include <esp_system.h>
#include "ui_output.h"

#include <Arduino.h>
#include <esp_timer.h>
#include <esp_heap_caps.h>
#include <string.h>

#include "version.h"
#include "hal/board.h"
#include "drivers/power/power.h"
#include "drivers/display/display.h"
#include "drivers/mic/mic.h"
#include "drivers/imu/imu.h"
#include "drivers/imu/imu_lease.h"
#include "acq/audio_acquisition.h"
#include "capture/capture_engine.h"
#include "dsp/dsp.h"
#include "proto/transport.h"
#include "selftest.h"
#include "identity.h"

namespace {

const uint32_t kMicRates[] = {8000, 11025, 16000, 22050, 32000, 44100, 48000};
const size_t   kFftSizes[] = {256, 512, 1024, 2048};   // 2048 keeps scratch ~30 KB

inline float r1(float v) { return roundf(v * 10.0f) / 10.0f; }
inline float r2(float v) { return roundf(v * 100.0f) / 100.0f; }

bool contains(JsonArrayConst a, const char* s) {
    for (JsonVariantConst v : a) if (v.is<const char*>() && strcmp(v.as<const char*>(), s) == 0) return true;
    return false;
}

void error(JsonDocument& resp, const char* msg) {
    resp["ok"] = false;
    resp["error"] = msg;
}

}  // namespace

Mic* CommandHandler::usableMic() const { return acq_.ready() ? board_.mic() : nullptr; }

void CommandHandler::handle(Session& s, JsonDocument& req, JsonDocument& resp) {
    const char* cmd = req["cmd"] | "";
    resp["ok"] = true;
    if (gov_) gov_->boost();   // every request runs at full speed
    if      (!strcmp(cmd, "hello") || !strcmp(cmd, "get_caps")) hello(resp);
    else if (!strcmp(cmd, "status"))    status(s, resp);
    else if (!strcmp(cmd, "configure")) configure(req, resp);
    else if (!strcmp(cmd, "capture"))   capture(req, resp);
    else if (!strcmp(cmd, "analyze"))   analyze(req, resp);
    else if (!strcmp(cmd, "fetch"))     fetch(s, req, resp);
    else if (!strcmp(cmd, "screenshot")) screenshot(s, resp);
    else if (!strcmp(cmd, "mark"))      mark(req, resp);
    else if (!strcmp(cmd, "output"))    output(req, resp);
    else if (!strcmp(cmd, "read"))      read(req, resp);
    else if (!strcmp(cmd, "power"))     power(req, resp);
    else if (!strcmp(cmd, "selftest"))  runSelftest(board_, resp["selftest"].to<JsonObject>());
    else if (!strcmp(cmd, "watch"))     watch(req, resp);
    else error(resp, "unknown cmd");
}

void CommandHandler::hello(JsonDocument& resp) {
    // The device describes itself completely here, so hosts need no per-board knowledge:
    // which sensors exist and what each supports, outputs, power features, links, limits.
    const BoardCaps& c = board_.caps();
    resp["proto"] = PROTO_VERSION;
    resp["fw"] = FW_VERSION;

    JsonObject dev = resp["device"].to<JsonObject>();
    dev["id"] = deviceId();
    dev["name"] = deviceLabel();
    dev["board"] = c.id;
    dev["board_name"] = c.displayName;
    dev["chip"] = CONFIG_IDF_TARGET;
    dev["psram_bytes"] = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
    dev["wake_reason"] = board_.wakeReason();

    JsonObject b = resp["board"].to<JsonObject>();   // kept for older hosts
    b["id"] = c.id;
    b["name"] = c.displayName;
    b["psram"] = c.hasPsram;
    b["imu_int"] = c.imuIntWired;

    // Sensors: only those present. ops: "capture" = time-window capture with analysis,
    // "read" = instantaneous value via the read command.
    JsonObject sensors = resp["sensors"].to<JsonObject>();
    if (Mic* m = usableMic()) {
        JsonObject o = sensors["mic"].to<JsonObject>();
        o["kind"] = "audio";
        o["part"] = m->name();
        JsonArray ops = o["ops"].to<JsonArray>();
        ops.add("capture");
        ops.add("read");
        o["unit"] = "dBFS";
        o["rate"] = acq_.rateHz();
        JsonArray rates = o["rates"].to<JsonArray>();
        for (uint32_t r : kMicRates) rates.add(r);
        if (m->hasGain()) {
            o["gain_db"] = r1(m->gainDb());
            JsonArray g = o["gain_range_db"].to<JsonArray>();
            g.add(0);
            g.add(r1(m->maxGainDb()));
        }
    }
    if (Imu* i = board_.imu()) {
        JsonObject o = sensors["imu"].to<JsonObject>();
        o["kind"] = "motion";
        o["part"] = i->name();
        JsonArray ops = o["ops"].to<JsonArray>();
        if (i->streamRates()) ops.add("capture");
        ops.add("read");
        if (const uint16_t* r = i->streamRates()) {
            // capture: accel x/y/z (+ gyro with channels="both"), analysed per axis and as
            // the orientation-free magnitude; spectra in dB re 1 g, velocity in mm/s.
            JsonArray rates = o["capture_rates"].to<JsonArray>();
            for (; *r; ++r) rates.add(*r);
            JsonArray cc = o["capture_channels"].to<JsonArray>();
            cc.add("accel");
            cc.add("gyro");
            cc.add("both");
        }
        JsonArray ch = o["channels"].to<JsonArray>();
        for (const char* n : {"ax", "ay", "az", "gx", "gy", "gz"}) ch.add(n);
        JsonObject u = o["units"].to<JsonObject>();
        u["accel"] = "g";
        u["gyro"] = "dps";
        o["accel_range_g"] = i->accelRangeG();
        o["gyro_range_dps"] = i->gyroRangeDps();
        o["max_rate_hz"] = c.imuMaxRateHz;
    }
    {
        JsonObject o = sensors["chip"].to<JsonObject>();
        o["kind"] = "system";
        o["part"] = CONFIG_IDF_TARGET;
        o["ops"].to<JsonArray>().add("read");
#if CONFIG_IDF_TARGET_ESP32S3
        o["temp"] = true;   // internal die temperature sensor
#endif
    }
    if (Power* p = board_.power()) {
        JsonObject o = sensors["battery"].to<JsonObject>();
        o["kind"] = "power";
        o["part"] = p->name();
        o["ops"].to<JsonArray>().add("read");
    }
    if (board_.buttonCount() > 0) {
        JsonObject o = sensors["buttons"].to<JsonObject>();
        o["kind"] = "input";
        JsonArray ops = o["ops"].to<JsonArray>();
        ops.add("read");
        ops.add("events");   // unsolicited {"event":"button",...} frames
        JsonArray n = o["names"].to<JsonArray>();
        for (int i = 0; i < board_.buttonCount(); ++i) n.add(board_.buttonName(i));
        JsonArray act = o["actions"].to<JsonArray>();
        for (const char* a : {"press", "release", "long"}) act.add(a);
        if (board_.hasPowerButton()) {
            // Read through the power chip (polled every 50 ms). A double click also powers
            // the device off (the chip does that itself).
            n.add("power");
            o["power_button"] = "power";
        }
    }

    JsonObject outs = resp["outputs"].to<JsonObject>();
    outs["led"] = board_.hasStatusLed();
    outs["buzzer"] = board_.hasBuzzer();             // any tone output (see beep)
    if (board_.hasBuzzer()) outs["beep"] = board_.beepKind();
    outs["text"] = ui_ != nullptr;
    watchesCaps(resp["watch"].to<JsonObject>());
    if (ui_) {
        JsonArray v = outs["views"].to<JsonArray>();
        for (size_t i = 0; i < ui_->viewCount(); ++i) v.add(ui_->viewNameAt(i));
        // Screen power: configure screen.brightness (1-100) / screen.timeout_s (0 = never,
        // saved in flash); output screen on|off. Any button wakes it.
        JsonObject sc = outs["screen"].to<JsonObject>();
        sc["brightness"] = ui_->screenBrightness();
        sc["timeout_s"] = ui_->screenTimeoutS();
    }
    outs["screenshot"] = board_.display() && board_.display()->canSnapshot();

    JsonObject pw = resp["power"].to<JsonObject>();
    uint32_t ws = board_.powerOffWakeSources();
    pw["off"] = ws != 0;
    JsonArray wake = pw["wake"].to<JsonArray>();
    if (ws & kWakeButton) wake.add("button");
    if (ws & kWakeTimer) wake.add("timer");
    if (ws & kWakeMotion) wake.add("motion");
    if (ws & kWakeUsb) wake.add("usb");
    if (ws & kWakeMotion) {   // sensitivity: lower motion_g / shorter motion_ms = more sensitive
        JsonObject m = pw["motion"].to<JsonObject>();
        JsonArray g = m["g_range"].to<JsonArray>();
        g.add(0.01); g.add(1.0);
        m["g_default"] = 0.08;
        JsonArray ms = m["ms_range"].to<JsonArray>();
        ms.add(20); ms.add(10000);
        m["ms_default"] = 60;
    }
    if (gov_) {   // CPU clock when idle (full speed whenever there is work)
        JsonObject c = pw["cpu"].to<JsonObject>();
        JsonArray opt = c["idle_mhz_options"].to<JsonArray>();
        for (int v : {80, 160, 240}) opt.add(v);
        c["idle_mhz"] = gov_->idleMhz();
    }

    JsonArray links = resp["links"].to<JsonArray>();
    for (size_t i = 0; i < linkCount_; ++i) {
        JsonObject l = links.add<JsonObject>();
        l["transport"] = links_[i].name;
        if (links_[i].address) l["address"] = links_[i].address;
    }

    JsonObject lim = resp["limits"].to<JsonObject>();
    // Analysis streams, so captures are limited by time, not RAM; raw audio for fetch is
    // kept up to raw_max_samples (the first part of longer captures).
    lim["capture_max_ms"] = CaptureEngine::kMaxDurationMs;
    lim["raw_max_samples"] = cap_.maxRawSamples();
    lim["raw_max_ms"] = acq_.rateHz() ? (uint32_t)((uint64_t)cap_.maxRawSamples() * 1000 / acq_.rateHz()) : 0;
    lim["pretrigger_max_ms"] = cap_.maxPretriggerMs();
    lim["max_payload"] = proto::kMaxPayload;
    JsonArray f = lim["fft_sizes"].to<JsonArray>();
    for (size_t n : kFftSizes) f.add(n);
}

void CommandHandler::status(Session& s, JsonDocument& resp) {
    resp["uptime_ms"] = millis();
    resp["heap_largest_block"] = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
    resp["capture_buffer_bytes"] = cap_.bufferBytes();
    resp["heap_free"] = ESP.getFreeHeap();
    resp["transport"] = s.transport().name();
    {
        JsonObject cpu = resp["cpu"].to<JsonObject>();
        cpu["mhz"] = getCpuFrequencyMhz();   // always full speed while answering
        if (gov_) {
            cpu["idle_mhz"] = gov_->idleMhz();
            JsonObject t = cpu["seconds_at_mhz"].to<JsonObject>();
            for (uint32_t m : {80u, 160u, 240u}) {
                uint64_t ms = gov_->msAt(m);
                if (ms) t[String(m)] = (uint32_t)(ms / 1000);
            }
        }
    }
    resp["crc_errors"] = s.crcErrors();
    resp["tx_abandoned"] = s.txAbandoned();
    resp["rx_dropped"] = s.transport().rxDropped();
    if (ui_) {
        JsonObject sc = resp["screen"].to<JsonObject>();
        sc["on"] = ui_->screenOn();
        sc["view"] = ui_->viewName();
        sc["brightness"] = ui_->screenBrightness();
        sc["timeout_s"] = ui_->screenTimeoutS();
    }
    JsonObject mic = resp["mic"].to<JsonObject>();
    mic["running"] = acq_.running();
    mic["rate"] = acq_.rateHz();
    mic["dropped"] = acq_.dropped();
    mic["samples"] = acq_.head();
    resp["wake_reason"] = board_.wakeReason();
    {   // why the chip last restarted: a crash or watchdog shows up here
        static const char* const kReset[] = {"unknown", "power_on", "external", "software", "panic",
                                             "interrupt_watchdog", "task_watchdog", "watchdog",
                                             "deep_sleep", "brownout", "sdio"};
        int rr = (int)esp_reset_reason();
        resp["reset_reason"] = rr >= 0 && rr < (int)(sizeof kReset / sizeof *kReset) ? kReset[rr] : "unknown";
    }
    if (board_.power()) readPower(resp["power"].to<JsonObject>());
    describeCapture(resp["capture"].to<JsonObject>());
}

void CommandHandler::configure(JsonDocument& req, JsonDocument& resp) {
    // Validate everything first, then apply, so a bad field changes nothing.
    JsonVariant mic = req["mic"], imu = req["imu"], dev = req["device"], scr = req["screen"];
    JsonVariant cpu = req["cpu"];
    if (!scr.isNull() && !ui_) return error(resp, "no display");
    if (!cpu["idle_mhz"].isNull()) {
        if (!gov_) return error(resp, "cpu clock control not available");
        if (!CpuGovernor::validMhz(cpu["idle_mhz"] | 0u))
            return error(resp, "cpu.idle_mhz must be 80, 160 or 240 (240 = always full speed)");
    }
    if (!scr["brightness"].isNull()) {
        int b = scr["brightness"];
        if (b < 1 || b > 100) return error(resp, "screen.brightness must be 1-100 (use output screen=off to turn it off)");
    }
    if (!scr["timeout_s"].isNull()) {
        long t = scr["timeout_s"];
        if (t < 0 || t > 86400) return error(resp, "screen.timeout_s must be 0 (never) to 86400");
    }
    Mic* m = usableMic();
    Imu* im = board_.imu();
    if (!mic.isNull() && !m) return error(resp, "no mic");
    if (!imu.isNull() && !im) return error(resp, "no imu");
    if (!mic["rate"].isNull()) {
        uint32_t r = mic["rate"];
        bool valid = false;
        for (uint32_t v : kMicRates) valid |= (v == r);
        if (!valid) return error(resp, "unsupported mic rate");
    }
    if (!mic["gain_db"].isNull()) {
        if (!m->hasGain()) return error(resp, "this mic has no adjustable gain");
        float g = mic["gain_db"];
        if (g < 0 || g > m->maxGainDb()) return error(resp, "gain_db out of range (see sensors.mic.gain_range_db)");
    }
    if (!imu["accel_range_g"].isNull()) {
        int g = imu["accel_range_g"];
        if (g != 2 && g != 4 && g != 8 && g != 16) return error(resp, "accel_range_g must be 2, 4, 8 or 16");
    }
    if (!imu["gyro_range_dps"].isNull()) {
        int d = imu["gyro_range_dps"];
        if (d != 125 && d != 250 && d != 500 && d != 1000 && d != 2000)
            return error(resp, "gyro_range_dps must be 125, 250, 500, 1000 or 2000");
    }
    if (!dev["name"].isNull() && strlen(dev["name"] | "") > 31) return error(resp, "name too long (max 31)");

    if (!mic["rate"].isNull()) {
        uint32_t r = mic["rate"];
        // Same rate but stopped (an earlier restart failed): restart it anyway.
        if ((r != acq_.rateHz() || !acq_.running()) && !acq_.setRate(r)) {
            if (acq_.running())   // rolled back: still running at the previous rate
                return error(resp, "mic rate change failed; still running at the previous rate");
            return error(resp, "mic restart failed (mic stopped; retry configure mic.rate)");
        }
    }
    if (!mic["gain_db"].isNull() && !m->setGainDb(mic["gain_db"])) return error(resp, "gain write failed");
    if (!imu["accel_range_g"].isNull() && !im->setAccelRangeG(imu["accel_range_g"].as<int>()))
        return error(resp, "accel range write failed");
    if (!imu["gyro_range_dps"].isNull() && !im->setGyroRangeDps(imu["gyro_range_dps"].as<int>()))
        return error(resp, "gyro range write failed");
    if (!dev["name"].isNull() && !setDeviceLabel(dev["name"] | "")) return error(resp, "saving name failed");
    if (!scr["brightness"].isNull() || !scr["timeout_s"].isNull()) {
        uint8_t b = scr["brightness"].isNull() ? ui_->screenBrightness() : scr["brightness"].as<uint8_t>();
        uint32_t t = scr["timeout_s"].isNull() ? ui_->screenTimeoutS() : scr["timeout_s"].as<uint32_t>();
        // One key holding both (brightness << 24 | timeout), saved before applying, so a
        // failed write changes nothing and a reboot never sees half of a change.
        if (!setSettingU32("screen", (uint32_t)b << 24 | t)) return error(resp, "saving screen settings failed");
        ui_->setScreenConfig(b, t);
    }
    if (!cpu["idle_mhz"].isNull()) {
        uint32_t v = cpu["idle_mhz"];
        if (!setSettingU32("cpu_idle", v)) return error(resp, "saving cpu.idle_mhz failed");
        gov_->setIdleMhz(v);
    }

    if (m) {
        JsonObject o = resp["mic"].to<JsonObject>();
        o["rate"] = acq_.rateHz();
        if (m->hasGain()) o["gain_db"] = r1(m->gainDb());
    }
    if (im) {
        JsonObject o = resp["imu"].to<JsonObject>();
        o["accel_range_g"] = im->accelRangeG();
        o["gyro_range_dps"] = im->gyroRangeDps();
    }
    resp["device"]["name"] = deviceLabel();
    if (ui_) {
        JsonObject o = resp["screen"].to<JsonObject>();
        o["brightness"] = ui_->screenBrightness();
        o["timeout_s"] = ui_->screenTimeoutS();
    }
    if (gov_) resp["cpu"]["idle_mhz"] = gov_->idleMhz();
}

void CommandHandler::readPower(JsonObject o) {
    PowerStatus ps;
    if (!board_.power()->read(ps)) {
        o["error"] = "read failed";
        return;
    }
    o["bat_present"] = ps.batteryPresent;
    o["bat_v"] = r2(ps.batteryV);
    o["pct_est"] = ps.percentEstimate;
    o["charging"] = ps.charging;
    o["ext_power"] = ps.externalPower;
    // Fields the power chip can't measure are NAN and left out.
    if (!isnan(ps.chargeMa)) o["charge_ma"] = r1(ps.chargeMa);
    if (!isnan(ps.dischargeMa)) o["discharge_ma"] = r1(ps.dischargeMa);
    if (!isnan(ps.vbusV)) o["vbus_v"] = r2(ps.vbusV);
    if (!isnan(ps.port5vV)) o["port_5v_v"] = r2(ps.port5vV);
    if (!isnan(ps.pmicTempC)) o["pmic_temp_c"] = r1(ps.pmicTempC);
}

bool CommandHandler::micLevelDb(uint32_t windowMs, float& rmsDb, float& peakDb) {
    if (!usableMic() || !acq_.running()) return false;
    const uint32_t rate = acq_.rateHz();
    size_t n = (uint64_t)rate * windowMs / 1000;
    uint64_t head = acq_.head();
    if (n > head) n = head;
    if (n > acq_.ring().usableHistory()) n = acq_.ring().usableHistory();
    if (n == 0) return false;
    int16_t blk[256];
    double sum = 0, sum2 = 0;
    int peak = 0;
    for (size_t done = 0; done < n;) {
        size_t k = n - done < 256 ? n - done : 256;
        if (!acq_.ring().read(head - n + done, blk, k)) return false;
        for (size_t i = 0; i < k; ++i) {
            sum += blk[i];
            sum2 += (double)blk[i] * blk[i];
            int a = abs(blk[i]);
            if (a > peak) peak = a;
        }
        done += k;
    }
    double mean = sum / n;
    double rms = sqrt(fmax(0.0, sum2 / n - mean * mean));
    rmsDb = rms > 0 ? 20 * log10(rms / 32768.0) : -120;
    peakDb = peak > 0 ? 20 * log10(peak / 32768.0) : -120;
    return true;
}

void CommandHandler::readMicLevel(JsonObject o, uint32_t windowMs) {
    const uint32_t rate = acq_.rateHz();
    size_t n = (uint64_t)rate * windowMs / 1000;
    uint64_t head = acq_.head();
    if (n > head) n = head;
    if (n > acq_.ring().usableHistory()) n = acq_.ring().usableHistory();
    if (n == 0) { o["error"] = "no samples yet"; return; }
    int16_t blk[256];
    double sum = 0, sum2 = 0;
    int peak = 0;
    for (size_t done = 0; done < n;) {
        size_t k = n - done < 256 ? n - done : 256;
        if (!acq_.ring().read(head - n + done, blk, k)) { o["error"] = "ring overrun"; return; }
        for (size_t i = 0; i < k; ++i) {
            sum += blk[i];
            sum2 += (double)blk[i] * blk[i];
            int a = abs(blk[i]);
            if (a > peak) peak = a;
        }
        done += k;
    }
    double mean = sum / n;
    double rms = sqrt(fmax(0.0, sum2 / n - mean * mean));
    o["window_ms"] = (uint32_t)((uint64_t)n * 1000 / rate);
    o["rms_dbfs"] = r1(rms > 0 ? 20 * log10(rms / 32768.0) : -120);
    o["peak_dbfs"] = r1(peak > 0 ? 20 * log10(peak / 32768.0) : -120);
}

void CommandHandler::read(JsonDocument& req, JsonDocument& resp) {
    JsonArrayConst want = req["sensors"];
    auto wanted = [&](const char* id) { return want.isNull() || contains(want, id); };
    // Unknown ids are an error, so typos don't silently return nothing.
    for (JsonVariantConst v : want) {
        const char* id = v | "";
        bool known = (!strcmp(id, "mic") && usableMic()) || (!strcmp(id, "imu") && board_.imu()) ||
                     (!strcmp(id, "battery") && board_.power()) || !strcmp(id, "chip") ||
                     (!strcmp(id, "buttons") && board_.buttonCount() > 0);
        if (!known) {
            resp.clear();
            resp["ok"] = false;
            resp["error"] = String("no readable sensor '") + id + "' on this device (see hello.sensors)";
            return;
        }
    }
    resp["t_ms"] = millis();
    if (board_.imu() && wanted("imu")) {
        // Average a few readings (avg_ms) to tame noise for tilt/orientation.
        uint32_t avgMs = req["avg_ms"] | 50;
        if (avgMs > 2000) avgMs = 2000;
        ImuSample acc{}, s;
        int n = 0;
        uint32_t t0 = millis();
        do {
            if (board_.imu()->read(s)) {
                acc.ax += s.ax; acc.ay += s.ay; acc.az += s.az;
                acc.gx += s.gx; acc.gy += s.gy; acc.gz += s.gz;
                acc.tempC = s.tempC;
                ++n;
            }
            if (avgMs) vTaskDelay(pdMS_TO_TICKS(5));
        } while (millis() - t0 < avgMs);
        JsonObject o = resp["imu"].to<JsonObject>();
        if (n == 0) {
            o["error"] = "read failed";
        } else {
            float ax = acc.ax / n, ay = acc.ay / n, az = acc.az / n;
            auto r3 = [](float v) { return roundf(v * 1000.0f) / 1000.0f; };
            JsonArray a = o["accel_g"].to<JsonArray>();
            a.add(r3(ax)); a.add(r3(ay)); a.add(r3(az));
            JsonArray g = o["gyro_dps"].to<JsonArray>();
            g.add(r2(acc.gx / n)); g.add(r2(acc.gy / n)); g.add(r2(acc.gz / n));
            o["g_total"] = r3(sqrtf(ax * ax + ay * ay + az * az));
            // Tilt from gravity (meaningful when the device is still).
            o["pitch_deg"] = r1(atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.2958f);
            o["roll_deg"] = r1(atan2f(ay, az) * 57.2958f);
            if (!isnan(acc.tempC)) o["temp_c"] = r1(acc.tempC);
            o["samples"] = n;
        }
    }
    if (board_.power() && wanted("battery")) readPower(resp["battery"].to<JsonObject>());
    if (board_.buttonCount() > 0 && wanted("buttons")) {
        JsonObject o = resp["buttons"].to<JsonObject>();
        for (int i = 0; i < board_.buttonCount(); ++i) o[board_.buttonName(i)] = board_.buttonDown(i);
    }
    if (usableMic() && wanted("mic")) readMicLevel(resp["mic"].to<JsonObject>(), req["window_ms"] | 100);
    if (wanted("chip")) readChip(resp["chip"].to<JsonObject>());
}

void CommandHandler::readChip(JsonObject o) {
#if CONFIG_IDF_TARGET_ESP32S3
    // Die temperature: runs warmer than the room (CPU, radio, charger nearby).
    float t = temperatureRead();
    if (!isnan(t)) o["temp_c"] = r1(t);
#endif
    o["cpu_mhz"] = getCpuFrequencyMhz();
    if (gov_) o["cpu_idle_mhz"] = gov_->idleMhz();
    o["fft"] = dsp::fftBackend();
    o["heap_free"] = ESP.getFreeHeap();
    if (heap_caps_get_total_size(MALLOC_CAP_SPIRAM) > 0) o["psram_free"] = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
}

namespace {
struct PowerAction {
    volatile bool pending = false;   // a power task is already scheduled
    Board* board;
    ImuLease* lease;
    char action[12];
    uint32_t wake, timerS;
    float motionG;
    uint32_t motionMs;
};
void powerTask(void* arg) {
    auto* a = static_cast<PowerAction*>(arg);
    vTaskDelay(pdMS_TO_TICKS(400));   // let the response reach the host first
    if (!strcmp(a->action, "off")) {
        // Arming motion wake reconfigures the IMU: make the UI drop any FIFO stream first.
        // If it can't be had, restart instead of powering off with a half-set-up IMU.
        if (!a->lease || a->lease->take(ImuLease::kHost, 2000))
            a->board->powerOff(a->wake, a->timerS, a->motionG, a->motionMs);
    }
    else if (!strcmp(a->action, "download")) a->board->enterDownloadMode();
    ESP.restart();                    // "restart", or power-off failed: at least come back clean
}
}  // namespace

void CommandHandler::power(JsonDocument& req, JsonDocument& resp) {
    const char* action = req["action"] | "";
    static PowerAction pa;
    if (pa.pending) return error(resp, "a power action is already in progress");
    pa.board = &board_;
    pa.lease = imuLease_;
    pa.wake = kWakeButton;
    pa.timerS = 0;
    pa.motionG = req["motion_g"] | 0.08f;
    pa.motionMs = req["motion_ms"] | 60;
    if (!strcmp(action, "off")) {
        uint32_t can = board_.powerOffWakeSources();
        if (!can) return error(resp, "this board can't power itself off");
        for (JsonVariantConst v : req["wake"].as<JsonArrayConst>()) {
            const char* w = v | "";
            uint32_t bit = !strcmp(w, "button") ? kWakeButton : !strcmp(w, "timer") ? kWakeTimer
                         : !strcmp(w, "motion") ? kWakeMotion : !strcmp(w, "usb") ? kWakeUsb : 0;
            if (!bit || !(can & bit)) return error(resp, "unsupported wake source (see hello.power.wake)");
            pa.wake |= bit;
        }
        pa.timerS = req["seconds"] | 0;
        if ((pa.wake & kWakeTimer) && pa.timerS == 0) return error(resp, "timer wake needs seconds > 0");
        if (!(pa.wake & kWakeTimer) && pa.timerS) pa.wake |= kWakeTimer;
        if (pa.motionG < 0.01f || pa.motionG > 1.0f) return error(resp, "motion_g must be 0.01-1.0");
        if (pa.motionMs < 20 || pa.motionMs > 10000) return error(resp, "motion_ms must be 20-10000");
    } else if (!strcmp(action, "download")) {
        if (!board_.powerOffWakeSources()) return error(resp, "this board can't enter download mode by command");
    } else if (strcmp(action, "restart") != 0) {
        return error(resp, "action must be off, restart or download");
    }
    strlcpy(pa.action, action, sizeof pa.action);
    resp["action"] = action;
    if (!strcmp(action, "off")) {
        JsonArray w = resp["wake"].to<JsonArray>();
        if (pa.wake & kWakeButton) w.add("button");
        if (pa.wake & kWakeTimer) { w.add("timer"); resp["seconds"] = pa.timerS; }
        if (pa.wake & kWakeMotion) {
            w.add("motion");
            resp["motion_g"] = r2(pa.motionG);
            resp["motion_ms"] = pa.motionMs;
        }
        if (board_.powerOffWakeSources() & kWakeUsb) w.add("usb");
    }
    if (ui_) ui_->showText(!strcmp(action, "off") ? "Powering off" : "Restarting", 0, "warn");
    pa.pending = true;
    xTaskCreate(powerTask, "power", 4096, &pa, 6, nullptr);
}

void CommandHandler::describeCapture(JsonObject o) {
    const CaptureInfo& ci = cap_.info();
    o["valid"] = ci.valid;
    if (!ci.valid) return;
    o["id"] = ci.id;
    o["sensor"] = ci.sensor;
    if (!ci.fromRing) {
        JsonArray ch = o["channels"].to<JsonArray>();
        static const char* names[] = {"ax", "ay", "az", "gx", "gy", "gz"};
        for (uint8_t i = 0; i < ci.channels && i < 6; ++i) ch.add(names[i]);
        o["accel_lsb_per_g"] = ci.lsbPerUnit[0];
        if (ci.channels > 3) o["gyro_lsb_per_dps"] = ci.lsbPerUnit[1];
        o["fifo_overflows"] = ci.dropped;
    }
    o["samples"] = ci.samples;
    o["raw_samples"] = ci.rawSamples;
    o["raw_complete"] = ci.rawComplete();
    o["rate"] = ci.rateHz;
    o["duration_ms"] = r1(ci.samples * 1000.0f / ci.rateHz);
    o["pretrigger_ms"] = r1(ci.pretriggerSamples * 1000.0f / ci.rateHz);
    o["start_sample"] = ci.startIdx;
    o["t0_us"] = ci.t0Us;
    if (ci.fromRing) o["dropped"] = ci.dropped;
    JsonArray marks = o["markers"].to<JsonArray>();
    cap_.forEachMarkerInCapture([&](const Marker& m, float tMs) {
        JsonObject j = marks.add<JsonObject>();
        j["label"] = m.label;
        j["t_ms"] = r1(tMs);
    });
}

void CommandHandler::capture(JsonDocument& req, JsonDocument& resp) {
    if (gov_) gov_->boost();   // full speed for the capture and its analysis
    const char* sensor = req["sensor"] | "mic";
    if (!strcmp(sensor, "imu")) return captureImu(req, resp);
    if (strcmp(sensor, "mic")) return error(resp, "unknown sensor for capture (mic, imu)");
    if (!usableMic()) return error(resp, "no mic");
    if (!acq_.running()) return error(resp, "mic stopped (a restart failed); retry configure mic.rate");
    AnalysisReq a;
    if (!parseAnalysis(req, resp, a)) return;
    uint32_t dur = req["duration_ms"] | 1000;
    uint32_t pre = req["pretrigger_ms"] | 0;
    // Always compute the spectrum when memory allows, so analyze can reuse it later.
    if (!analysis_.begin(a.fftSize, true)) {
        if (a.needsSpectrum()) return error(resp, "out of memory for this fft_size");
        analysis_.begin(a.fftSize, false);
    }
    AnalyzerSink sink;
    sink.a = &analysis_;
    const char* e = cap_.capture(dur, pre, &sink, captureAnchor_);
    analysis_.finish();
    if (e) return error(resp, e);
    emitOutputs(req, resp, a);
}

void CommandHandler::analyze(JsonDocument& req, JsonDocument& resp) {
    const CaptureInfo& ci = cap_.info();
    if (!ci.valid) return error(resp, "no capture");
    if (!ci.fromRing) return analyzeImu(req, resp);
    AnalysisReq a;
    if (!parseAnalysis(req, resp, a)) return;
    bool reusable = analysis_.samples() == ci.samples &&
                    (!a.needsSpectrum() || (analysis_.hasSpectrum() && analysis_.fftSize() == a.fftSize));
    if (!reusable) {
        if (!ci.rawComplete())
            return error(resp, "capture is longer than the raw buffer: analyze can reuse only its own "
                               "fft_size; capture again for another size");
        if (!analysis_.begin(a.fftSize, a.needsSpectrum())) return error(resp, "out of memory for this fft_size");
        analysis_.push(cap_.samples(), ci.rawSamples);
        analysis_.finish();
    }
    emitOutputs(req, resp, a);
}

bool CommandHandler::parseAnalysis(JsonDocument& req, JsonDocument& resp, AnalysisReq& a, size_t defaultFft) {
    JsonArrayConst outputs = req["outputs"];
    if (outputs.isNull()) {
        a.stats = a.peaks = a.bands = true;
        a.spectrum = false;
    } else {
        a.stats = contains(outputs, "stats");
        a.spectrum = contains(outputs, "spectrum");
        a.peaks = contains(outputs, "peaks");
        a.bands = contains(outputs, "bands");
    }
    a.fftSize = req["fft_size"] | defaultFft;
    bool okSize = false;
    for (size_t n : kFftSizes) okSize |= (n == a.fftSize);
    if (!okSize) { error(resp, "unsupported fft_size (256-2048)"); return false; }
    return true;
}

void CommandHandler::emitOutputs(JsonDocument& req, JsonDocument& resp, const AnalysisReq& a) {
    const CaptureInfo& ci = cap_.info();
    describeCapture(resp["capture"].to<JsonObject>());

    JsonObject cfg = resp["config"].to<JsonObject>();
    cfg["fft_size"] = a.fftSize;
    cfg["window"] = "hann";
    cfg["overlap"] = 0.5;

    if (a.stats) {
        dsp::Stats st = analysis_.stats();
        JsonObject o = resp["stats"].to<JsonObject>();
        o["dc"] = r1(st.dc);
        o["rms"] = r1(st.rms);
        o["peak"] = st.peak;
        o["crest"] = r2(st.crest);
        o["rms_dbfs"] = r1(st.rmsDbfs);
        o["peak_dbfs"] = r1(st.peakDbfs);
    }

    if (!a.needsSpectrum()) return;
    if (!analysis_.hasSpectrum()) { error(resp, "capture shorter than fft_size"); return; }
    const size_t nb = analysis_.bins();
    const float* power = analysis_.power();
    const float binHz = (float)ci.rateHz / a.fftSize;
    cfg["segments"] = analysis_.segments();
    cfg["bin_hz"] = r2(binHz);

    if (a.spectrum) {
        // Decimate the nb-1 bins (DC..Nyquist-1) into `bins` groups.
        size_t bins = req["bins"] | 128;
        if (bins < 8) bins = 8;
        if (bins > nb - 1) bins = nb - 1;
        size_t group = (nb - 1) / bins;
        bins = (nb - 1) / group;
        const char* agg = req["agg"] | "max";
        bool useMax = strcmp(agg, "mean") != 0;
        JsonObject sp = resp["spectrum"].to<JsonObject>();
        sp["bins"] = bins;
        sp["bin_width_hz"] = r2(group * binHz);
        sp["agg"] = useMax ? "max" : "mean";
        sp["unit"] = "dbfs";
        JsonArray db = sp["db"].to<JsonArray>();
        for (size_t b = 0; b < bins; ++b) {
            float v = 0;
            for (size_t k = b * group; k < (b + 1) * group; ++k) {
                if (useMax) { if (power[k] > v) v = power[k]; }
                else v += power[k];
            }
            if (!useMax) v /= dsp::kHannEnbw;   // band power of the group
            db.add(r1(dsp::powerToDb(v)));
        }
    }

    if (a.peaks) {
        size_t k = req["top_k"] | 5;
        if (k > 32) k = 32;
        float minHz = req["min_hz"] | 20.0f;
        dsp::Peak pk[32];
        size_t found = dsp::findPeaks(power, nb, binHz, minHz, pk, k);
        JsonArray arr = resp["peaks"].to<JsonArray>();
        for (size_t i = 0; i < found; ++i) {
            JsonObject p = arr.add<JsonObject>();
            p["hz"] = r1(pk[i].freqHz);
            p["dbfs"] = r1(pk[i].dbfs);
        }
    }

    if (a.bands) {
        JsonArrayConst bands = req["bands"];
        JsonDocument defBands;
        if (bands.isNull()) {
            // Default: octave-ish split of the audio range up to Nyquist.
            float ny = ci.rateHz / 2.0f;
            const float edges[] = {20, 250, 1000, 4000, 8000, 16000};
            JsonArray d = defBands.to<JsonArray>();
            for (size_t i = 0; i + 1 < sizeof edges / sizeof *edges && edges[i] < ny; ++i) {
                JsonArray e = d.add<JsonArray>();
                e.add(edges[i]);
                e.add(edges[i + 1] < ny ? edges[i + 1] : ny);
            }
            bands = d;
        }
        JsonArray arr = resp["bands"].to<JsonArray>();
        for (JsonArrayConst e : bands) {
            float lo = e[0], hi = e[1];
            JsonObject o = arr.add<JsonObject>();
            o["lo_hz"] = lo;
            o["hi_hz"] = hi;
            o["dbfs"] = r1(dsp::powerToDb(dsp::bandPower(power, nb, binHz, lo, hi)));
        }
    }
}

void CommandHandler::fetch(Session& s, JsonDocument& req, JsonDocument& resp) {
    const CaptureInfo& ci = cap_.info();
    if (!ci.valid) return error(resp, "no capture");
    if (!s.framed()) return error(resp, "fetch needs framed mode (binary); JSON-line mode can't carry samples");
    size_t offset = req["offset"] | 0;
    size_t count = req["count"] | 0;
    size_t chunk = req["chunk"] | 2048;   // frames per DATA frame (a frame = one value per channel)
    const size_t ch = ci.channels;
    const size_t avail = ci.rawSamples;
    if (offset > avail) return error(resp, "offset past end of raw data");
    if (count == 0 || offset + count > avail) count = avail - offset;
    size_t maxChunk = (proto::kMaxPayload - 8) / (2 * ch);
    if (chunk == 0 || chunk > maxChunk) chunk = maxChunk;

    resp["capture_id"] = ci.id;
    resp["rate"] = ci.rateHz;
    resp["offset"] = offset;
    resp["count"] = count;
    resp["capture_samples"] = ci.samples;     // > raw when the capture outgrew the raw buffer
    resp["format"] = "s16le";
    resp["channels"] = ch;
    resp["sensor"] = ci.sensor;
    resp["frames"] = (count + chunk - 1) / chunk;
    s.sendResponse(resp);

    // DATA payload: [capture_id u32 LE][offset u32 LE, in frames][s16le, interleaved by channel]
    static uint8_t buf[proto::kMaxPayload];
    for (size_t o = offset; o < offset + count; o += chunk) {
        size_t n = offset + count - o;
        if (n > chunk) n = chunk;
        uint32_t id = ci.id, off = o;
        memcpy(buf, &id, 4);
        memcpy(buf + 4, &off, 4);
        memcpy(buf + 8, cap_.samples() + o * ch, n * ch * 2);
        if (!s.sendData(buf, 8 + n * ch * 2)) break;   // host gone: don't stall the other links
    }
}

void CommandHandler::screenshot(Session& s, JsonDocument& resp) {
    Display* d = board_.display();
    if (!d) return error(resp, "no display");
    if (!d->canSnapshot()) return error(resp, "screenshots need PSRAM, which this board lacks");
    if (!s.framed()) return error(resp, "screenshot needs framed mode (binary)");
    const size_t w = d->width(), h = d->height(), rowBytes = w * 2, bytes = rowBytes * h;
    const size_t rows = (proto::kMaxPayload - 8) / rowBytes;   // rows per DATA frame
    uint8_t* img = (uint8_t*)heap_caps_malloc(bytes + 8 + rows * rowBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!img) return error(resp, "out of memory");
    d->snapshot(img, bytes);   // consistent copy, so the UI keeps drawing while we send
    uint8_t* buf = img + bytes;
    const uint32_t id = ++shotId_;
    resp["id"] = id;
    resp["width"] = w;
    resp["height"] = h;
    resp["format"] = "rgb565be";
    resp["rows_per_frame"] = rows;
    resp["frames"] = (h + rows - 1) / rows;
    if (ui_) resp["view"] = ui_->viewName();
    s.sendResponse(resp);
    // DATA payload: [id u32 LE][first row u32 LE][rows of RGB565, high byte first]
    for (uint32_t r = 0; r < h; r += rows) {
        const size_t n = (h - r) < rows ? (h - r) : rows;
        memcpy(buf, &id, 4);
        memcpy(buf + 4, &r, 4);
        memcpy(buf + 8, img + r * rowBytes, n * rowBytes);
        if (!s.sendData(buf, 8 + n * rowBytes)) break;
    }
    heap_caps_free(img);
}

void CommandHandler::mark(JsonDocument& req, JsonDocument& resp) {
    const char* label = req["label"] | "";
    uint64_t idx = cap_.mark(label);
    resp["sample"] = idx;
    resp["t_us"] = acq_.ring().timeOf(idx, acq_.rateHz());
}

void CommandHandler::output(JsonDocument& req, JsonDocument& resp) {
    if (!req["led"].isNull()) {
        if (!board_.hasStatusLed()) return error(resp, "no led");
        board_.setStatusLed(req["led"].as<bool>());
    }
    if (!req["beep"].isNull()) {
        if (!board_.hasBuzzer()) return error(resp, "no buzzer");
        uint32_t hz = req["beep"]["hz"] | 2000;
        uint32_t ms = req["beep"]["ms"] | 100;
        if (ms > 2000) ms = 2000;
        board_.beep(hz, ms);
    }
    if (!req["screen"].isNull()) {
        if (!ui_) return error(resp, "no display");
        const char* sc = req["screen"] | "";
        if (strcmp(sc, "on") && strcmp(sc, "off")) return error(resp, "screen must be on or off");
        if (!strcmp(sc, "off") && (!req["text"].isNull() || !req["view"].isNull()))
            return error(resp, "screen=off can't be combined with text or view (they wake the screen)");
        ui_->setScreenOn(!strcmp(sc, "on"));
        resp["screen"] = sc;
    }
    if (!req["text"].isNull() || !req["view"].isNull()) {
        if (!ui_) return error(resp, "no display");
        if (!req["view"].isNull() && !ui_->setView(req["view"] | "")) return error(resp, "unknown view");
        if (!req["text"].isNull()) {
            uint32_t ms = req["text_ms"] | 5000;
            ui_->showText(req["text"] | "", ms, req["style"] | "info");
        }
        resp["view"] = ui_->viewName();
    }
}

// ---------------------------------------------------------------------------------------
// IMU (vibration) capture: accel x/y/z (+ gyro) streamed from the chip's FIFO, analysed per
// axis and as the accel magnitude, which doesn't depend on how the device is oriented.

namespace {

class ImuFrameSource : public FrameSource {
public:
    ImuFrameSource(Imu& imu, uint32_t rate, bool gyro) : imu_(imu), rate_(rate), gyro_(gyro) {}
    uint32_t rateHz() const override { return rate_; }
    uint8_t channels() const override { return gyro_ ? 6 : 3; }
    bool start() override { return imu_.streamStart(rate_, gyro_); }
    int read(int16_t* dst, size_t maxFrames) override { return imu_.streamRead(dst, maxFrames); }
    void stop() override { imu_.streamStop(); }
    uint32_t overflows() const override { return imu_.streamOverflows(); }
private:
    Imu& imu_;
    uint32_t rate_;
    bool gyro_;
};

const char* const kImuAxisNames[] = {"x", "y", "z", "mag", "gx", "gy", "gz"};

}  // namespace

// Splits interleaved frames into per-axis streams (+ magnitude) for the analyzers.
// Layout of imuAn_: accel only -> x,y,z,mag; gyro only -> gx,gy,gz; both -> x,y,z,mag,gx,gy,gz.
void CommandHandler::ImuSink::push(const int16_t* f, size_t n, uint8_t ch) {
    static int16_t tmp[256];
    for (size_t done = 0; done < n;) {
        size_t m = n - done < 256 ? n - done : 256;
        const int16_t* blk = f + done * ch;
        size_t ai = 0;
        if (accel) {
            for (int axis = 0; axis < 3; ++axis) {
                for (size_t i = 0; i < m; ++i) tmp[i] = blk[i * ch + axis];
                an[ai++].push(tmp, m);
            }
            for (size_t i = 0; i < m; ++i) {
                float x = blk[i * ch], y = blk[i * ch + 1], z = blk[i * ch + 2];
                // Stored at half scale: |a| reaches sqrt(3) x one axis's full scale, which
                // would clip at int16. emitImuOutputs uses lsb/2 for "mag" to match.
                float v = 0.5f * sqrtf(x * x + y * y + z * z);
                tmp[i] = v > 32767.f ? 32767 : (int16_t)lroundf(v);
            }
            an[ai++].push(tmp, m);
        }
        if (gyro) {
            size_t g0 = ch == 6 ? 3 : 0;
            for (int axis = 0; axis < 3; ++axis) {
                for (size_t i = 0; i < m; ++i) tmp[i] = blk[i * ch + g0 + axis];
                an[ai++].push(tmp, m);
            }
        }
        done += m;
    }
}

bool CommandHandler::beginImuAnalysis(size_t fftSize, bool spectrum, bool accel, bool gyro) {
    imuAccel_ = accel;
    imuGyro_ = gyro;
    imuAnCount_ = (accel ? 4 : 0) + (gyro ? 3 : 0);
    for (size_t i = 0; i < kImuMaxAn; ++i) imuAn_[i].release();
    for (size_t i = 0; i < imuAnCount_; ++i)
        if (!imuAn_[i].begin(fftSize, spectrum)) return false;
    return true;
}

size_t CommandHandler::imuDefaultFft(size_t frames) {
    // Largest size giving at least ~4 Welch segments (finer bins for longer captures).
    size_t best = kFftSizes[0];
    for (size_t n : kFftSizes) if (n * 4 <= frames) best = n;
    return best;
}

void CommandHandler::captureImu(JsonDocument& req, JsonDocument& resp) {
    Imu* imu = board_.imu();
    if (!imu) return error(resp, "no imu");
    const uint16_t* rates = imu->streamRates();
    if (!rates) return error(resp, "this imu can't stream (capture unsupported)");
    if ((req["pretrigger_ms"] | 0) > 0) return error(resp, "imu capture has no pretrigger (it isn't recorded continuously)");

    uint32_t rate = req["rate"] | 1600;
    bool okRate = false;
    for (const uint16_t* r = rates; *r; ++r) okRate |= (*r == rate);
    if (!okRate) return error(resp, "unsupported imu rate (see hello sensors.imu.capture_rates)");
    const char* chans = req["channels"] | "accel";
    bool accel = !strcmp(chans, "accel") || !strcmp(chans, "both");
    bool gyro = !strcmp(chans, "gyro") || !strcmp(chans, "both");
    if (!accel && !gyro) return error(resp, "channels must be accel, gyro or both");
    uint32_t dur = req["duration_ms"] | 2000;

    AnalysisReq a;
    if (!parseAnalysis(req, resp, a, imuDefaultFft((uint64_t)dur * rate / 1000))) return;
    if (!beginImuAnalysis(a.fftSize, true, accel, gyro)) {
        if (a.needsSpectrum()) return error(resp, "out of memory for this fft_size");
        beginImuAnalysis(a.fftSize, false, accel, gyro);
    }
    // The on-device vibration view may be streaming; it lets go within one frame.
    ImuLeaseGuard lease(imuLease_, ImuLease::kHost, 500);
    if (!lease.ok()) return error(resp, "imu busy");
    // The FIFO always carries accel (+ gyro when asked); gyro-only still streams both.
    ImuFrameSource src(*imu, rate, gyro);
    ImuSink sink;
    sink.an = imuAn_;
    sink.accel = accel;
    sink.gyro = gyro;
    const char* e = cap_.captureFrames(src, "imu", dur, &sink);
    for (size_t i = 0; i < imuAnCount_; ++i) imuAn_[i].finish();
    if (e) return error(resp, e);
    CaptureInfo& ci = cap_.mutableInfo();
    ci.lsbPerUnit[0] = imu->accelLsbPerG();
    ci.lsbPerUnit[1] = imu->gyroLsbPerDps();
    imuInfoId_ = ci.id;
    emitImuOutputs(req, resp, a);
}

void CommandHandler::analyzeImu(JsonDocument& req, JsonDocument& resp) {
    const CaptureInfo& ci = cap_.info();
    AnalysisReq a;
    if (!parseAnalysis(req, resp, a, imuDefaultFft(ci.samples))) return;
    bool reusable = imuInfoId_ == ci.id && imuAnCount_ && imuAn_[0].samples() == ci.samples &&
                    (!a.needsSpectrum() || (imuAn_[0].hasSpectrum() && imuAn_[0].fftSize() == a.fftSize));
    if (!reusable) {
        if (!ci.rawComplete())
            return error(resp, "capture is longer than the raw buffer: analyze can reuse only its own "
                               "fft_size; capture again for another size");
        bool accel = imuInfoId_ == ci.id ? imuAccel_ : true;
        bool gyro = imuInfoId_ == ci.id ? imuGyro_ : ci.channels == 6;
        if (!beginImuAnalysis(a.fftSize, a.needsSpectrum(), accel, gyro))
            return error(resp, "out of memory for this fft_size");
        ImuSink sink;
        sink.an = imuAn_;
        sink.accel = accel;
        sink.gyro = gyro;
        sink.push(cap_.samples(), ci.rawSamples, ci.channels);
        for (size_t i = 0; i < imuAnCount_; ++i) imuAn_[i].finish();
        imuInfoId_ = ci.id;
    }
    emitImuOutputs(req, resp, a);
}

void CommandHandler::emitImuOutputs(JsonDocument& req, JsonDocument& resp, const AnalysisReq& a) {
    const CaptureInfo& ci = cap_.info();
    describeCapture(resp["capture"].to<JsonObject>());
    JsonObject cfg = resp["config"].to<JsonObject>();
    cfg["fft_size"] = a.fftSize;
    cfg["window"] = "hann";
    cfg["overlap"] = 0.5;
    const float binHz = (float)ci.rateHz / a.fftSize;
    const float ny = ci.rateHz / 2.0f;
    cfg["bin_hz"] = r2(binHz);
    cfg["segments"] = imuAnCount_ ? imuAn_[0].segments() : 0;

    const size_t first = imuAccel_ ? 0 : 4;   // index into kImuAxisNames
    JsonObject axes = resp["axes"].to<JsonObject>();
    float velSq = 0;
    const float vLo = 10.0f, vHi = ny < 1000.0f ? ny : 1000.0f;   // ISO 10816 band, clipped
    JsonObject vel;
    if (imuAccel_) {
        vel = resp["velocity_rms_mm_s"].to<JsonObject>();
        JsonArray band = vel["band_hz"].to<JsonArray>();
        band.add(vLo);
        band.add(r1(vHi));
    }

    for (size_t i = 0; i < imuAnCount_; ++i) {
        const size_t nameIdx = first + i;
        const char* name = kImuAxisNames[nameIdx];
        const bool isGyro = nameIdx >= 4;
        const bool isMag = !strcmp(name, "mag");
        const float lsb = isGyro ? ci.lsbPerUnit[1] : ci.lsbPerUnit[0] * (isMag ? 0.5f : 1.0f);
        const float fsUnits = 32768.0f / lsb;               // full scale in g or dps
        const float dbOff = 20.0f * log10f(fsUnits);         // dBFS -> dB re 1 unit
        dsp::StreamAnalyzer& an = imuAn_[i];
        JsonObject ax = axes[name].to<JsonObject>();
        ax["unit"] = isGyro ? "dps" : "g";

        if (a.stats) {
            dsp::Stats st = an.stats();
            JsonObject o = ax["stats"].to<JsonObject>();
            o["mean"] = roundf(st.dc / lsb * 10000.0f) / 10000.0f;
            o["rms"] = roundf(st.rms / lsb * 10000.0f) / 10000.0f;     // AC (mean removed)
            o["peak"] = roundf(st.peak / lsb * 10000.0f) / 10000.0f;   // max |x - mean|
            o["crest"] = r2(st.crest);
        }
        // Velocity RMS (machinery vibration severity) from the accel spectrum: integrate
        // a(f)/(2 pi f) over the band. Per axis; "total" combines x, y, z.
        // Computed whenever a spectrum exists, whatever outputs were asked for.
        if (imuAccel_ && nameIdx < 3 && an.hasSpectrum()) {
            const size_t nb = an.bins();
            const float* power = an.power();
            const double mmS2PerFs = fsUnits * 9806.65;   // full scale in mm/s^2
            double sum = 0;
            for (size_t k = 1; k < nb; ++k) {
                float f = k * binHz;
                if (f < vLo || f >= vHi) continue;
                double amp = sqrt(power[k] / dsp::kHannEnbw) * mmS2PerFs;   // peak, mm/s^2
                double v = amp / (2.0 * M_PI * f);
                sum += v * v / 2.0;
            }
            vel[name] = r2((float)sqrt(sum));
            velSq += (float)sum;
        }
        if (!a.needsSpectrum() || !an.hasSpectrum()) {
            if (a.needsSpectrum()) ax["error"] = "capture shorter than fft_size";
            continue;
        }
        const size_t nb = an.bins();
        const float* power = an.power();

        if (a.spectrum) {
            size_t bins = req["bins"] | 64;
            if (bins < 8) bins = 8;
            if (bins > nb - 1) bins = nb - 1;
            size_t group = (nb - 1) / bins;
            bins = (nb - 1) / group;
            JsonObject sp = ax["spectrum"].to<JsonObject>();
            sp["bins"] = bins;
            sp["bin_width_hz"] = r2(group * binHz);
            sp["unit"] = isGyro ? "db_re_1dps" : "db_re_1g";
            JsonArray db = sp["db"].to<JsonArray>();
            for (size_t b = 0; b < bins; ++b) {
                float v = 0;
                for (size_t k = b * group; k < (b + 1) * group; ++k) if (power[k] > v) v = power[k];
                db.add(r1(dsp::powerToDb(v) + dbOff));
            }
        }
        if (a.peaks) {
            size_t k = req["top_k"] | 5;
            if (k > 32) k = 32;
            float minHz = req["min_hz"] | 2.0f;
            dsp::Peak pk[32];
            size_t found = dsp::findPeaks(power, nb, binHz, minHz, pk, k);
            JsonArray arr = ax["peaks"].to<JsonArray>();
            for (size_t j = 0; j < found; ++j) {
                JsonObject p = arr.add<JsonObject>();
                p["hz"] = r1(pk[j].freqHz);
                p["amp"] = roundf(powf(10.0f, pk[j].dbfs / 20.0f) * fsUnits * 10000.0f) / 10000.0f;
                p["db"] = r1(pk[j].dbfs + dbOff);
            }
        }
        if (a.bands) {
            JsonArrayConst bands = req["bands"];
            JsonDocument defBands;
            if (bands.isNull()) {
                const float edges[] = {2, 10, 50, 200, 500, 1000};
                JsonArray d = defBands.to<JsonArray>();
                for (size_t j = 0; j + 1 < sizeof edges / sizeof *edges && edges[j] < ny; ++j) {
                    JsonArray e = d.add<JsonArray>();
                    e.add(edges[j]);
                    e.add(edges[j + 1] < ny ? edges[j + 1] : ny);
                }
                bands = d;
            }
            JsonArray arr = ax["bands"].to<JsonArray>();
            for (JsonArrayConst e : bands) {
                float lo = e[0], hi = e[1];
                float amp = sqrtf(dsp::bandPower(power, nb, binHz, lo, hi)) * fsUnits;
                JsonObject o = arr.add<JsonObject>();
                o["lo_hz"] = lo;
                o["hi_hz"] = hi;
                o["rms"] = roundf(amp / 1.41421356f * 10000.0f) / 10000.0f;
            }
        }
    }
    if (imuAccel_ && an0HasSpectrum()) vel["total"] = r2(sqrtf(velSq));
    else if (imuAccel_) resp.remove("velocity_rms_mm_s");
}
