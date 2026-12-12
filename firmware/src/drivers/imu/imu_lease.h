#pragma once
// Exclusive use of the IMU's FIFO stream. Host captures (protocol task) and the on-device
// vibration view (UI task) both stream from the FIFO; only one may at a time, or each would
// steal the other's frames. The host always wins: it raises wanted(), and the UI drops its
// stream within one frame. Other IMU users (plain register reads) need no lease.

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <stdint.h>

class ImuLease {
public:
    enum Holder : uint8_t { kNone = 0, kHost, kUi };

    void begin() { if (!m_) m_ = xSemaphoreCreateMutex(); }

    // Non-blocking; for the UI, which must never hold up a host request.
    bool tryTake(Holder who) {
        if (!m_ || wanted_ || xSemaphoreTake(m_, 0) != pdTRUE) return false;
        holder_ = who;
        return true;
    }
    // Blocking up to ms; raises wanted() meanwhile so a UI holder lets go.
    bool take(Holder who, uint32_t ms) {
        if (!m_) return false;
        wanted_ = wanted_ + 1;
        bool ok = xSemaphoreTake(m_, pdMS_TO_TICKS(ms)) == pdTRUE;
        wanted_ = wanted_ - 1;
        if (ok) holder_ = who;
        return ok;
    }
    void give() {
        holder_ = kNone;
        xSemaphoreGive(m_);
    }

    bool wanted() const { return wanted_ != 0; }
    Holder holder() const { return (Holder)holder_; }

private:
    SemaphoreHandle_t m_ = nullptr;
    volatile uint8_t wanted_ = 0;
    volatile uint8_t holder_ = kNone;
};

// Takes the lease for a scope; check ok() before streaming.
class ImuLeaseGuard {
public:
    ImuLeaseGuard(ImuLease* l, ImuLease::Holder who, uint32_t ms) : l_(l) {
        ok_ = !l_ || l_->take(who, ms);
    }
    ~ImuLeaseGuard() { if (l_ && ok_) l_->give(); }
    bool ok() const { return ok_; }

private:
    ImuLease* l_;
    bool ok_;
};
