#include "sample_ring.h"
#include <stdlib.h>
#include <string.h>
#include "mem.h"

bool SampleRing::begin(size_t capacityPow2) {
    if (capacityPow2 == 0 || (capacityPow2 & (capacityPow2 - 1))) return false;
    if (capacityPow2 <= kMaxWriteBlock * 2) return false;
    free(buf_);
    buf_ = (int16_t*)allocLarge(capacityPow2 * sizeof(int16_t));
    if (!buf_) return false;
    cap_ = capacityPow2;
    mask_ = cap_ - 1;
    reset();
    return true;
}

void SampleRing::reset() {
    portENTER_CRITICAL(&mux_);
    head_ = 0;
    anchorUs_ = 0;
    portEXIT_CRITICAL(&mux_);
}

void SampleRing::write(const int16_t* src, size_t n, int64_t endTimeUs) {
    if (n > kMaxWriteBlock) n = kMaxWriteBlock;
    uint64_t h = head();                         // only this task advances head
    size_t pos = h & mask_;
    size_t first = n < cap_ - pos ? n : cap_ - pos;
    memcpy(buf_ + pos, src, first * sizeof(int16_t));
    if (first < n) memcpy(buf_, src + first, (n - first) * sizeof(int16_t));
    portENTER_CRITICAL(&mux_);
    head_ = h + n;
    anchorUs_ = endTimeUs;
    portEXIT_CRITICAL(&mux_);
}

uint64_t SampleRing::head() const {
    portENTER_CRITICAL(&mux_);
    uint64_t h = head_;
    portEXIT_CRITICAL(&mux_);
    return h;
}

bool SampleRing::read(uint64_t start, int16_t* dst, size_t n) const {
    uint64_t h = head();
    if (start + n > h) return false;
    if (h - start > usableHistory()) return false;
    size_t pos = start & mask_;
    size_t first = n < cap_ - pos ? n : cap_ - pos;
    memcpy(dst, buf_ + pos, first * sizeof(int16_t));
    if (first < n) memcpy(dst + first, buf_, (n - first) * sizeof(int16_t));
    // The writer may have lapped us while copying.
    return head() - start <= usableHistory();
}

int64_t SampleRing::timeOf(uint64_t idx, uint32_t rateHz) const {
    portENTER_CRITICAL(&mux_);
    uint64_t h = head_;
    int64_t a = anchorUs_;
    portEXIT_CRITICAL(&mux_);
    if (rateHz == 0) return a;
    int64_t back = (int64_t)h - (int64_t)idx;    // samples between idx and the anchor
    return a - back * 1000000LL / rateHz;
}
