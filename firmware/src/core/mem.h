#pragma once
// Large buffers (sample rings, raw capture) go to PSRAM when the board has it, else to
// the internal heap. Small, speed-critical buffers should keep using malloc.

#include <stdlib.h>
#include <esp_heap_caps.h>

inline bool hasPsram() { return heap_caps_get_total_size(MALLOC_CAP_SPIRAM) > 0; }

inline void* allocLarge(size_t bytes) {
    if (hasPsram()) {
        if (void* p = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)) return p;
    }
    return malloc(bytes);
}
