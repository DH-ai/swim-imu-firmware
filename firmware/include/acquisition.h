#pragma once

#include <stdint.h>

#include "format.h"

namespace acquisition {

inline bool durationElapsed(int64_t nowUs, int64_t startUs, int64_t durationUs) {
    return durationUs > 0 && nowUs - startUs >= durationUs;
}

inline bool beginSlot(recording::Summary& stats, uint32_t slot) {
    if (slot <= stats.slots) {
        return false;
    }
    stats.missed += slot - stats.slots - 1;
    stats.slots = slot;
    return true;
}

inline void accountQueueResult(recording::Summary& stats, bool sent, uint32_t pending) {
    if (!sent) {
        ++stats.overflow;
    } else if (pending > stats.peakQueue) {
        stats.peakQueue = pending;
    }
}

}  // namespace acquisition
