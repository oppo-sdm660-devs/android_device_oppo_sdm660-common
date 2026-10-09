/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef QCAMERA3_VIDEO_GRADES_H
#define QCAMERA3_VIDEO_GRADES_H

#include <stddef.h>
#include <stdint.h>

namespace qcamera {

// Only normal AE ranges belong here. A high-speed sensor mode does not
// establish a fixed frame rate for every recording resolution.
struct QCamera3VideoGrades {
    /* Published target-FPS range. */
    struct Range {
        int32_t minFps;
        int32_t maxFps;
    };
    /* One decoded cam_capability_t::fps_ranges_tbl entry. */
    struct VendorRange {
        float minFps;
        float maxFps;
    };
    /* Mirrors MAX_SIZES_CNT, the bound of the list this policy replaces. */
    static const size_t kMaxRanges = 40;
    static bool publish(const Range *ranges, size_t count, int32_t minFps,
            int32_t maxFps, Range *out, size_t capacity, size_t *outCount) {
        if (out == NULL || outCount == NULL || minFps <= 0 || maxFps < minFps)
            return false;
        for (size_t i = 0; i < count; ++i)
            if (ranges[i].minFps == minFps && ranges[i].maxFps == maxFps)
                return false;
        if (count >= capacity) return false;
        out[count].minFps = minFps;
        out[count].maxFps = maxFps;
        *outCount = count + 1;
        return true;
    }

    /* Derives the published list; returns the number of pairs written. */
    static size_t build(const VendorRange *vendor, size_t vendorCount,
            Range *out, size_t capacity) {
        if (out == NULL || capacity == 0) return 0;
        size_t count = 0;
        if (vendor == NULL) vendorCount = 0;
        if (vendorCount > kMaxRanges) vendorCount = kMaxRanges;
        for (size_t i = 0; i < vendorCount; ++i) {
            /* Truncation keeps the vendor's rounding; only published if the order holds. */
            size_t next = count;
            if (publish(out, count, int32_t(vendor[i].minFps),
                    int32_t(vendor[i].maxFps), out, capacity, &next))
                count = next;
        }
        return count;
    }

    /* True when the range is advertised exactly or is a sub-range of an advertised range. */
    static bool accepts(const Range *advertised, size_t count, int32_t minFps,
            int32_t maxFps) {
        if (advertised == NULL || minFps <= 0 || maxFps < minFps) return false;
        for (size_t i = 0; i < count; ++i) {
            if (advertised[i].minFps == minFps && advertised[i].maxFps == maxFps)
                return true;
            if (advertised[i].minFps <= minFps && maxFps <= advertised[i].maxFps)
                return true;
        }
        return false;
    }
};

} // namespace qcamera

#endif // QCAMERA3_VIDEO_GRADES_H
