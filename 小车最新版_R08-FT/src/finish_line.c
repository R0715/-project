#include "finish_line.h"
#include "line_follow.h"

enum {
    FRAME_GAP_MS = 10, WIDE_SAMPLES = 3, SWEEP_MS = 420, NARROW_GAP_MS = 80,
    MIN_ROLL_MM = 4, MAX_ROLL_MM = 85, MAX_WHEEL_DIFF_MM = 60
};

/* A tilted crossbar first covers an outer pair, then the adjacent inner
 * pair, crosses the middle and leaves via the opposite side. A corner
 * that merely widens on one side must not finish the run. */
static bool swept(FinishSweep *s, bool left_first, uint8_t mask, uint8_t stable, bool broad,
                  uint32_t now, int32_t left, int32_t right)
{
    const unsigned edge = left_first ? 0x03u : 0xc0u;
    const unsigned inner = left_first ? 0x0cu : 0x30u;
    const unsigned far = left_first ? 0x60u : 0x06u;
    if (s->active && (now - s->start_ms > SWEEP_MS || (s->middle && (mask & edge) == edge)))
        s->active = false;
    if (!s->active) {
        if ((stable & edge) != edge) return false;
        *s = (FinishSweep){ .active = true, .start_ms = now,
                            .left_mm = left, .right_mm = right };
    }
    /* Keep the most recent broad edge as the start of the sweep. */
    if (broad && (stable & edge) == edge) {
        s->start_ms = now;
        s->left_mm = left;
        s->right_mm = right;
        s->middle = false;
    }
    const int64_t dl = (int64_t)left - s->left_mm;
    const int64_t dr = (int64_t)right - s->right_mm;
    if (dl < 0 || dr < 0 || dl + dr > 2 * MAX_ROLL_MM ||
        dl - dr > MAX_WHEEL_DIFF_MM || dr - dl > MAX_WHEEL_DIFF_MM) {
        s->active = false;
        return false;
    }

    /* Require a real broad contact during the sweep. A thin line moving
     * across all probes over time, or sparse letters, is insufficient. */
    if (broad && s->broad_frames < 2u) ++s->broad_frames;
    if ((stable & inner) == inner) s->inner = true;
    if (s->middle && s->broad_frames >= 2u && !(mask & edge) && (stable & far) == far &&
        !line_mask_split(mask) && dl + dr >= 2 * MIN_ROLL_MM)
        return true;
    /* Require a central, contiguous run before the far pair. */
    if (s->inner && !(mask & 0x81u) && (stable & 0x18u) == 0x18u &&
        (mask & 0x24u) && !line_mask_split(mask))
        s->middle = true;
    return false;
}

FinishMark finish_line_step(FinishDetector *d, uint8_t mask, uint32_t now,
                            int32_t left_mm, int32_t right_mm)
{
    if (mask == 0xffu) return FINISH_FULL;
    /* A T junction can have two runs (stem and bar). More is noise.
     * Never bridge two corners separated by a normal narrow stripe. */
    const unsigned starts = mask & ~((unsigned)mask << 1);
    const unsigned rest = starts & (starts - 1u);
    if (!mask || (rest & (rest - 1u))) {
        *d = (FinishDetector){0};
        return FINISH_NONE;
    }
    const unsigned pairs = mask & (mask >> 1);
    const bool broad = (pairs & (pairs >> 2)) != 0u;
    if (now - d->last_ms > FRAME_GAP_MS || !(mask & d->previous) ||
        now - d->last_band_ms > NARROW_GAP_MS)
        *d = (FinishDetector){ .last_band_ms = now };
    if (pairs & (pairs >> 1)) d->last_band_ms = now;
    d->last_ms = now;
    const uint8_t stable = (uint8_t)(mask & d->previous);
    d->previous = mask;

    /* Count six adjacent channels or any seven. A persistent wide
     * one-sided corner alone never reaches both outer pairs. */
    const unsigned white = (uint8_t)~mask;
    if (mask == 0x3fu || mask == 0x7eu || mask == 0xfcu || !(white & (white - 1u))) {
        if (d->wide_frames < WIDE_SAMPLES) ++d->wide_frames;
        if (d->wide_frames >= WIDE_SAMPLES && (mask & 0x03u) && (mask & 0xc0u))
            return FINISH_WIDE;
    } else {
        d->wide_frames = 0;
    }

    if (swept(&d->from_left, true, mask, stable, broad, now, left_mm, right_mm)) return FINISH_LEFT_FIRST;
    if (swept(&d->from_right, false, mask, stable, broad, now, left_mm, right_mm)) return FINISH_RIGHT_FIRST;
    return FINISH_NONE;
}
