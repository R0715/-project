#include "vision_recovery.h"

enum { CENTER_BAND = 5, MAX_DIFFERENTIAL = 14 };

static void invalidate(VisionRecovery *s, GuideReason reason)
{
    s->reason = reason;
    s->pending = false;
    s->mode = VIS_PASSIVE;
    s->left = s->right = 0u;
}

void VisionRecovery_Step(VisionRecovery *s, const VisionSnapshot *frame,
                         uint32_t now, uint32_t wait_ms, uint8_t max_percent)
{
    const VisionDecision *d = &frame->latest;
    /* Exactly one origin. Legacy receivers require LINE_VALID, so
     * synthetic targets and pivots never look like ordinary line frames. */
    const unsigned kind = d->flags & ~3u;
    const bool pivot = kind == VISION_FLAG_SWEEP || kind == VISION_FLAG_SPIN;
    const uint32_t ttl = kind == VISION_FLAG_LINE_VALID ? VISION_UART_DEFAULT_TIMEOUT_MS : 130u;
    /* Reject the entire probe, including the tick that requested braking. */
    if (!VisionUart_IsFresh(frame, now, ttl) || now - frame->last_rx_ms >= now - wait_ms) {
        invalidate(s, GUIDE_STALE);
        return;
    }
    if (d->speed_hint == 0u || (kind != VISION_FLAG_LINE_VALID && (d->flags & VISION_FLAG_FINISH_LINE)) ||
        (kind != VISION_FLAG_LINE_VALID && kind != VISION_FLAG_MEMORY && kind != VISION_FLAG_MAP && !pivot) ||
        (kind != VISION_FLAG_LINE_VALID && (d->obs_side || d->speed_hint > 20u)) ||
        (pivot && d->line_offset != 100 && d->line_offset != -100) || d->line_offset < -100 ||
        d->line_offset > 100 || d->obs_side > VISION_OBS_CENTER || d->speed_hint > 100u) {
        invalidate(s, GUIDE_INVALID);
        return;
    }
    if (s->pending && now - s->last_new_ms > ttl) {
        invalidate(s, GUIDE_STALE);
    }
    if (s->pending && d->seq == s->seq) {
        return; /* Re-reading a snapshot cannot extend its lifetime. */
    }
    const uint8_t delta = (uint8_t)(d->seq - s->seq);
    const uint8_t source = (uint8_t)(kind >> 2);
    const bool confirmed = s->pending && delta < 128u && s->source == source;
    s->source = source;
    s->seq = d->seq;
    s->last_new_ms = frame->last_rx_ms;
    s->pending = true;
    if (!confirmed) {
        s->reason = GUIDE_CONFIRM;
        s->mode = VIS_PASSIVE;
        s->left = s->right = 0u;
        return;
    }

    if (pivot) {
        s->left = d->line_offset > 0 ? 19 : -19;
        s->right = (int8_t)-s->left;
        s->mode = VIS_STEER;
        s->reason = GUIDE_DRIVING;
        return;
    }
    /* Camera right is positive. Slow the inside wheel, never reverse. */
    const unsigned peak = d->speed_hint < max_percent ? d->speed_hint : max_percent;
    const int off = d->line_offset;
    const unsigned mag = (unsigned)(off < 0 ? -off : off);
    const unsigned turn = mag <= CENTER_BAND ? 0u : (mag * MAX_DIFFERENTIAL + 50u) / 100u;
    const uint8_t inner = (uint8_t)(peak > turn ? peak - turn : 0u);
    s->left = (int8_t)(off < 0 ? inner : peak);
    s->right = (int8_t)(off > 0 ? inner : peak);
    s->mode = VIS_STEER;
    s->reason = GUIDE_DRIVING;
}
