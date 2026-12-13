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
    const uint32_t ttl = VISION_UART_DEFAULT_TIMEOUT_MS;
    /* Reject the entire probe, including the tick that requested braking. */
    if (!VisionUart_IsFresh(frame, now, ttl) || now - frame->last_rx_ms >= now - wait_ms) {
        invalidate(s, GUIDE_STALE);
        return;
    }
    if (d->speed_hint == 0u || !(d->flags & VISION_FLAG_LINE_VALID) || d->line_offset < -100 ||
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
    const bool confirmed = s->pending && delta < 128u;
    s->seq = d->seq;
    s->last_new_ms = frame->last_rx_ms;
    s->pending = true;
    if (!confirmed) {
        s->reason = GUIDE_CONFIRM;
        s->mode = VIS_PASSIVE;
        s->left = s->right = 0u;
        return;
    }

    /* Camera right is positive. Slow the inside wheel, never reverse. */
    const unsigned peak = d->speed_hint < max_percent ? d->speed_hint : max_percent;
    const int off = d->line_offset;
    const unsigned mag = (unsigned)(off < 0 ? -off : off);
    const unsigned turn = mag <= CENTER_BAND ? 0u : (mag * MAX_DIFFERENTIAL + 50u) / 100u;
    const uint8_t inner = (uint8_t)(peak > turn ? peak - turn : 0u);
    s->left = off < 0 ? inner : (uint8_t)peak;
    s->right = off > 0 ? inner : (uint8_t)peak;
    s->mode = VIS_STEER;
    s->reason = GUIDE_DRIVING;
}
