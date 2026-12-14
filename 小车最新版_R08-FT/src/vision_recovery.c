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
    const bool waiting = d->flags == VISION_MAP_WAIT;
    const bool pivot = d->flags == VISION_MAP_TURN;
    const uint32_t ttl = 130u;
    if (!VisionUart_IsFresh(frame, now, ttl) || now - frame->last_rx_ms >= now - wait_ms) {
        invalidate(s, GUIDE_STALE);
        return;
    }
    if (waiting && !d->obs_side && !d->speed_hint && d->line_offset == 127) {
        /* Waiting may reserve time, never confirm a motion packet. */
        const uint8_t advance = (uint8_t)(d->seq - s->seq);
        const bool pair = s->angle == 127 && now-s->last_new_ms <= ttl &&
                          ((advance && advance < 128) || s->reason == GUIDE_WAIT);
        invalidate(s, pair ? GUIDE_WAIT : GUIDE_CONFIRM);
        s->angle = 127;
        s->seq = d->seq;
        s->last_new_ms = frame->last_rx_ms;
        return;
    }
    if ((!pivot && d->flags != VISION_MAP_DRIVE) || d->obs_side ||
        !d->speed_hint || d->speed_hint > 24u || d->line_offset < -100 || d->line_offset > 100 ||
        (pivot && (d->line_offset < -83 || d->line_offset > 83 || !d->line_offset))) {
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
    const bool confirmed = s->pending && delta < 128u && s->pivot == pivot &&
        (!pivot || (s->angle > 0) == (d->line_offset > 0));
    s->pivot = pivot;
    s->angle = d->line_offset;
    s->source = GUIDE_MAP;
    s->seq = d->seq;
    s->last_new_ms = frame->last_rx_ms;
    s->pending = true;
    if (!confirmed) {
        s->reason = GUIDE_CONFIRM;
        s->mode = VIS_PASSIVE;
        s->left = s->right = 0u;
        return;
    }

    const int8_t peak = (int8_t)(d->speed_hint < max_percent ? d->speed_hint : max_percent);
    if (pivot) {
        s->left = d->line_offset > 0 ? peak : -peak;
        s->right = (int8_t)-s->left;
        s->mode = VIS_STEER;
        s->reason = GUIDE_DRIVING;
        return;
    }
    /* Map target right is positive. Slow the inside wheel, never reverse. */
    const int off = d->line_offset;
    const unsigned mag = (unsigned)(off < 0 ? -off : off);
    const unsigned turn = mag <= CENTER_BAND ? 0u : (mag * MAX_DIFFERENTIAL + 50u) / 100u;
    const uint8_t inner = (uint8_t)((unsigned)peak > turn ? (unsigned)peak - turn : 0u);
    s->left = (int8_t)(off < 0 ? inner : peak);
    s->right = (int8_t)(off > 0 ? inner : peak);
    s->mode = VIS_STEER;
    s->reason = GUIDE_DRIVING;
}
