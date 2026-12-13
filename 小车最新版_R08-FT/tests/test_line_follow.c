#include "line_follow.h"

#include <assert.h>

int main(void)
{
    LineFollowConfig config = line_follow_default_config(false, true);
    config.base_percent = 12;
    config.max_percent = 15;
    LineFollowState state;
    line_follow_reset(&state);

    LineFollowResult result = line_follow_step(&state, &config, 0xe7u, 0);
    assert(result.status == LINE_FOLLOW_TRACKING);
    assert(result.left_percent == 12 && result.right_percent == 12);

    result = line_follow_step(&state, &config, 0x9fu, 10);
    assert(result.left_percent == 15 && result.right_percent == 9);
    result = line_follow_step(&state, &config, 0xf9u, 20);
    assert(result.left_percent == 9 && result.right_percent == 15);

    config.ch1_is_left = false;
    result = line_follow_step(&state, &config, 0x9fu, 30);
    assert(result.left_percent == 9 && result.right_percent == 15);

    for (unsigned mask = 0; mask < 256; ++mask) {
        line_follow_reset(&state);
        result = line_follow_step(&state, &config, (uint8_t)mask, 40);
        assert(result.left_percent <= 15 && result.right_percent <= 15);
        if (result.status == LINE_FOLLOW_TRACKING) {
            assert(result.left_percent + result.right_percent == 24);
        }
    }
    config.ch1_is_left = true;
    config.kp = 0.25f;
    result = line_follow_step(&state, &config, 0xefu, 50);
    assert(result.left_percent == 14 && result.right_percent == 10);

    /* R08-FT: all 256 patterns, with unrelated inputs both low and high. */
    const unsigned pins[] = {10, 11, 8, 1, 4, 5, 12, 15};
    for (unsigned mask = 0; mask < 256; ++mask) {
        uint16_t a = 0, b = 0;
        for (unsigned i = 0; i < 8; ++i) {
            uint16_t *port = i < 4 ? &b : &a;
            if (mask & (1u << i)) {
                *port |= (uint16_t)(1u << pins[i]);
            }
        }
        assert(line_follow_pack_r08_ft(a, b) == mask);
        assert(line_follow_pack_r08_ft((uint16_t)~a, (uint16_t)~b) == (mask ^ 0xFFu));
    }

    /* Verify 4-sensor tracking support (MAX_TRACKED_SENSORS = 4). */
    line_follow_reset(&state);
    result = line_follow_step(&state, &config, (uint8_t)~0x3Cu, 60);
    assert(result.status == LINE_FOLLOW_TRACKING && result.black_mask == 0x3Cu);
    /* A split stroke is only usable close to an established stripe, briefly.
     * Steering may follow the nearby run, but the reported mask must stay raw. */
    for (int mirrored = 0; mirrored < 2; ++mirrored) {
        line_follow_reset(&state);
        config.ch1_is_left = !mirrored;
        result = line_follow_step(&state, &config, (uint8_t)~0x67u, 90);
        assert(result.status == LINE_FOLLOW_AMBIGUOUS);
        result = line_follow_step(&state, &config, (uint8_t)~0x60u, 100);
        assert(result.status == LINE_FOLLOW_TRACKING);
        const float last = result.error_mm;
        for (unsigned now = 105; now <= 145; now += 5) {
            result = line_follow_step(&state, &config, (uint8_t)~0x67u, now);
            assert(result.status == LINE_FOLLOW_TRACKING && result.error_mm == last);
            assert(result.black_mask == 0x67u);
        }
        result = line_follow_step(&state, &config, (uint8_t)~0x67u, 150);
        assert(result.status == LINE_FOLLOW_AMBIGUOUS);
        line_follow_step(&state, &config, (uint8_t)~0x18u, 155);
        result = line_follow_step(&state, &config, 0u, 160);
        assert(result.black_mask == 0xffu && result.status == LINE_FOLLOW_AMBIGUOUS);
    }
    return 0;
}
