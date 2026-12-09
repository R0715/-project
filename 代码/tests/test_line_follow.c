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

    /* Verify channel packing for both R03 (CH5=PB5) and R08-FT (CH5=PA7). */
    assert(line_follow_pack_r03(0u, (uint16_t)(1u << 5)) == (1u << 4));
    assert(line_follow_pack_r03((uint16_t)(1u << 7), 0u) == 0u);
    assert(line_follow_pack_r08_ft((uint16_t)(1u << 7), 0u) == (1u << 4));
    assert(line_follow_pack_r08_ft(0u, (uint16_t)(1u << 5)) == 0u);
    assert(line_follow_pack_r08_ft(
               (uint16_t)((1u << 7) | (1u << 5) | (1u << 12) | (1u << 15)),
               (uint16_t)((1u << 10) | (1u << 11) | (1u << 8) | (1u << 9))) == 0xFFu);
    return 0;
}
