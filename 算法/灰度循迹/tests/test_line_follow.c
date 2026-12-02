#include "../line_follow.h"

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
    return 0;
}
