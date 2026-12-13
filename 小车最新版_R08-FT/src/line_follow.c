#include "line_follow.h"

enum {
    SENSOR_COUNT = 8,
    SENSOR_PITCH_MM = 12,
    FIRST_SENSOR_MM = -42,
    MAX_TRACKED_SENSORS = 4,
    SLOWDOWN_START_MM = SENSOR_PITCH_MM
};

LineFollowConfig line_follow_default_config(bool black_level_is_high, bool ch1_is_left)
{
    return (LineFollowConfig){
        .black_level_is_high = black_level_is_high,
        .ch1_is_left = ch1_is_left,
        .base_percent = 24,
        .max_percent = 36,
        .curve_min_base_percent = 0,
        .search_percent = 16,
        .search_timeout_ms = 120,
        .kp = 0.45f,
        .kd = 0.0f,
    };
}

uint8_t line_follow_pack_r08_ft(uint16_t gpioa_idr, uint16_t gpiob_idr)
{
    const uint32_t a = gpioa_idr;
    const uint32_t b = gpiob_idr;
    const uint32_t channels =
        (((b >> 10) & 1u) << 0) | /* CH1: PB10 */
        (((b >> 11) & 1u) << 1) | /* CH2: PB11 */
        (((b >> 8)  & 1u) << 2) | /* CH3: PB8  */
        (((b >> 1)  & 1u) << 3) | /* CH4: PB1  */
        (((a >> 4)  & 1u) << 4) | /* CH5: PA4  */
        (((a >> 5)  & 1u) << 5) | /* CH6: PA5  */
        (((a >> 12) & 1u) << 6) | /* CH7: PA12 */
        (((a >> 15) & 1u) << 7);  /* CH8: PA15 */
    return (uint8_t)channels;
}

void line_follow_reset(LineFollowState *state)
{
    *state = (LineFollowState){0};
}

static uint8_t bounded_percent(float percent, uint8_t maximum)
{
    if (percent <= 0.0f) {
        return 0;
    }
    if (percent >= maximum) {
        return maximum;
    }
    return (uint8_t)(percent + 0.5f);
}

/* During established tracking only, associate a brief split reading with the
 * closest recent stripe. Keep the original mask for finish detection and logging. */
static uint8_t nearby_run(uint8_t mask, float last_mm)
{
    float best = SENSOR_PITCH_MM; /* Require less than one full pitch. */
    uint8_t selected = 0u;
    for (unsigned i = 0u; i < SENSOR_COUNT;) {
        if (!(mask & (1u << i))) {
            ++i;
            continue;
        }
        const unsigned first = i;
        while (i < SENSOR_COUNT && (mask & (1u << i))) ++i;
        const unsigned width = i - first;
        if (width > 3u) continue;
        const float pos = (float)FIRST_SENSOR_MM + (float)(first + i - 1u) * (SENSOR_PITCH_MM / 2);
        const float delta = pos > last_mm ? pos - last_mm : last_mm - pos;
        if (delta < best) {
            best = delta;
            selected = (uint8_t)(((1u << width) - 1u) << first);
        } else if (delta == best) {
            selected = 0u; /* Equidistant runs give no reliable direction. */
        }
    }
    return selected;
}

LineFollowResult line_follow_step(LineFollowState *state, const LineFollowConfig *config,
                                  uint8_t raw_mask, uint32_t now_ms)
{
    const uint8_t max_percent = config->max_percent < 100u ? config->max_percent : 100u;
    LineFollowResult result = {
        .status = LINE_FOLLOW_LOST,
        .black_mask = config->black_level_is_high ? raw_mask : (uint8_t)~raw_mask,
    };

    if (result.black_mask == 0u) {
        state->previous_sample_tracked = false;
        if (state->has_line_history && state->last_error_mm != 0.0f &&
            now_ms - state->last_seen_ms < config->search_timeout_ms) {
            const uint8_t speed = bounded_percent(config->search_percent, max_percent);
            result.status = LINE_FOLLOW_SEARCHING;
            if (state->last_error_mm > 0.0f) {
                result.left_percent = speed;
            } else {
                result.right_percent = speed;
            }
        } else {
            line_follow_reset(state);
        }
        return result;
    }

    uint8_t tracked = result.black_mask;
    const bool split = line_mask_split(tracked);
    if (split && state->previous_sample_tracked && now_ms - state->last_seen_ms <= 10u &&
        now_ms - state->last_single_ms <= 45u) {
        const uint8_t nearby = nearby_run(tracked, config->ch1_is_left ?
                                         state->last_error_mm : -state->last_error_mm);
        if (nearby != 0u) tracked = nearby;
    }
    int count = 0;
    int first_channel = -1;
    int last_channel = -1;
    int total_mm = 0;
    for (int channel = 0; channel < SENSOR_COUNT; ++channel) {
        if ((tracked & (1u << channel)) != 0u) {
            if (first_channel < 0) {
                first_channel = channel;
            }
            last_channel = channel;
            total_mm += FIRST_SENSOR_MM + channel * SENSOR_PITCH_MM;
            ++count;
        }
    }

    if (count > MAX_TRACKED_SENSORS || count != last_channel - first_channel + 1) {
        line_follow_reset(state);
        result.status = LINE_FOLLOW_AMBIGUOUS;
        return result;
    }

    float error_mm = (float)total_mm / (float)count;
    if (!config->ch1_is_left) {
        error_mm = -error_mm;
    }

    float error_rate_mm_per_second = 0.0f;
    const uint32_t elapsed_ms = now_ms - state->last_seen_ms;
    if (state->previous_sample_tracked && elapsed_ms > 0u && elapsed_ms <= 50u) {
        error_rate_mm_per_second = (error_mm - state->last_error_mm) * 1000.0f / (float)elapsed_ms;
    }
    const uint8_t cruise = bounded_percent(config->base_percent, max_percent);
    const uint8_t curve_min = config->curve_min_base_percent;
    const float offset = error_mm < 0.0f ? -error_mm : error_mm;
    const float slowdown_start = (float)SLOWDOWN_START_MM;
    float base_percent = cruise;
    if (curve_min != 0u && curve_min < cruise && offset > slowdown_start) {
        /* Slow down toward the edge to leave more PWM headroom for steering. */
        const float range = (float)(-FIRST_SENSOR_MM - SLOWDOWN_START_MM);
        const float fraction = (offset - slowdown_start) / range;
        base_percent -= fraction * (float)(cruise - curve_min);
    }
    const uint8_t base = bounded_percent(base_percent, max_percent);
    const uint8_t headroom = (uint8_t)(max_percent - base);
    const float steering_limit = base < headroom ? base : headroom;
    float steering = config->kp * error_mm + config->kd * error_rate_mm_per_second;
    if (steering > steering_limit) {
        steering = steering_limit;
    } else if (steering < -steering_limit) {
        steering = -steering_limit;
    }
    const int steering_percent = (int)(steering < 0.0f ? steering - 0.5f : steering + 0.5f);

    result.status = LINE_FOLLOW_TRACKING;
    result.error_mm = error_mm;
    result.left_percent = (uint8_t)(base + steering_percent);
    result.right_percent = (uint8_t)(base - steering_percent);
    state->has_line_history = true;
    state->previous_sample_tracked = true;
    state->last_error_mm = error_mm;
    state->last_seen_ms = now_ms;
    if (!split) state->last_single_ms = now_ms;
    return result;
}
