#ifndef SPEED_PROFILE_H
#define SPEED_PROFILE_H
#include <stdint.h>
#include <stdbool.h>

/* SPEED1: ten 3-bit offsets (step 20 per mille), least significant field first.
 * See rdk/speed_profile.py. PWM units are tenths of a percent. Zero is unconfigured; 1<<30 encodes all minima. */
enum { SPD_BASE, SPD_CURVE, SPD_CORNER, SPD_MAX, SPD_PROBE, SPD_BOOST,
       SPD_SHIFT, SPD_PASS, SPD_REJOIN, SPD_ALIGN };
#define SPEED_STEP 20u
#define SPEED_MAX_LIMIT 480
#define SPEED_STABLE (1u | (1u<<3) | (2u<<6) | (1u<<12) | (1u<<15) | (1u<<18) | (1u<<21) | (2u<<24) | (1u<<27))
static inline int16_t speed_pwm(uint32_t word, unsigned field)
{
    static const uint16_t low[] = {260,180,280,340,230,290,240,265,215,200};
    if (!word) word = SPEED_STABLE;
    return (int16_t)(low[field] + SPEED_STEP * ((word >> (field * 3u)) & 7u));
}
static inline bool speed_valid(uint32_t w)
{
    const int limit = speed_pwm(w, SPD_MAX);
    return w && w <= (1u << 30) && limit <= SPEED_MAX_LIMIT && speed_pwm(w, SPD_BASE)+30 <= limit &&
           speed_pwm(w, SPD_BOOST)+20 <= limit && speed_pwm(w, SPD_CURVE)+20 <= speed_pwm(w, SPD_BASE);
}
#endif
