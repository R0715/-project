#ifndef SPEED_PROFILE_H
#define SPEED_PROFILE_H
#include <stdint.h>
#include <stdbool.h>

/* SPEED1: ten 3-bit offsets, least significant field first. See rdk/speed_profile.py.
 * PWM units here are tenths of a percent. Zero is unconfigured. 1<<30 encodes all minima. */
enum { SPD_BASE, SPD_CURVE, SPD_CORNER, SPD_MAX, SPD_PROBE, SPD_BOOST,
       SPD_SHIFT, SPD_PASS, SPD_REJOIN, SPD_ALIGN };
#define SPEED_STABLE (2u | (2u<<3) | (2u<<6) | (3u<<12) | (2u<<15) | (2u<<18) | (2u<<21) | (3u<<24) | (3u<<27))
static inline int16_t speed_pwm(uint32_t word, unsigned field)
{
    static const uint16_t low[] = {260,180,260,340,220,290,240,265,225,190};
    if (!word) word = SPEED_STABLE;
    return (int16_t)(low[field] + 10u * ((word >> (field * 3u)) & 7u));
}
static inline bool speed_valid(uint32_t w)
{
    const int limit = speed_pwm(w, SPD_MAX);
    return w && w <= (1u << 30) && limit <= 380 && speed_pwm(w, SPD_BASE)+30 <= limit &&
           speed_pwm(w, SPD_BOOST)+20 <= limit && speed_pwm(w, SPD_CURVE)+20 <= speed_pwm(w, SPD_BASE);
}
#endif
