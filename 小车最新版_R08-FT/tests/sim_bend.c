/* Standalone comparison of the FIRST gray verification attempt, from the
 * R08-FT project directory. This does not simulate a lap or vision rescue.
 *
 * tmp=$(mktemp -d)
 * git show 527359e:./src/obstacle_avoidance.c > "$tmp/obstacle_avoidance.c"
 * git show 527359e:./src/obstacle_avoidance.h > "$tmp/obstacle_avoidance.h"
 * cc -O2 -std=c11 -I"$tmp" -Isrc tests/sim_bend.c "$tmp/obstacle_avoidance.c" src/line_follow.c -lm -o "$tmp/old"
 * cc -O2 -std=c11 -Isrc tests/sim_bend.c src/obstacle_avoidance.c src/line_follow.c -lm -o "$tmp/new"
 * "$tmp/old" --cases > "$tmp/old.txt"
 * "$tmp/new" --cases > "$tmp/new.txt"
 * paste "$tmp/old.txt" "$tmp/new.txt" | awk '$1=="track" && $10=="OK" && $20!="OK"{n++} END{print n+0}'
 *
 * Omit --cases for just summaries. Each optional detail row contains
 * profile, bypass side, radius, angle, offset, left wheel bias percent,
 * lag index, nominal speed at PWM 220, tape width and first outcome.
 *
 * Model: signed circular radius (+right, 0 straight), 147 mm axle,
 * eight point sensors 71 mm ahead, 5 ms step, rounded whole-mm odometry.
 * No slip, backlash, illumination, noise, echo failures, obstacles, or
 * mechanical dead zone. Sensor hits near a large yaw may be ambiguous.
 * A brief centered reading starts verification; later attempts are excluded.
 * "OK" means firmware handed control back, NOT continued stable tracking.
 * The finite straight strokes are distractors, so OK there is a false lock.
 * They are solid rectangles, not representative samples of actual lettering.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "obstacle_avoidance.h"

typedef struct {
    int side, radius, angle, offset, bias, lag, speed, width;
    int end; /* 0: uninterrupted track. Otherwise rectangle y in [-20, end]. */
} Case;

/* --pass starts at 220 mm orbit travel with a small outward heading,
 * so the PASS state survives long enough for the first centered dwell. */
static bool early_pass;

static const char *attempt(const Case *c)
{
    /* Start in REJOIN with a small residual steering target, no wheel
     * velocity, and a recent strip crossing the initial bar at offset. */
    ObstacleAvoidance a = {
        .phase = AVOID_REJOIN, .phase_ms = 10, .left_line = true,
        .entry_left_mm = 3, .entry_right_mm = 2, .orbit_arc_twice_mm = 340,
        .pose_left_mm = 20, .pose_right_mm = 20, .side = (int8_t)c->side,
        .target_yaw_scaled = c->side * 10000,
    };
    if (early_pass) {
        a.phase = AVOID_PASS;
        a.orbit_arc_twice_mm = 440;
        a.entry_yaw_mm = -c->side*12;
    }
    LineFollowState state = {0};
    LineFollowConfig cfg = line_follow_default_config(false, true);
    cfg.search_timeout_ms = 0;
    const double response[] = {1.0, 0.30, 0.15}; /* First-order update gain per tick. */
    const double alpha = response[c->lag];
    double theta = c->angle * 3.141592653589793 / 180.0;
    double x = -71*sin(theta) - c->offset*cos(theta);
    double y = -71*cos(theta) + c->offset*sin(theta);
    double left = 0, right = 0, dl = 0, dr = 0;
    for (unsigned frame = 0; frame < 450; ++frame) {
        const uint32_t now = 105 + 5 * frame;
        uint8_t mask = 0;
        for (unsigned k = 0; k < 8; ++k) {
            const double s = -42.0 + 12.0*k;
            const double sx = x + 71*sin(theta) + s*cos(theta);
            const double sy = y + 71*cos(theta) - s*sin(theta);
            const double distance = c->radius == 0 ? sx :
                hypot(sx - c->radius, sy) - fabs((double)c->radius);
            if (c->end && (sy < -20 || sy > c->end)) continue;
            if (fabs(distance) <= c->width / 2.0) mask |= (uint8_t)(1u << k);
        }
        for (unsigned i = 0; i < 3; ++i) {
            const Pa6SonarReading reading = {(Pa6SonarSensor)i, PA6_SONAR_ECHO, 900, now};
            obstacle_avoidance_record(&a, &reading);
        }
        const LineFollowResult line = line_follow_step(&state, &cfg, (uint8_t)~mask, now);
        const AvoidanceCommand cmd = obstacle_avoidance_step(
            &a, now, 20+(int32_t)lround(left), 20+(int32_t)lround(right), &line);
        /* Five initial samples span 20 ms. Keep the same denominator in
         * old/new comparisons and report unqualified starts separately. */
        if (frame == 4 && a.phase != AVOID_VERIFY) return "NO_ENTRY";
        if (frame > 4 && a.phase != AVOID_VERIFY) return a.check.verify_exit;
        const double vl = cmd.action == AVOID_DRIVE ?
            cmd.left_pwm/220.0 * .005 * c->speed * (1+c->bias/100.0) : 0;
        const double vr = cmd.action == AVOID_DRIVE ?
            cmd.right_pwm/220.0 * .005 * c->speed : 0;
        dl += alpha*(vl-dl);
        dr += alpha*(vr-dr);
        left += dl;
        right += dr;
        theta += (dl-dr)/294;
        x += .5*(dl+dr)*sin(theta);
        y += .5*(dl+dr)*cos(theta);
        theta += (dl-dr)/294;
    }
    return "TIMEOUT";
}

static void sweep(const char *profile, int end, bool details)
{
    unsigned total = 0, entry = 0, ok = 0, limit = 0, mask = 0;
    const int extent = end ? 0 : 600;
    for (int side = -1; side <= 1; side += 2)
    for (int radius = -extent; radius <= extent; radius += 200)
    for (int angle = -45; angle <= 45; angle += 5)
    for (int offset = -12; offset <= 12; offset += 6)
    for (int bias = -10; bias <= 10; bias += 10)
    for (int lag = 0; lag <= 2; ++lag)
    for (int speed = 180; speed <= 300; speed += 60)
    for (int width = 20; width <= 22; width += 2) {
        const Case c = {side, radius, angle, offset, bias, lag, speed, width, end};
        const char *result = attempt(&c);
        if (details)
            printf("%s %d %d %d %d %d %d %d %d %s\n", profile, side, radius, angle,
                   offset, bias, lag, speed, width, result);
        ++total;
        if (strcmp(result, "NO_ENTRY")) ++entry;
        if (!strcmp(result, "OK")) ++ok;
        if (!strcmp(result, "LIMIT")) ++limit;
        if (!strcmp(result, "MASK")) ++mask;
    }
    fprintf(details ? stderr : stdout,
            "%s total=%u entered=%u OK=%u LIMIT=%u MASK=%u other_exits=%u\n",
            profile, total, entry, ok, limit, mask, entry-ok-limit-mask);
}

int main(int argc, char **argv)
{
    bool details = false;
    for (int i=1;i<argc;i++) {
        if (!strcmp(argv[i], "--cases")) details = true;
        else if (!strcmp(argv[i], "--pass")) early_pass = true;
        else {
            fprintf(stderr, "usage: %s [--cases] [--pass]\n", argv[0]);
            return 1;
        }
    }
    sweep("track", 0, details);
    sweep("stroke10", 10, details);
    sweep("stroke20", 20, details);
    sweep("stroke30", 30, details);
    sweep("stroke50", 50, details);
    return 0;
}
