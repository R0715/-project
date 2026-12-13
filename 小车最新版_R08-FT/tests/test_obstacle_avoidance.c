#include "../src/obstacle_avoidance.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static const LineFollowResult centered = {
    .status = LINE_FOLLOW_TRACKING, .black_mask = 0x18u
};
static void record(ObstacleAvoidance *avoidance, Pa6SonarSensor sensor, uint16_t mm, uint32_t now)
{
    const Pa6SonarStatus status = mm == 0u ? PA6_SONAR_FAULT :
                                     (mm > 4000u ? PA6_SONAR_CLEAR : PA6_SONAR_ECHO);
    const Pa6SonarReading reading = {sensor, status, mm, now};
    obstacle_avoidance_record(avoidance, &reading);
}

static void scan(ObstacleAvoidance *avoidance, uint32_t now, uint16_t left, uint16_t front,
                 uint16_t right)
{
    record(avoidance, PA6_SONAR_LEFT, left, now);
    record(avoidance, PA6_SONAR_FRONT, front, now);
    record(avoidance, PA6_SONAR_RIGHT, right, now);
}

static void assert_no_reverse(const AvoidanceCommand *cmd)
{
    if (cmd->action == AVOID_DRIVE) {
        assert(cmd->left_pwm >= 0 && cmd->right_pwm >= 0);
        assert(cmd->left_pwm <= 340 && cmd->right_pwm <= 340);
    }
}

static const LineFollowResult white = { .status = LINE_FOLLOW_LOST };

static AvoidanceAction step(ObstacleAvoidance *a, uint32_t now)
{
    return obstacle_avoidance_step(a, now, 0, 0, &centered).action;
}

static void test_selection(void)
{
    /* bit 0 left, bit 1 front, bit 2 right; ties go right. */
    const int defaults[] = {0, 1, -1, -1, -1, 1, -1, -1};
    for (unsigned n = 1; n <= 5; ++n) {
        for (unsigned mask = 0; mask <= 7; ++mask) {
            ObstacleAvoidance a = { .obstacle_count = (uint16_t)(n - 1) };
            scan(&a, 10, mask & 1 ? 140 : 800, mask & 2 ? 190 : 800, mask & 4 ? 140 : 800);
            AvoidanceCommand cmd = obstacle_avoidance_step(&a, 10, 81, 157, &centered);
            if (!mask) {
                assert(cmd.action == AVOID_USE_TRACK && a.obstacle_count == n - 1);
                continue;
            }
            const int side = n == 1 ? -1 : n == 3 ? 1 : defaults[mask];
            assert(a.side == side && a.obstacle_count == n && a.phase == AVOID_TURN_OUT);
            assert(cmd.action == AVOID_DRIVE);
            assert(side < 0 ? (!cmd.left_pwm && cmd.right_pwm > 0) :
                              (cmd.left_pwm > 0 && !cmd.right_pwm));
            for (uint32_t t = 15; t <= 165; t += 5) {
                scan(&a, t, 135, 180, 145);
                assert(step(&a, t) == AVOID_DRIVE);
                assert(a.side == side && a.obstacle_count == n);
            }
        }
    }
    ObstacleAvoidance a = { .obstacle_count = 1 };
    scan(&a, 1, 145, 900, 135);
    assert(step(&a, 1) == AVOID_DRIVE && a.side == -1);
    obstacle_avoidance_reset(&a);
    assert(!a.obstacle_count && a.phase == AVOID_FOLLOW);
    a.obstacle_count = UINT16_MAX;
    scan(&a, 5, 145, 900, 900);
    assert(step(&a, 5) == AVOID_DRIVE && a.side == 1 && a.obstacle_count == UINT16_MAX);
}

static void test_confirmation_and_faults(void)
{
    ObstacleAvoidance a = {0};
    assert(step(&a, 0) == AVOID_BRAKE);
    scan(&a, 5, 164, 2478, 4500);
    assert(step(&a, 5) == AVOID_LIMIT_TRACK && a.phase == AVOID_FOLLOW);
    scan(&a, 85, 164, 230, 4500);
    assert(step(&a, 85) == AVOID_LIMIT_TRACK);
    record(&a, PA6_SONAR_FRONT, 220, 85);
    record(&a, PA6_SONAR_FRONT, 170, 80);
    assert(step(&a, 90) == AVOID_LIMIT_TRACK && !a.obstacle_count);
    record(&a, PA6_SONAR_FRONT, 230, 165);
    assert(step(&a, 165) == AVOID_DRIVE && a.obstacle_count == 1);
    assert(step(&a, 346) == AVOID_BRAKE);
    assert(step(&a, 1846) == AVOID_BRAKE && a.fault == AVOID_SONAR_FAULT);
    scan(&a, 1851, 800, 800, 800);
    assert(step(&a, 1851) == AVOID_BRAKE && a.phase == AVOID_STOPPED);

    obstacle_avoidance_reset(&a);
    scan(&a, 0, 160, 800, 800);
    assert(step(&a, 0) == AVOID_LIMIT_TRACK);
    scan(&a, 300, 160, 800, 800);
    assert(step(&a, 300) == AVOID_LIMIT_TRACK);
    scan(&a, 460, 160, 800, 800);
    assert(step(&a, 460) == AVOID_DRIVE);
    scan(&a, 500, 800, 0, 800);
    assert(step(&a, 500) == AVOID_BRAKE && a.missing);

    /* A single close echo beats median filtering, including below 55 mm. */
    obstacle_avoidance_reset(&a);
    for (uint32_t t = 0; t < 240; t += 80) scan(&a, t, 800, 800, 800);
    scan(&a, 240, 800, 45, 800);
    assert(step(&a, 240) == AVOID_BRAKE && a.obstacle_count == 1);
    scan(&a, 320, 800, 800, 800);
    assert(step(&a, 320) == AVOID_BRAKE);
    scan(&a, 690, 800, 800, 800);
    assert(step(&a, 690) == AVOID_DRIVE && a.obstacle_count == 1);
}

static void test_no_space_and_rollover(void)
{
    for (unsigned n = 1; n <= 3; n += 2) {
        const uint32_t start = UINT32_MAX - 500;
        ObstacleAvoidance a = { .obstacle_count = (uint16_t)(n - 1) };
        for (unsigned t = 0; t <= 2100; t += 100) {
            scan(&a, start + t, n == 1 ? 80 : 800, 200, n == 3 ? 80 : 800);
            assert(step(&a, start + t) == AVOID_BRAKE);
            assert(a.obstacle_count == n && a.side == (n == 1 ? -1 : 1));
        }
        assert(a.phase == AVOID_STOPPED && a.fault == AVOID_NO_SPACE);
    }
}

static void test_rearm(void)
{
    ObstacleAvoidance a = { .side = -1, .post_bypass = true, .obstacle_count = 1 };
    for (unsigned t = 100; t <= 1100; t += 100) {
        scan(&a, t, 800, 800, (t == 200 || t == 300 || t == 600) ? 800 : 140);
        assert(obstacle_avoidance_step(&a, t, 180, 180, &centered).action == AVOID_LIMIT_TRACK);
        assert(a.obstacle_count == 1 && a.post_bypass);
    }
    scan(&a, 1200, 800, 800, 800);
    assert(obstacle_avoidance_step(&a, 1200, 180, 180, &centered).action == AVOID_LIMIT_TRACK);
    scan(&a, 1300, 800, 800, 800);
    assert(obstacle_avoidance_step(&a, 1300, 180, 180, &centered).action == AVOID_USE_TRACK);
    scan(&a, 1400, 140, 800, 800);
    assert(obstacle_avoidance_step(&a, 1400, 190, 190, &centered).action == AVOID_DRIVE);
    assert(a.obstacle_count == 2 && a.side == 1);

    /* Clear samples alone must not unlock while still next to the object. */
    a = (ObstacleAvoidance){ .side = 1, .post_bypass = true, .obstacle_count = 3 };
    for (unsigned t = 100; t <= 600; t += 100) {
        scan(&a, t, 800, 800, 800);
        assert(obstacle_avoidance_step(&a, t, 119, 119, &centered).action == AVOID_LIMIT_TRACK);
    }
    assert(obstacle_avoidance_step(&a, 605, 120, 120, &centered).action == AVOID_USE_TRACK);
    assert(!a.post_bypass && a.obstacle_count == 3);
}

static void test_guard_and_timeout(void)
{
    ObstacleAvoidance a = { .phase = AVOID_TURN_OUT, .side = -1, .obstacle_count = 1 };
    scan(&a, 5, 800, 180, 800);
    AvoidanceCommand cmd = obstacle_avoidance_step(&a, 5, 0, 110, &white);
    assert(!cmd.left_pwm && cmd.right_pwm && a.phase == AVOID_TURN_OUT);
    scan(&a, 10, 800, 450, 150);
    cmd = obstacle_avoidance_step(&a, 10, 0, 180, &white);
    assert(cmd.left_pwm == cmd.right_pwm && cmd.left_pwm > 0 && a.phase == AVOID_PASS);
    for (unsigned t = 15; t <= 315; t += 5) {
        int d = 160 + (int)(t - 15) / 5;
        scan(&a, t, 800, 450, 150);
        cmd = obstacle_avoidance_step(&a, t, d, d + 180, &white);
        assert(a.phase == AVOID_TURN_IN && cmd.action == AVOID_DRIVE);
        if (t < 315) assert(cmd.left_pwm == cmd.right_pwm);
    }
    assert(cmd.left_pwm > cmd.right_pwm && a.guard_ms == 300 && a.guard_twice == 120);
    scan(&a, 320, 800, 800, 800);
    cmd = obstacle_avoidance_step(&a, 320, 800, 620, &white);
    assert(a.phase == AVOID_REJOIN && cmd.left_pwm == cmd.right_pwm);
    scan(&a, 2820, 800, 800, 800);
    assert(obstacle_avoidance_step(&a, 2820, 810, 630, &white).action == AVOID_BRAKE);
    assert(a.phase == AVOID_STOPPED && a.fault == AVOID_LINE_TIMEOUT);

    a = (ObstacleAvoidance){ .phase = AVOID_PERP_RETRY, .side = 1, .obstacle_count = 3 };
    scan(&a, 10, 800, 800, 800);
    obstacle_avoidance_step(&a, 10, 925, 0, &white);
    assert(a.phase == AVOID_CREEP && a.attempts == 1);
    obstacle_avoidance_step(&a, 15, 965, 40, &white);
    assert(a.phase == AVOID_PERP_RETRY);
    assert(obstacle_avoidance_step(&a, 20, 1890, 40, &white).action == AVOID_BRAKE);
    assert(a.fault == AVOID_LINE_TIMEOUT && a.obstacle_count == 3);
}

/* Left/right mirror images, 71 mm sensor overhang, 12 mm pitch.
 * The original outside-of-bend case has a 420 mm radius and a faster
 * left wheel. The point probe is retained alongside the physical array. */
static void simulate(int side, double radius, int width, double bias, double approach, uint32_t close_until)
{
    ObstacleAvoidance a = { .obstacle_count = side == -1 ? 0 : 2 };
    LineFollowConfig config = line_follow_default_config(false, true);
    LineFollowState state = {0};
    double x = 0, y = 0, theta = 0, l = 0, r = 0;
    const double deg = 3.141592653589793 / 180.0;
    if (approach) {
        ++a.obstacle_count;
        a.phase = AVOID_REJOIN;
        a.side = (int8_t)side;
        a.left_line = true;
        x = side * 110.0;
        theta = -side * approach * deg;
        a.entry_yaw_mm = -(int64_t)lround(theta * 147);
    }
    scan(&a, 0, 800, 190, 800);
    bool saw_retry = false;
    double max_out = 0;
    for (uint32_t now = 5; now <= 21000; now += 5) {
        if (now % 80 == 0 || (approach && now == 5)) {
            const bool close = now < close_until;
            scan(&a, now, side > 0 && close ? 145 : 800, 800, side < 0 && close ? 145 : 800);
        }
        uint8_t mask = 0;
        for (int i = 0; i < 8; ++i) {
            const double offset = 12.0 * i - 42.0;
            const double sx = x + 71.0 * sin(theta) + offset * cos(theta);
            const double sy = y + 71.0 * cos(theta) - offset * sin(theta);
            const double error = radius ? hypot(sx + side * radius, sy) - radius : sx;
            if (fabs(error) <= width / 2.0 && (!radius || sy > 120 || side * sx < -40))
                mask |= (uint8_t)(1u << i);
        }
        if (!width) {
            const double sx = x + 80.0 * sin(theta);
            const double sy = y + 80.0 * cos(theta);
            const bool hit = fabs(hypot(sx + side * radius, sy) - radius) <= 22 &&
                             (sy > 120 || side * sx < -40);
            mask = hit ? 0x18 : 0;
        }
        LineFollowResult line = line_follow_step(&state, &config, (uint8_t)~mask, now);
        const AvoidanceCommand cmd = obstacle_avoidance_step(
            &a, now, (int32_t)lround(l), (int32_t)lround(r), &line);
        assert_no_reverse(&cmd);
        assert(a.phase != AVOID_STOPPED && a.side == side);
        assert(a.obstacle_count == (side == -1 ? 1 : 3));
        if (a.phase == AVOID_PERP_RETRY) saw_retry = true;
        if (cmd.action == AVOID_RESUME_TRACK) {
            assert(a.phase == AVOID_FOLLOW && y > 0.0);
            assert((mask & 0x81u) == 0 && (mask & 0x3cu) != 0);
            if (!radius) assert(fabs(theta) < 30.0 * deg);
            if (approach >= 70) assert(saw_retry);
            if (!approach) assert(max_out >= 140);
            return;
        }
        if (cmd.action == AVOID_DRIVE) {
            const double dl = 0.0055 * (1.0 + bias) * cmd.left_pwm;
            const double dr = 0.0055 * cmd.right_pwm;
            const double ds = (dl + dr) / 2.0;
            const double dt = (dl - dr) / 147.0;
            theta += dt / 2.0;
            x += ds * sin(theta);
            y += ds * cos(theta);
            theta += dt / 2.0;
            l += dl;
            r += dr;
            if (side * x > max_out) max_out = side * x;
        }
    }
    assert(0);
}

int main(void)
{
    test_selection();
    test_confirmation_and_faults();
    test_no_space_and_rollover();
    test_rearm();
    test_guard_and_timeout();
    for (int side = -1; side <= 1; side += 2) {
        simulate(side, 420, 0, 0.2, 0, 0);
        for (int width = 20; width <= 22; ++width) {
            for (int b = -2; b <= 2; ++b) {
                const double bias = b * 0.1;
                simulate(side, 0, width, bias, 0, 0);
                simulate(side, 420, width, bias, 0, 0);
                for (int angle = 60; angle <= 90; angle += 5)
                    simulate(side, 0, width, bias, angle, 0);
                for (unsigned ms = 400; ms <= 1600; ms += 100)
                    simulate(side, 0, width, bias, 0, ms);
            }
        }
    }
    puts("PASS direct avoidance, ordinal rules, protections and 662 kinematic cases");
    return 0;
}
