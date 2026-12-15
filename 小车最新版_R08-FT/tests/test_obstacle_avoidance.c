#include "../src/obstacle_avoidance.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static const LineFollowResult centered = {
    .status = LINE_FOLLOW_TRACKING, .black_mask = 0x18u
};
static const LineFollowResult white = { .status = LINE_FOLLOW_LOST };
static const LineFollowResult wide = {
    .status = LINE_FOLLOW_AMBIGUOUS, .black_mask = 0xffu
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

static AvoidanceAction step(ObstacleAvoidance *avoidance, uint32_t now)
{
    return obstacle_avoidance_step(avoidance, now, 0, 0, &centered).action;
}

static void assert_no_reverse(const AvoidanceCommand *cmd)
{
    if (cmd->action == AVOID_DRIVE) {
        assert(!(cmd->left_pwm < 0 && cmd->right_pwm < 0));
    }
}

static void test_confirmation_and_faults(void)
{
    ObstacleAvoidance avoidance;
    obstacle_avoidance_reset(&avoidance);
    assert(step(&avoidance, 0u) == AVOID_BRAKE);
    scan(&avoidance, 5u, 4500u, 4500u, 4500u);
    assert(step(&avoidance, 5u) == AVOID_USE_TRACK);

    record(&avoidance, PA6_SONAR_FRONT, 272u, 6u);
    assert(step(&avoidance, 6u) == AVOID_LIMIT_TRACK && avoidance.phase == AVOID_FOLLOW);
    record(&avoidance, PA6_SONAR_FRONT, 248u, 8u);
    assert(step(&avoidance, 8u) == AVOID_LIMIT_TRACK && avoidance.phase == AVOID_FOLLOW);

    record(&avoidance, PA6_SONAR_FRONT, 220u, 10u);
    const AvoidanceCommand slow_cmd = obstacle_avoidance_step(&avoidance, 10u, 0, 0, &centered);
    assert(slow_cmd.action == AVOID_LIMIT_TRACK && slow_cmd.track_pwm_limit == 220u);
    record(&avoidance, PA6_SONAR_FRONT, 220u, 10u); /* Same echo. */
    record(&avoidance, PA6_SONAR_FRONT, 220u, 9u);  /* Stale callback. */
    assert(step(&avoidance, 15u) == AVOID_LIMIT_TRACK);
    record(&avoidance, PA6_SONAR_FRONT, 220u, 100u);
    assert(step(&avoidance, 100u) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);
    assert(step(&avoidance, 225u) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);

    /* Release requires two fresh reads beyond the hysteresis band. */
    scan(&avoidance, 230u, 4500u, 265u, 4500u);
    assert(avoidance.ranges[PA6_SONAR_FRONT].blocked);
    scan(&avoidance, 320u, 4500u, 4500u, 4500u);
    assert(avoidance.ranges[PA6_SONAR_FRONT].blocked);
    assert(step(&avoidance, 320u) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);
    scan(&avoidance, 410u, 4500u, 4500u, 4500u);
    assert(!avoidance.ranges[PA6_SONAR_FRONT].blocked);
    assert(step(&avoidance, 410u) == AVOID_BRAKE && avoidance.phase == AVOID_FOLLOW);
    assert(step(&avoidance, 415u) == AVOID_USE_TRACK);

    /* Single reading <= 200 mm triggers immediate braking without waiting for a second frame. */
    record(&avoidance, PA6_SONAR_FRONT, 195u, 420u);
    assert(step(&avoidance, 420u) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);

    obstacle_avoidance_reset(&avoidance);
    scan(&avoidance, 5u, 4500u, 4500u, 4500u);
    record(&avoidance, PA6_SONAR_RIGHT, 0u, 10u);
    assert(step(&avoidance, 10u) == AVOID_BRAKE);
    scan(&avoidance, 180u, 4500u, 4500u, 4500u);
    assert(step(&avoidance, 180u) == AVOID_USE_TRACK);
    assert(step(&avoidance, 441u) == AVOID_BRAKE);
    assert(step(&avoidance, 1941u) == AVOID_BRAKE && avoidance.fault == AVOID_SONAR_FAULT);
    scan(&avoidance, 1945u, 4500u, 4500u, 4500u);
    assert(step(&avoidance, 1945u) == AVOID_BRAKE && avoidance.phase == AVOID_STOPPED);
}

static void test_no_space_and_rollover(void)
{
    ObstacleAvoidance avoidance = {0};
    const uint32_t start = UINT32_MAX - 40u;
    scan(&avoidance, start, 145u, 80u, 145u);
    assert(step(&avoidance, start) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);
    for (uint32_t elapsed = 100u; elapsed <= 2100u; elapsed += 100u) {
        scan(&avoidance, start + elapsed, 145u, 300u, 145u);
        assert(step(&avoidance, start + elapsed) == AVOID_BRAKE);
    }
    assert(avoidance.phase == AVOID_STOPPED && avoidance.fault == AVOID_NO_SPACE);
}

static void test_curve_bias_selection(void)
{
    /* Turning left on a left curve: even if right is slightly more open, prefer left (inside). */
    ObstacleAvoidance avoidance = {0};
    int32_t l = 0, r = 0;
    uint32_t now = 5u;
    for (unsigned i = 0; i < 40u; ++i, now += 20u) {
        scan(&avoidance, now, 800u, 800u, 1000u);
        l += 4;
        r += 8; /* Left turn: right wheel travels further than left wheel. */
        assert(obstacle_avoidance_step(&avoidance, now, l, r, &centered).action == AVOID_USE_TRACK);
    }
    scan(&avoidance, now, 600u, 110u, 1000u);
    assert(obstacle_avoidance_step(&avoidance, now, l, r, &centered).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_CHECK);
    now += 150u;
    scan(&avoidance, now, 600u, 110u, 1000u);
    assert(obstacle_avoidance_step(&avoidance, now, l, r, &centered).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_TURN_OUT && avoidance.side == -1);

    /* Turning right on a right curve: prefer right (inside) when both sides are free and too close to scan. */
    obstacle_avoidance_reset(&avoidance);
    l = r = 0;
    now = 5u;
    for (unsigned i = 0; i < 40u; ++i, now += 20u) {
        scan(&avoidance, now, 1000u, 800u, 800u);
        l += 8;
        r += 4; /* Right turn. */
        assert(obstacle_avoidance_step(&avoidance, now, l, r, &centered).action == AVOID_USE_TRACK);
    }
    scan(&avoidance, now, 1000u, 110u, 600u);
    assert(obstacle_avoidance_step(&avoidance, now, l, r, &centered).action == AVOID_BRAKE);
    now += 150u;
    scan(&avoidance, now, 1000u, 110u, 600u);
    assert(obstacle_avoidance_step(&avoidance, now, l, r, &centered).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_TURN_OUT && avoidance.side == 1);

    /* Conflicting transient gray bias must not override a significantly wider open side. */
    obstacle_avoidance_reset(&avoidance);
    scan(&avoidance, 5u, 320u, 110u, 850u);
    assert(step(&avoidance, 5u) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);
    avoidance.curve_bias = 350;
    avoidance.line_bias = -300;
    scan(&avoidance, 155u, 320u, 110u, 850u);
    assert(step(&avoidance, 155u) == AVOID_BRAKE && avoidance.phase == AVOID_TURN_OUT);
    assert(avoidance.side == 1);
}

static LineFollowResult make_line_result(uint8_t mask);

static void test_left_curve_forced_right_bypass(unsigned tape_mm)
{
    /*
     * 2D kinematic simulation:
     * Track is a sharp 90-degree LEFT turn of radius R_track = 420 mm centered at (-420, 0).
     * Car starts at (0, 0) heading +Y (theta = 0, facing north).
     * Obstacle sits ahead along the curve, AND left side is blocked so car MUST bypass RIGHT
     * (outside of the left curve) with a 20% left/right motor speed asymmetry.
     * Verify the continuous inward arc curves back across the left-turning track and resumes!
     */
    ObstacleAvoidance avoidance = {0};
    double x = 0.0, y = 0.0, theta = 0.0; /* theta > 0 = turned right (CW), < 0 = turned left (CCW). */
    double left_mm = 0.0, right_mm = 0.0;
    uint32_t now = 5u;

    /* Trigger obstacle with LEFT blocked (200 mm) and RIGHT open (800 mm). */
    scan(&avoidance, now, 200u, 190u, 800u);
    assert(obstacle_avoidance_step(&avoidance, now, 0, 0, &centered).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_CHECK);
    now += 150u;
    scan(&avoidance, now, 200u, 190u, 800u);
    assert(obstacle_avoidance_step(&avoidance, now, 0, 0, &centered).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_TURN_OUT && avoidance.side == 1);

    bool resumed = false;
    for (unsigned step_i = 0; step_i < 2000u; ++step_i) {
        now += 5u;
        if (now % 100u == 0u) {
            /* Obstacle near (0, 220): once car passes y > 260 or x > 140, inner (left) sonar clears. */
            const uint16_t left_sonar = (y < 280.0 && x < 200.0 && avoidance.phase == AVOID_PASS)
                                        ? 190u : 800u;
            scan(&avoidance, now, left_sonar, 800u, 800u);
        }

        LineFollowResult line_in;
        if (tape_mm == 0u) {
            /* Keep the original point-sensor regression as a separate case. */
            const double nose_x = x + 80.0 * sin(theta);
            const double nose_y = y + 80.0 * cos(theta);
            const double dist_center = hypot(nose_x - (-420.0), nose_y - 0.0);
            const bool on_track = (fabs(dist_center - 420.0) <= 22.0) &&
                                  (nose_y > 120.0 || nose_x < -40.0);
            line_in = on_track ? centered : white;
        } else {
            uint8_t mask = 0;
            for (unsigned ch = 0; ch < 8; ++ch) {
                const double offset = 12.0 * ch - 42.0;
                const double sx = x + 71.0 * sin(theta) + offset * cos(theta);
                const double sy = y + 71.0 * cos(theta) - offset * sin(theta);
                if ((sy > 120.0 || sx < -40.0) && fabs(hypot(sx + 420.0, sy) - 420.0) <= tape_mm / 2.0)
                    mask |= (uint8_t)(1u << ch);
            }
            line_in = make_line_result(mask);
        }

        const AvoidanceCommand cmd = obstacle_avoidance_step(
            &avoidance, now, (int32_t)lround(left_mm), (int32_t)lround(right_mm), &line_in);
        assert_no_reverse(&cmd);
        assert(avoidance.phase != AVOID_STOPPED);
        if (cmd.action == AVOID_RESUME_TRACK) {
            resumed = true;
            break;
        }
        if (cmd.action == AVOID_DRIVE) {
            /* Include 20% left/right motor asymmetry (like the real V18 hardware!). */
            const double dl = 0.0066 * (double)cmd.left_pwm;
            const double dr = 0.0055 * (double)cmd.right_pwm;
            const double ds = 0.5 * (dl + dr);
            const double dtheta = (dl - dr) / 147.0;
            theta += 0.5 * dtheta;
            x += ds * sin(theta);
            y += ds * cos(theta);
            theta += 0.5 * dtheta;
            left_mm += dl;
            right_mm += dr;
        }
    }
    assert(resumed && avoidance.phase == AVOID_FOLLOW);
}

static void test_detour_and_timeout(int side, bool recover)
{
    ObstacleAvoidance avoidance = {0};
    for (uint32_t now = 5u; now <= 185u; now += 90u) {
        scan(&avoidance, now, side < 0 ? 4500u : 150u, 250u, side > 0 ? 4500u : 150u);
        (void)step(&avoidance, now);
    }
    assert(avoidance.phase == AVOID_CHECK);
    scan(&avoidance, 230u, side < 0 ? 4500u : 150u, 200u, side > 0 ? 4500u : 150u);
    assert(step(&avoidance, 230u) == AVOID_BRAKE && avoidance.phase == AVOID_TURN_OUT);
    assert(avoidance.side == side);

    /* Progressive small initial turn-out (~28 deg -> ~71 mm yaw -> +-36 mm per wheel). */
    const AvoidanceCommand turn = obstacle_avoidance_step(&avoidance, 235u, 0, 0, &centered);
    assert(turn.action == AVOID_DRIVE && side * turn.left_pwm > 0 && side * turn.right_pwm < 0);
    assert_no_reverse(&turn);
    const int32_t outward = side * 36;
    assert(obstacle_avoidance_step(&avoidance, 240u, outward, -outward, &white).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_SHIFT_OUT);

    /* Short slow creep (>= 80 mm) while leaving line. */
    uint32_t now = 240u;
    int32_t l_mm = outward;
    int32_t r_mm = -outward;
    for (unsigned i = 0u; i < 4u; ++i) {
        now += 5u;
        l_mm += 25;
        r_mm += 25;
        const AvoidanceCommand cmd = obstacle_avoidance_step(&avoidance, now, l_mm, r_mm, &white);
        if (avoidance.phase == AVOID_PASS) {
            assert(cmd.action == AVOID_BRAKE);
            break;
        }
        assert(cmd.action == AVOID_DRIVE);
        assert_no_reverse(&cmd);
    }
    assert(avoidance.left_line && avoidance.phase == AVOID_PASS);

    /* Drive along clear inner sonar until smooth transition to AVOID_REJOIN. */
    for (unsigned i = 0u; i < 300u && avoidance.phase == AVOID_PASS; ++i) {
        now += 5u;
        scan(&avoidance, now, 4500u, 4500u, 4500u);
        const AvoidanceCommand cmd = obstacle_avoidance_step(&avoidance, now, l_mm, r_mm, &white);
        assert_no_reverse(&cmd);
        assert(cmd.action == AVOID_DRIVE);
        l_mm += cmd.left_pwm / 50;
        r_mm += cmd.right_pwm / 50;
    }
    assert(avoidance.phase == AVOID_REJOIN);

    /* All-black 0xff must NOT trigger rejoin or contact. */
    for (unsigned i = 0u; i < 5u; ++i) {
        now += 5u;
        l_mm += 20;
        r_mm += 20;
        assert(obstacle_avoidance_step(&avoidance, now, l_mm, r_mm, &wide).action == AVOID_DRIVE);
    }
    assert(avoidance.centered_frames == 0u && avoidance.contact_frames == 0u);

    if (!recover) {
        now += 5u;
        assert(obstacle_avoidance_step(&avoidance, now, l_mm + 950, r_mm + 950, &white)
               .action == AVOID_DRIVE);
        assert(avoidance.phase == AVOID_REJOIN);
        now += 5u;
        assert(obstacle_avoidance_step(&avoidance, now, l_mm + 1550, r_mm + 1550, &white)
               .action == AVOID_BRAKE);
        assert(avoidance.phase == AVOID_RESCUE && !avoidance.check.grace);
        now += 5u;
        assert(obstacle_avoidance_step(&avoidance, now, l_mm + 1550, r_mm + 1550, &white)
               .action == AVOID_REQUEST_VISION);
        now += 5000u;
        scan(&avoidance, now, 4500u, 4500u, 4500u);
        assert(obstacle_avoidance_step(&avoidance, now, l_mm + 1550, r_mm + 1550, &white)
               .action == AVOID_REQUEST_VISION);
        assert(avoidance.phase == AVOID_RESCUE && avoidance.fault == AVOID_NO_FAULT);
        return;
    }

    /* Centering alone is provisional. Let 45 ms brake settle + 30 mm roll prove a stripe. */
    l_mm = r_mm = (l_mm + r_mm) / 2;
    for (int i = 0; i <= 42; ++i) {
        now += 5u;
        scan(&avoidance, now, 4500u, 4500u, 4500u);
        const AvoidanceCommand cmd = obstacle_avoidance_step(
            &avoidance, now, l_mm + i, r_mm + i, &centered);
        if (i < 4) {
            assert(cmd.action == AVOID_DRIVE && avoidance.centered_frames == i + 1);
        } else if (i < 42) {
            assert(avoidance.phase == AVOID_VERIFY);
            assert(cmd.action == ((i == 4 || i < 13) ? AVOID_BRAKE : AVOID_DRIVE));
            assert(cmd.left_pwm <= 220 && cmd.right_pwm <= 220);
        } else {
            assert(cmd.action == AVOID_RESUME_TRACK);
        }
    }
    assert(avoidance.phase == AVOID_FOLLOW);
}

static int8_t run_scan_case(uint16_t lf_mm, uint16_t rf_mm, uint16_t l_side_mm,
                            uint16_t r_side_mm, uint8_t left_scan_mask)
{
    ObstacleAvoidance avoidance = {0};
    int32_t l_mm = 0;
    int32_t r_mm = 0;
    uint32_t now = 5u;

    scan(&avoidance, now, l_side_mm, 190u, r_side_mm);
    assert(obstacle_avoidance_step(&avoidance, now, l_mm, r_mm, &centered).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_CHECK);
    now += 150u;
    scan(&avoidance, now, l_side_mm, 260u, r_side_mm);
    assert(obstacle_avoidance_step(&avoidance, now, l_mm, r_mm, &centered).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_SCAN);

    bool saw_left_pivot = false;
    bool saw_right_pivot = false;
    for (unsigned i = 0u; i < 450u; ++i) {
        now += 5u;
        const int32_t yaw_mm = l_mm - r_mm;
        if (yaw_mm <= -115) {
            saw_left_pivot = true;
        }
        if (yaw_mm >= 115) {
            saw_right_pivot = true;
        }
        const uint16_t front_mm = yaw_mm <= -35 ? lf_mm : (yaw_mm >= 35 ? rf_mm : 260u);
        scan(&avoidance, now, l_side_mm, front_mm, r_side_mm);
        LineFollowResult line_in = white;
        if (left_scan_mask != 0u && yaw_mm <= -20) {
            line_in = (LineFollowResult){
                .status = LINE_FOLLOW_TRACKING,
                .black_mask = left_scan_mask,
            };
        }
        const AvoidanceCommand cmd = obstacle_avoidance_step(&avoidance, now, l_mm, r_mm, &line_in);
        if (avoidance.phase == AVOID_TURN_OUT) {
            assert(cmd.action == AVOID_BRAKE);
            assert(saw_left_pivot && saw_right_pivot);
            assert(yaw_mm >= -6 && yaw_mm <= 6);
            return avoidance.side;
        }
        assert(avoidance.phase == AVOID_SCAN);
        if (cmd.action == AVOID_DRIVE) {
            assert_no_reverse(&cmd);
            l_mm += cmd.left_pwm > 0 ? 2 : (cmd.left_pwm < 0 ? -2 : 0);
            r_mm += cmd.right_pwm > 0 ? 2 : (cmd.right_pwm < 0 ? -2 : 0);
        }
    }
    assert(false);
    return 0;
}

static void test_in_place_scan_and_return_to_origin(void)
{
    /* Case A: Obstacle sits slightly right (rf=260, lf=800) -> bypass LEFT (-1) away from obstacle. */
    assert(run_scan_case(800u, 260u, 600u, 600u, 0u) == -1);

    /* Case B: Obstacle sits slightly left (lf=260, rf=800) -> bypass RIGHT (+1) away from obstacle. */
    assert(run_scan_case(260u, 800u, 600u, 600u, 0u) == 1);

    /* Case C: Symmetric front readings + gray line hint left during left scan -> select LEFT (-1). */
    assert(run_scan_case(800u, 800u, 600u, 600u, 0x03u) == -1);
}

static void test_post_bypass_ignores_same_obstacle_then_rearms(void)
{
    ObstacleAvoidance avoidance = {0};
    for (uint32_t now = 5u; now <= 185u; now += 90u) {
        scan(&avoidance, now, 4500u, 250u, 150u);
        (void)step(&avoidance, now);
    }
    assert(avoidance.phase == AVOID_CHECK);
    scan(&avoidance, 230u, 4500u, 200u, 150u);
    assert(step(&avoidance, 230u) == AVOID_BRAKE && avoidance.phase == AVOID_TURN_OUT);
    assert(avoidance.side == -1);

    const int32_t outward = -36;
    assert(obstacle_avoidance_step(&avoidance, 235u, outward, -outward, &white).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_SHIFT_OUT);
    uint32_t now = 235u;
    int32_t l_mm = outward;
    int32_t r_mm = -outward;
    for (unsigned i = 0u; i < 4u; ++i) {
        now += 5u;
        l_mm += 25;
        r_mm += 25;
        (void)obstacle_avoidance_step(&avoidance, now, l_mm, r_mm, &white);
        if (avoidance.phase == AVOID_PASS) {
            break;
        }
    }
    assert(avoidance.left_line && avoidance.phase == AVOID_PASS);

    for (unsigned i = 0u; i < 300u && avoidance.phase == AVOID_PASS; ++i) {
        now += 5u;
        scan(&avoidance, now, 4500u, 4500u, 4500u);
        const AvoidanceCommand cmd = obstacle_avoidance_step(&avoidance, now, l_mm, r_mm, &white);
        l_mm += cmd.left_pwm / 50;
        r_mm += cmd.right_pwm / 50;
    }
    assert(avoidance.phase == AVOID_REJOIN);

    const int32_t base = (l_mm + r_mm) / 2;
    for (int f = 0; f <= 42; ++f) {
        now += 5u;
        scan(&avoidance, now, 4500u, 4500u, 4500u);
        const AvoidanceCommand c =
            obstacle_avoidance_step(&avoidance, now, base + f, base + f, &centered);
        if (f < 42) assert(c.action != AVOID_RESUME_TRACK);
        else assert(c.action == AVOID_RESUME_TRACK);
    }
    assert(avoidance.phase == AVOID_FOLLOW && avoidance.post_bypass);
    const int32_t rejoin_l = base + 42;
    const int32_t rejoin_r = base + 42;

    /* First 250 mm after rejoin: soft-handoff speed limit (220), old obstacle side (RIGHT=190) ignored. */
    now += 40u;
    scan(&avoidance, now, 4500u, 4500u, 190u);
    assert(obstacle_avoidance_step(&avoidance, now, rejoin_l + 55, rejoin_r + 55, &centered)
           .action == AVOID_LIMIT_TRACK);
    now += 40u;
    scan(&avoidance, now, 4500u, 4500u, 190u);
    assert(obstacle_avoidance_step(&avoidance, now, rejoin_l + 260, rejoin_r + 260, &centered)
           .action == AVOID_USE_TRACK);
    assert(avoidance.phase == AVOID_FOLLOW && avoidance.post_bypass);

    /* At 500 mm while R is still 180 mm (<= 200 mm), wait for old-side clear before re-arming. */
    now += 40u;
    scan(&avoidance, now, 4500u, 4500u, 180u);
    assert(obstacle_avoidance_step(&avoidance, now, rejoin_l + 500, rejoin_r + 500, &centered)
           .action == AVOID_USE_TRACK);
    assert(avoidance.phase == AVOID_FOLLOW && avoidance.post_bypass);

    /* Once old side confirms clear (2 readings > 275 mm) past 120 mm, post_bypass re-arms early. */
    now += 40u;
    scan(&avoidance, now, 4500u, 4500u, 4500u);
    (void)obstacle_avoidance_step(&avoidance, now, rejoin_l + 510, rejoin_r + 510, &centered);
    now += 40u;
    scan(&avoidance, now, 4500u, 4500u, 4500u);
    assert(obstacle_avoidance_step(&avoidance, now, rejoin_l + 520, rejoin_r + 520, &centered)
           .action == AVOID_USE_TRACK);
    assert(avoidance.phase == AVOID_FOLLOW && !avoidance.post_bypass);

    /* A subsequent obstacle on side or front now triggers AVOID_CHECK normally. */
    now += 40u;
    scan(&avoidance, now, 4500u, 4500u, 150u);
    assert(obstacle_avoidance_step(&avoidance, now, rejoin_l + 530, rejoin_r + 530, &centered)
           .action == AVOID_LIMIT_TRACK);
    now += 40u;
    scan(&avoidance, now, 4500u, 4500u, 150u);
    assert(obstacle_avoidance_step(&avoidance, now, rejoin_l + 540, rejoin_r + 540, &centered)
           .action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_CHECK);
}

static void test_close_left_and_right_obstacles_never_freeze(void)
{
    /* 1. Close LEFT obstacle (L = 85 mm <= 110 mm) with left-curve bias: must turn RIGHT (side == 1),
     * pivot in place, and continue escaping without freezing. */
    ObstacleAvoidance avoidance = {0};
    scan(&avoidance, 5u, 85u, 500u, 800u);
    assert(step(&avoidance, 5u) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);
    avoidance.curve_bias = -500;
    avoidance.line_bias = -300;
    scan(&avoidance, 150u, 85u, 500u, 800u);
    assert(step(&avoidance, 150u) == AVOID_BRAKE && avoidance.phase == AVOID_TURN_OUT);
    assert(avoidance.side == 1);

    const AvoidanceCommand pivot_right = obstacle_avoidance_step(&avoidance, 155u, 0, 0, &white);
    assert(pivot_right.action == AVOID_DRIVE && pivot_right.left_pwm == 255 && pivot_right.right_pwm == -255);
    assert(obstacle_avoidance_step(&avoidance, 160u, 90, -90, &white).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_SHIFT_OUT);
    assert(obstacle_avoidance_step(&avoidance, 165u, 99, -81, &white).action == AVOID_DRIVE);

    /* 2. Close RIGHT obstacle (R = 85 mm <= 110 mm) with right-curve bias: must turn LEFT (side == -1). */
    obstacle_avoidance_reset(&avoidance);
    scan(&avoidance, 5u, 800u, 500u, 85u);
    assert(step(&avoidance, 5u) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);
    avoidance.curve_bias = 500;
    avoidance.line_bias = 300;
    scan(&avoidance, 150u, 800u, 500u, 85u);
    assert(step(&avoidance, 150u) == AVOID_BRAKE && avoidance.phase == AVOID_TURN_OUT);
    assert(avoidance.side == -1);
    const AvoidanceCommand pivot_left = obstacle_avoidance_step(&avoidance, 155u, 0, 0, &white);
    assert(pivot_left.action == AVOID_DRIVE && pivot_left.left_pwm == -255 && pivot_left.right_pwm == 255);

    /* 3. Close FRONT obstacle (F = 85 mm < 115 mm): skips scan, pivots in place immediately. */
    obstacle_avoidance_reset(&avoidance);
    scan(&avoidance, 5u, 800u, 85u, 600u);
    assert(step(&avoidance, 5u) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);
    scan(&avoidance, 150u, 800u, 85u, 600u);
    assert(step(&avoidance, 150u) == AVOID_BRAKE && avoidance.phase == AVOID_TURN_OUT);
    assert(avoidance.side == -1);
    const AvoidanceCommand pivot_front = obstacle_avoidance_step(&avoidance, 155u, 0, 0, &white);
    assert(pivot_front.action == AVOID_DRIVE && pivot_front.left_pwm == -255 && pivot_front.right_pwm == 255);
}

static LineFollowResult make_line_result(uint8_t mask)
{
    LineFollowResult r = { .status = LINE_FOLLOW_LOST, .black_mask = mask };
    if (mask == 0u) {
        return r;
    }
    int count = 0;
    int first = -1;
    int last = -1;
    int total_mm = 0;
    for (int ch = 0; ch < 8; ++ch) {
        if ((mask & (1u << ch)) != 0u) {
            if (first < 0) {
                first = ch;
            }
            last = ch;
            total_mm += -42 + 12 * ch;
            ++count;
        }
    }
    if (count > 4 || count != last - first + 1) {
        r.status = LINE_FOLLOW_AMBIGUOUS;
        return r;
    }
    r.status = LINE_FOLLOW_TRACKING;
    r.error_mm = (float)total_mm / (float)count;
    return r;
}

static void test_steep_reentry_aligns_before_resuming_and_rejects_dark_floor(double tape_width_mm)
{
    /* 1. Steep +70 deg re-entry after a LEFT bypass (side == -1) with 8-channel sensor bar
     * (CH1..CH8 at s=-42..+42 mm, 71 mm ahead of axle, over 20 or 22 mm tape along x = 0). */
    ObstacleAvoidance avoidance = {0};
    avoidance.phase = AVOID_REJOIN;
    avoidance.side = -1;
    avoidance.left_line = true;
    avoidance.entry_yaw_mm = 0;
    avoidance.entry_left_mm = 0;
    avoidance.entry_right_mm = 0;
    avoidance.pose_left_mm = 90;
    avoidance.pose_right_mm = -90;
    avoidance.target_yaw_scaled = 180 * 1000; /* +70 deg heading (~180 mm wheel diff). */

    const double pi = 3.14159265358979323846;
    const double sensor_ahead_mm = 71.0; /* Measured axle-to-line distance. */
    double x = -110.0;
    double y = 0.0;
    double theta = 70.0 * pi / 180.0;
    double left_mm = 90.0;
    double right_mm = -90.0;
    uint32_t now = 5u;
    bool entered_align = false;
    bool resumed = false;

    for (unsigned step_i = 0u; step_i < 600u; ++step_i) {
        now += 5u;
        scan(&avoidance, now, 4500u, 4500u, 4500u);
        uint8_t mask = 0u;
        for (int ch = 0; ch < 8; ++ch) {
            const double offset = -42.0 + 12.0 * (double)ch;
            const double sx = x + sensor_ahead_mm * sin(theta) + offset * cos(theta);
            if (fabs(sx) <= tape_width_mm / 2.0) {
                mask |= (uint8_t)(1u << ch);
            }
        }
        const LineFollowResult line_in = make_line_result(mask);
        const AvoidanceCommand cmd = obstacle_avoidance_step(
            &avoidance, now, (int32_t)lround(left_mm), (int32_t)lround(right_mm), &line_in);
        assert_no_reverse(&cmd);
        if (avoidance.phase == AVOID_ALIGN) {
            entered_align = true;
        }
        assert(avoidance.phase != AVOID_STOPPED);
        if (cmd.action == AVOID_RESUME_TRACK) {
            assert(entered_align);
            assert((mask & 0x81u) == 0u && (mask & 0x3Cu) != 0u);
            assert(fabs(theta) < 0.53); /* Straightened from +70 deg to < 30 deg before exiting avoidance. */
            resumed = true;
            break;
        }
        if (cmd.action == AVOID_DRIVE) {
            const double dl = 0.006 * (double)cmd.left_pwm;
            const double dr = 0.006 * (double)cmd.right_pwm;
            const double ds = 0.5 * (dl + dr);
            const double dtheta = (dl - dr) / 147.0;
            theta += 0.5 * dtheta;
            x += ds * sin(theta);
            y += ds * cos(theta);
            theta += 0.5 * dtheta;
            left_mm += dl;
            right_mm += dr;
        }
    }
    assert(entered_align && resumed && y > 0.0 && avoidance.phase == AVOID_FOLLOW);

    /* 2. Off-mat dark floor (0xFF) after hitting edge 0x80 must be rejected back to AVOID_REJOIN without stopping. */
    obstacle_avoidance_reset(&avoidance);
    avoidance.phase = AVOID_REJOIN;
    avoidance.side = -1;
    avoidance.left_line = true;
    scan(&avoidance, 5u, 4500u, 4500u, 4500u);
    const LineFollowResult edge = make_line_result(0x80u);
    assert(obstacle_avoidance_step(&avoidance, 10u, 0, 0, &edge).action == AVOID_DRIVE);
    assert(obstacle_avoidance_step(&avoidance, 15u, 2, 2, &edge).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_ALIGN);

    now = 15u;
    int32_t dist = 2;
    bool rejected_to_rejoin = false;
    for (unsigned i = 0u; i < 40u; ++i) {
        now += 5u;
        dist += 3;
        scan(&avoidance, now, 4500u, 4500u, 4500u);
        const AvoidanceCommand cmd = obstacle_avoidance_step(&avoidance, now, dist, dist, &wide);
        assert_no_reverse(&cmd);
        assert(cmd.action != AVOID_RESUME_TRACK && avoidance.phase != AVOID_STOPPED);
        if (avoidance.phase == AVOID_REJOIN) {
            rejected_to_rejoin = true;
            break;
        }
    }
    assert(rejected_to_rejoin && avoidance.dark_floor_retries == 1u);
}

static void test_median3_never_delays_emergency_brake(void)
{
    /* After 3 clear readings, a single 56 mm reading must brake immediately without 160 ms median3 lag. */
    ObstacleAvoidance avoidance = {0};
    uint32_t now = 10u;
    for (int k = 0; k < 3; ++k, now += 40u) {
        scan(&avoidance, now, 1000u, 1000u, 1000u);
    }
    assert(step(&avoidance, now) == AVOID_USE_TRACK);

    now += 40u;
    record(&avoidance, PA6_SONAR_FRONT, 56u, now);
    assert(step(&avoidance, now) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);

    /* Single noisy 250 mm echo only slows; if next echo is clear, it does NOT enter AVOID_CHECK. */
    obstacle_avoidance_reset(&avoidance);
    now = 10u;
    for (int k = 0; k < 3; ++k, now += 40u) {
        scan(&avoidance, now, 1000u, 1000u, 1000u);
    }
    now += 40u;
    record(&avoidance, PA6_SONAR_FRONT, 250u, now);
    assert(step(&avoidance, now) == AVOID_LIMIT_TRACK);
    now += 80u;
    record(&avoidance, PA6_SONAR_FRONT, 1000u, now);
    assert(step(&avoidance, now) == AVOID_USE_TRACK && avoidance.phase == AVOID_FOLLOW);
}

static void test_face_hug_escapes_without_reversing(void)
{
    /* Reproduce 2026-12-09 blackbox #2: F = 37 mm <= HARD_CONTACT_MM (50 mm), L = 1109 mm, R = CLR.
     * Rules forbid reversing; car must escape via in-place pivot without AVOID_NO_SPACE or reversing. */
    ObstacleAvoidance avoidance = {0};
    scan(&avoidance, 10u, 1109u, 37u, 4500u);
    assert(step(&avoidance, 10u) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);
    scan(&avoidance, 160u, 1109u, 37u, 4500u);
    assert(step(&avoidance, 160u) == AVOID_BRAKE && avoidance.phase == AVOID_TURN_OUT);
    assert(avoidance.side == 1);

    int32_t l_mm = 0, r_mm = 0;
    uint32_t now = 160u;
    bool reached_pass = false;
    for (unsigned i = 0u; i < 200u; ++i) {
        now += 5u;
        const uint16_t f_sim = (l_mm - r_mm) >= 120 ? 4500u : 37u;
        scan(&avoidance, now, 1109u, f_sim, 4500u);
        const AvoidanceCommand cmd = obstacle_avoidance_step(&avoidance, now, l_mm, r_mm, &white);
        assert_no_reverse(&cmd);
        assert(avoidance.phase != AVOID_STOPPED);
        if (avoidance.phase == AVOID_PASS) {
            reached_pass = true;
            break;
        }
        if (cmd.action == AVOID_DRIVE) {
            l_mm += cmd.left_pwm > 100 ? 2 : (cmd.left_pwm < -100 ? -2 : 0);
            r_mm += cmd.right_pwm > 100 ? 2 : (cmd.right_pwm < -100 ? -2 : 0);
        }
    }
    assert(reached_pass);
}

static void test_progressive_small_angle_expands_dynamically_for_wide_obstacle(void)
{
    /* F = 240 mm starts with small ~28 deg turn-out (target ~71 mm), then dynamically expands past 45 deg
     * during SHIFT_OUT / PASS if a wide obstacle still blocks the front-inner corner. */
    ObstacleAvoidance avoidance = {0};
    scan(&avoidance, 10u, 135u, 240u, 1000u);
    assert(step(&avoidance, 10u) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);
    scan(&avoidance, 160u, 135u, 240u, 1000u);
    assert(step(&avoidance, 160u) == AVOID_BRAKE && avoidance.phase == AVOID_TURN_OUT);
    assert(avoidance.side == 1);
    assert(avoidance.target_yaw_scaled == 71 * 1000);

    int32_t l_mm = 0, r_mm = 0;
    uint32_t now = 160u;
    while (avoidance.phase == AVOID_TURN_OUT) {
        now += 5u;
        const AvoidanceCommand cmd = obstacle_avoidance_step(&avoidance, now, l_mm, r_mm, &white);
        assert_no_reverse(&cmd);
        if (cmd.action == AVOID_DRIVE) {
            l_mm += 2;
            r_mm -= 2;
        }
    }
    assert(avoidance.phase == AVOID_SHIFT_OUT);
    assert((l_mm - r_mm) >= 65 && (l_mm - r_mm) <= 78); /* Small ~28 deg initial angle! */

    /* Wide obstacle triggers front < 240 -> dynamic outward expansion past 45 deg (yaw > 115 mm). */
    for (unsigned i = 0u; i < 60u && (l_mm - r_mm) < 120; ++i) {
        now += 5u;
        scan(&avoidance, now, 150u, 155u, 1000u);
        const AvoidanceCommand cmd = obstacle_avoidance_step(&avoidance, now, l_mm, r_mm, &white);
        assert_no_reverse(&cmd);
        assert(avoidance.phase != AVOID_STOPPED);
        if (cmd.action == AVOID_DRIVE) {
            l_mm += cmd.left_pwm >= 200 ? 2 : (cmd.left_pwm <= -200 ? -2 : 1);
            r_mm += cmd.right_pwm >= 200 ? 2 : (cmd.right_pwm <= -200 ? -2 : 1);
        }
    }
    assert((l_mm - r_mm) >= 115);
}

static void test_post_bypass_directional_suppression(void)
{
    /* Bypassed RIGHT (side = +1) -> old obstacle is LEFT, opposite/new side is RIGHT.
     * Post-bypass suppresses regular triggers ONLY on LEFT, while keeping FRONT, RIGHT,
     * and emergency <= 95 mm on LEFT active from 0 mm. */
    ObstacleAvoidance avoidance = {0};
    avoidance.phase = AVOID_FOLLOW;
    avoidance.side = 1;
    avoidance.post_bypass = true;
    avoidance.entry_left_mm = 0;
    avoidance.entry_right_mm = 0;

    uint32_t now = 10u;
    for (int k = 0; k < 3; ++k, now += 40u) {
        scan(&avoidance, now, 190u, 800u, 800u);
    }
    /* Old side = 190 mm (< 230) is suppressed at 100 mm (soft-limit 220) and 350 mm (full track). */
    assert(obstacle_avoidance_step(&avoidance, now, 100, 100, &centered).action == AVOID_LIMIT_TRACK);
    now += 40u;
    scan(&avoidance, now, 190u, 800u, 800u);
    assert(obstacle_avoidance_step(&avoidance, now, 350, 350, &centered).action == AVOID_USE_TRACK);
    assert(avoidance.phase == AVOID_FOLLOW);

    /* Case A: New obstacle straight ahead (FRONT = 80 mm) at 100 mm after rejoin triggers immediately! */
    ObstacleAvoidance a_front = avoidance;
    a_front.entry_left_mm = 350;
    a_front.entry_right_mm = 350;
    now += 40u;
    scan(&a_front, now, 210u, 80u, 800u);
    assert(obstacle_avoidance_step(&a_front, now, 450, 450, &centered).action == AVOID_BRAKE);
    assert(a_front.phase == AVOID_CHECK);

    /* Case B: New obstacle on opposite side (RIGHT = 135 mm) at 100 mm & 500 mm triggers immediately! */
    ObstacleAvoidance a_opp = avoidance;
    a_opp.entry_left_mm = 350;
    a_opp.entry_right_mm = 350;
    now += 40u;
    scan(&a_opp, now, 210u, 800u, 135u);
    assert(obstacle_avoidance_step(&a_opp, now, 450, 450, &centered).action == AVOID_BRAKE);
    assert(a_opp.phase == AVOID_CHECK);

    /* Case C: Emergency <= 95 mm even on the old-obstacle side triggers AVOID_CHECK immediately! */
    ObstacleAvoidance a_emerg = avoidance;
    now += 40u;
    scan(&a_emerg, now, 90u, 800u, 800u);
    assert(obstacle_avoidance_step(&a_emerg, now, 400, 400, &centered).action == AVOID_BRAKE);
    assert(a_emerg.phase == AVOID_CHECK);
}

static void test_grazing_contact_requires_align_not_fast_handoff(void)
{
    /* 1. Frame 1 touches outer sensor (0x01, err=-42), Frame 2 catches edge (0x07, err=-30):
     * must enter AVOID_ALIGN instead of fast-handing off back to AVOID_FOLLOW! */
    ObstacleAvoidance avoidance = {0};
    scan(&avoidance, 10u, 800u, 800u, 800u);
    avoidance.phase = AVOID_REJOIN;
    avoidance.side = 1;
    avoidance.left_line = true;
    avoidance.entry_yaw_mm = 0;

    const LineFollowResult f1 = make_line_result(0x01u); /* CH1 edge only */
    const LineFollowResult f2 = make_line_result(0x07u); /* CH1..3, err=-30 mm */
    assert(obstacle_avoidance_step(&avoidance, 15u, 0, 0, &f1).action == AVOID_DRIVE);
    assert(obstacle_avoidance_step(&avoidance, 20u, 2, 2, &f2).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_ALIGN);

    /* 2. Frame 1 touches edge (0x01), Frame 2 hits center (0x18): 1 centered frame is NOT enough
     * for fast handoff; a single centered frame cannot trigger verification. */
    obstacle_avoidance_reset(&avoidance);
    scan(&avoidance, 10u, 800u, 800u, 800u);
    avoidance.phase = AVOID_REJOIN;
    avoidance.side = 1;
    avoidance.left_line = true;
    avoidance.entry_yaw_mm = 0;

    assert(obstacle_avoidance_step(&avoidance, 15u, 0, 0, &f1).action == AVOID_DRIVE);
    assert(obstacle_avoidance_step(&avoidance, 20u, 2, 2, &centered).action == AVOID_DRIVE);
    assert(avoidance.phase == AVOID_REJOIN); /* Did NOT prematurely resume on single centered frame! */
}

static void test_scan_checks_fresh_centered_side_ranges(void)
{
    ObstacleAvoidance avoidance = {
        .phase = AVOID_SCAN, .scan_stage = 4u, .pass_mm = 215u,
        .scan_left_side_mm = 4500u, .scan_right_side_mm = 4500u,
        .scan_left_front_mm = 4500u, .scan_right_front_mm = 4500u,
        .scan_line_hint = -1,
    };

    scan(&avoidance, 100u, 4500u, 4500u, 4500u);
    assert(step(&avoidance, 100u) == AVOID_BRAKE && avoidance.phase == AVOID_SCAN);
    assert(step(&avoidance, 105u) == AVOID_BRAKE && avoidance.phase == AVOID_SCAN);
    assert(step(&avoidance, 175u) == AVOID_BRAKE && avoidance.phase == AVOID_SCAN);
    scan(&avoidance, 180u, 229u, 4500u, 4500u);
    assert(step(&avoidance, 180u) == AVOID_BRAKE && avoidance.phase == AVOID_TURN_OUT);
    assert(avoidance.side == 1);

    obstacle_avoidance_reset(&avoidance);
    avoidance.phase = AVOID_SCAN;
    avoidance.scan_stage = 4u;
    avoidance.pass_mm = 215u;
    avoidance.scan_left_side_mm = 4500u;
    avoidance.scan_right_side_mm = 4500u;
    avoidance.scan_left_front_mm = 4500u;
    avoidance.scan_right_front_mm = 220u; /* Scan front alone favors the left. */
    avoidance.scan_line_hint = -1;
    scan(&avoidance, 100u, 4500u, 4500u, 4500u);
    assert(step(&avoidance, 100u) == AVOID_BRAKE && avoidance.phase == AVOID_SCAN);
    assert(step(&avoidance, 175u) == AVOID_BRAKE && avoidance.phase == AVOID_SCAN);
    scan(&avoidance, 180u, 276u, 4500u, 1180u);
    assert(step(&avoidance, 180u) == AVOID_BRAKE && avoidance.phase == AVOID_TURN_OUT);
    assert(avoidance.side == 1);
}

static void test_scan_coast_and_close_peeks(void)
{
    for (int sign = -1; sign <= 1; sign += 2) {
        ObstacleAvoidance a = {
            .phase = AVOID_SCAN, .scan_stage = 4u, .pass_mm = 193u,
            .scan_left_side_mm = 4500u, .scan_right_side_mm = 4500u,
            .scan_left_front_mm = sign < 0 ? 184u : 216u,
            .scan_right_front_mm = sign < 0 ? 216u : 184u,
            .scan_line_hint = (int8_t)sign,
        };
        scan(&a, 100, 4500, 193, 4500);
        assert(step(&a, 100) == AVOID_BRAKE);
        scan(&a, 175, sign > 0 ? 238 : 4500, 4500, sign < 0 ? 238 : 4500);
        assert(obstacle_avoidance_step(&a, 175, sign*20, -sign*20, &centered).action == AVOID_BRAKE);
        AvoidanceCommand cmd = obstacle_avoidance_step(&a, 180, sign*20, -sign*20, &centered);
        assert(cmd.action == AVOID_DRIVE && cmd.left_pwm*sign < 0 && cmd.right_pwm*sign > 0);
        assert(step(&a, 220) == AVOID_BRAKE && step(&a, 295) == AVOID_BRAKE);
        assert(a.phase == AVOID_SCAN);
        scan(&a, 310, 4500, 193, 4500);
        assert(step(&a, 310) == AVOID_BRAKE && a.phase == AVOID_TURN_OUT && a.side == -sign);
    }
}

static void test_front_disappears_before_side_echo(void)
{
    ObstacleAvoidance a = {0};
    scan(&a, 5, 4500, 486, 4500);
    assert(step(&a, 5) == AVOID_LIMIT_TRACK);
    for (unsigned i = 85; i <= 965; i += 80) {
        scan(&a, i, 4500, 4500, 4500);
        assert(step(&a, i) == AVOID_LIMIT_TRACK && a.phase == AVOID_FOLLOW);
    }
    ObstacleAvoidance clear = a;
    ObstacleAvoidance straight = a;
    assert(obstacle_avoidance_step(&straight, 970, 305, 305, &centered).action == AVOID_LIMIT_TRACK);
    assert(obstacle_avoidance_step(&straight, 975, 306, 306, &centered).action == AVOID_BRAKE);
    assert(straight.phase == AVOID_CHECK);
    scan(&straight, 1135, 4500, 4500, 4500);
    assert(step(&straight, 1135) == AVOID_BRAKE && straight.phase == AVOID_FOLLOW);
    assert(step(&straight, 1140) == AVOID_USE_TRACK);
    ObstacleAvoidance bend = a;
    assert(obstacle_avoidance_step(&bend, 970, 260, 360, &centered).action == AVOID_USE_TRACK);
    scan(&clear, 1110, 4500, 4500, 4500);
    assert(step(&clear, 1110) == AVOID_USE_TRACK);
    scan(&a, 1005, 4500, 4500, 185);
    assert(step(&a, 1005) == AVOID_BRAKE && a.phase == AVOID_CHECK);
    scan(&a, 1165, 4500, 4500, 180);
    assert(step(&a, 1165) == AVOID_BRAKE && a.phase == AVOID_TURN_OUT && a.side == -1);
}

static void test_alignment_brakes_when_line_slips_out_of_view(void)
{
    const LineFollowResult contact = make_line_result(0x80u);
    ObstacleAvoidance avoidance = { .phase = AVOID_REJOIN, .side = -1 };
    scan(&avoidance, 5u, 800u, 800u, 800u);
    assert(obstacle_avoidance_step(&avoidance, 5u, 0, 0, &contact).action == AVOID_DRIVE);
    assert(obstacle_avoidance_step(&avoidance, 10u, 0, 0, &contact).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_ALIGN);
    assert(obstacle_avoidance_step(&avoidance, 15u, 11, 11, &white).action == AVOID_DRIVE);
    assert(obstacle_avoidance_step(&avoidance, 20u, 12, 12, &white).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_REJOIN && avoidance.check.blanked);
}

static void test_intermittent_very_close_echo_delays_resume(void)
{
    ObstacleAvoidance avoidance = {0};
    scan(&avoidance, 100u, 800u, 800u, 53u);
    assert(step(&avoidance, 100u) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);
    scan(&avoidance, 280u, 800u, 800u, 4500u);
    assert(step(&avoidance, 280u) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);
    scan(&avoidance, 440u, 800u, 800u, 4500u);
    assert(step(&avoidance, 440u) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);
    scan(&avoidance, 549u, 800u, 800u, 4500u);
    assert(step(&avoidance, 549u) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);
    scan(&avoidance, 550u, 800u, 800u, 4500u);
    assert(step(&avoidance, 550u) == AVOID_BRAKE && avoidance.phase == AVOID_FOLLOW);
    assert(step(&avoidance, 555u) == AVOID_USE_TRACK);

    obstacle_avoidance_reset(&avoidance);
    scan(&avoidance, 100u, 800u, 800u, 53u);
    assert(step(&avoidance, 100u) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);
    scan(&avoidance, 280u, 800u, 800u, 4500u);
    assert(step(&avoidance, 280u) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);
    scan(&avoidance, 400u, 800u, 800u, 31u);
    assert(step(&avoidance, 400u) == AVOID_BRAKE && avoidance.phase == AVOID_TURN_OUT);
    assert(avoidance.side == -1);
}

static void test_far_side_sonar_only_slows_without_false_bypass(void)
{
    /* Reproduce Issue #1: L=164 mm, F=2478 mm, R=CLR must stay in AVOID_FOLLOW (AVOID_LIMIT_TRACK),
     * not enter AVOID_CHECK for a false right-side bypass. */
    ObstacleAvoidance avoidance = {0};
    uint32_t now = 10u;
    for (int k = 0; k < 4; ++k, now += 45u) {
        scan(&avoidance, now, 164u, 2478u, 4500u);
        assert(obstacle_avoidance_step(&avoidance, now, k * 10, k * 10, &centered).action == AVOID_LIMIT_TRACK);
        assert(avoidance.phase == AVOID_FOLLOW);
    }
}

static void test_close_right_obstacle_escapes_without_shift_out_deadlock(void)
{
    /* Reproduce second-to-last crash: F=CLEAR, L=1815 mm, R=41 mm -> must choose large close-escape
     * yaw (~70 deg = 179 mm) instead of 28 deg, and when R stays <= 50 mm in AVOID_SHIFT_OUT with
     * front & left clear, must pivot/drive out to AVOID_PASS rather than deadlocking on AVOID_BRAKE. */
    ObstacleAvoidance avoidance = {0};
    scan(&avoidance, 10u, 1815u, 4500u, 41u);
    assert(step(&avoidance, 10u) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);
    scan(&avoidance, 160u, 1815u, 4500u, 41u);
    assert(step(&avoidance, 160u) == AVOID_BRAKE && avoidance.phase == AVOID_TURN_OUT);
    assert(avoidance.side == -1);
    assert(avoidance.target_yaw_scaled == -(int64_t)179 * 1000);

    int32_t l_mm = -90, r_mm = 90;
    assert(obstacle_avoidance_step(&avoidance, 165u, l_mm, r_mm, &white).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_SHIFT_OUT);

    uint32_t now = 165u;
    bool reached_pass = false;
    for (unsigned i = 0u; i < 120u; ++i) {
        now += 5u;
        scan(&avoidance, now, 1783u, 4500u, 34u);
        const AvoidanceCommand cmd = obstacle_avoidance_step(&avoidance, now, l_mm, r_mm, &white);
        assert_no_reverse(&cmd);
        if (avoidance.phase == AVOID_PASS) {
            reached_pass = true;
            break;
        }
        assert(cmd.action == AVOID_DRIVE);
        l_mm += cmd.left_pwm >= 180 ? 3 : (cmd.left_pwm <= -180 ? -3 : (cmd.left_pwm > 0 ? 1 : -1));
        r_mm += cmd.right_pwm >= 180 ? 3 : (cmd.right_pwm <= -180 ? -3 : (cmd.right_pwm > 0 ? 1 : -1));
    }
    assert(reached_pass);
}

static void test_recent_right_echo_overrides_right_curve_bias(void)
{
    /* Reproduce Run 2 (ENC=14950..15606): after a right turn (positive curve_bias),
     * right sonar briefly saw R=235 mm then bounced to CLEAR when obstacle reached front.
     * Case 1: F=110 mm with R=235 mm seen 300 ms ago -> must turn LEFT (-1), not RIGHT (+1). */
    ObstacleAvoidance avoidance = {0};
    int32_t l = 0, r = 0;
    uint32_t now = 10u;
    for (unsigned i = 0u; i < 30u; ++i, now += 20u) {
        scan(&avoidance, now, 1000u, 800u, i == 25u ? 235u : 800u);
        l += 8;
        r += 4;
        assert(obstacle_avoidance_step(&avoidance, now, l, r, &centered).action != AVOID_BRAKE);
    }
    now += 100u;
    scan(&avoidance, now, 3361u, 110u, 4500u);
    assert(obstacle_avoidance_step(&avoidance, now, l, r, &centered).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_CHECK);
    now += 150u;
    scan(&avoidance, now, 3361u, 110u, 4500u);
    assert(obstacle_avoidance_step(&avoidance, now, l, r, &centered).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_TURN_OUT && avoidance.side == -1);

    /* Case 2: F=146 mm with no recent side echo enters AVOID_SCAN instead of skipping scan. */
    obstacle_avoidance_reset(&avoidance);
    scan(&avoidance, 10u, 3361u, 146u, 4500u);
    assert(step(&avoidance, 10u) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);
    scan(&avoidance, 160u, 3361u, 146u, 4500u);
    assert(step(&avoidance, 160u) == AVOID_BRAKE && avoidance.phase == AVOID_SCAN);

    /* Case 3 (BB t=26050/27400): grazing R=273..302 mm echo + F=222 mm must still enter AVOID_SCAN
     * rather than letting curve_bias or 273 mm side reading skip the 48-deg scan. */
    obstacle_avoidance_reset(&avoidance);
    l = r = 0;
    now = 10u;
    for (unsigned i = 0u; i < 30u; ++i, now += 20u) {
        scan(&avoidance, now, 4500u, 800u, i >= 27u ? 273u : 800u);
        l += 8;
        r += 4;
        (void)obstacle_avoidance_step(&avoidance, now, l, r, &centered);
    }
    now += 40u;
    scan(&avoidance, now, 4500u, 222u, 4500u);
    assert(obstacle_avoidance_step(&avoidance, now, l, r, &centered).action == AVOID_LIMIT_TRACK);
    now += 40u;
    scan(&avoidance, now, 4500u, 222u, 4500u);
    assert(obstacle_avoidance_step(&avoidance, now, l, r, &centered).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_CHECK);
    now += 150u;
    scan(&avoidance, now, 4500u, 222u, 273u);
    assert(obstacle_avoidance_step(&avoidance, now, l, r, &centered).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_SCAN);
}

static void test_scan_cancels_false_alarm_when_all_directions_clear(void)
{
    /* Live log 141802..141811: if AVOID_SCAN starts on transient echoes and all 5 sectors
     * read clear after returning to center, it must cancel back to AVOID_FOLLOW. */
    ObstacleAvoidance avoidance = {
        .phase = AVOID_SCAN, .scan_stage = 0u, .pass_mm = 260u,
        .scan_left_side_mm = 1538u, .scan_right_side_mm = 588u,
        .scan_left_front_mm = 1434u, .scan_right_front_mm = 1434u,
    };
    int32_t l_mm = 0, r_mm = 0;
    uint32_t now = 5u;
    for (unsigned i = 0u; i < 450u; ++i) {
        now += 5u;
        scan(&avoidance, now, 1441u, 1434u, 3857u);
        const AvoidanceCommand cmd = obstacle_avoidance_step(&avoidance, now, l_mm, r_mm, &centered);
        if (avoidance.phase == AVOID_FOLLOW) {
            assert(cmd.action == AVOID_BRAKE);
            return;
        }
        assert(avoidance.phase == AVOID_SCAN);
        if (cmd.action == AVOID_DRIVE) {
            l_mm += cmd.left_pwm > 0 ? 2 : (cmd.left_pwm < 0 ? -2 : 0);
            r_mm += cmd.right_pwm > 0 ? 2 : (cmd.right_pwm < 0 ? -2 : 0);
        }
    }
    assert(false);
}

static void test_scan_uses_cross_sonar_not_rear_clutter(void)
{
    /* Live log 141805: during -48 deg left scan, right (+30 deg) sonar aims -18 deg ahead-left
     * (229 mm) while left (-30 deg) aims -78 deg off-track (180 mm clutter). Must pick RIGHT (+1). */
    ObstacleAvoidance avoidance = {
        .phase = AVOID_SCAN, .scan_stage = 0u, .pass_mm = 229u,
        .scan_left_side_mm = 650u, .scan_right_side_mm = 650u,
        .scan_left_front_mm = 650u, .scan_right_front_mm = 650u,
    };
    int32_t l_mm = 0, r_mm = 0;
    uint32_t now = 5u;
    for (unsigned i = 0u; i < 450u; ++i) {
        now += 5u;
        const int32_t yaw_mm = l_mm - r_mm;
        const uint16_t left_in = yaw_mm <= -35 ? 180u : 650u;
        const uint16_t right_in = yaw_mm <= -35 ? 229u : 650u;
        scan(&avoidance, now, left_in, 1434u, right_in);
        const AvoidanceCommand cmd = obstacle_avoidance_step(&avoidance, now, l_mm, r_mm, &white);
        if (avoidance.phase == AVOID_TURN_OUT) {
            assert(cmd.action == AVOID_BRAKE && avoidance.side == 1);
            return;
        }
        assert(avoidance.phase == AVOID_SCAN);
        if (cmd.action == AVOID_DRIVE) {
            l_mm += cmd.left_pwm > 0 ? 2 : (cmd.left_pwm < 0 ? -2 : 0);
            r_mm += cmd.right_pwm > 0 ? 2 : (cmd.right_pwm < 0 ? -2 : 0);
        }
    }
    assert(false);
}

static void test_verify_survives_align_brake_recoil_then_locks(void)
{
    /* Blackbox t=32900 & live.log 140559: entering AVOID_VERIFY after ALIGN (-245 PWM spin)
     * causes -2 mm inertia recoil on first braking ticks. Must settle cleanly and verify 30 mm. */
    ObstacleAvoidance avoidance = {
        .phase = AVOID_ALIGN, .side = -1, .align_stage = 1u,
        .pose_left_mm = 1000, .pose_right_mm = 1000,
    };
    uint32_t now = 100u;
    int32_t l = 1000, r = 1000;
    for (int k = 0; k < 10; ++k) {
        now += 5u;
        scan(&avoidance, now, 800u, 800u, 800u);
        (void)obstacle_avoidance_step(&avoidance, now, l, r, &centered);
        if (avoidance.phase == AVOID_VERIFY) {
            break;
        }
    }
    assert(avoidance.phase == AVOID_VERIFY);

    /* Simulate -2 mm reverse coasting on the first 2 ticks of 45 ms brake settle. */
    for (int k = 0; k < 8; ++k) {
        now += 5u;
        if (k < 2) {
            r -= 2;
        }
        scan(&avoidance, now, 800u, 800u, 800u);
        const AvoidanceCommand cmd = obstacle_avoidance_step(&avoidance, now, l, r, &centered);
        assert(avoidance.phase == AVOID_VERIFY && cmd.action == AVOID_BRAKE);
    }

    /* Now drive forward 30 mm with slight off-center error and verify symmetric lock onto FOLLOW. */
    const LineFollowResult slight_right = {
        .status = LINE_FOLLOW_TRACKING, .black_mask = 0x30u, .error_mm = 6.0f,
    };
    for (int k = 1; k <= 30; ++k) {
        now += 5u;
        l += 1;
        r += 1;
        scan(&avoidance, now, 800u, 800u, 800u);
        const AvoidanceCommand cmd = obstacle_avoidance_step(&avoidance, now, l, r, &slight_right);
        if (k < 30) {
            assert(avoidance.phase == AVOID_VERIFY && cmd.action == AVOID_DRIVE);
            assert(cmd.left_pwm > cmd.right_pwm && cmd.left_pwm > 220);
        } else {
            assert(cmd.action == AVOID_RESUME_TRACK && avoidance.phase == AVOID_FOLLOW);
        }
    }
}

static void test_verify_waits_for_65ms_reverse_inertia_settle(void)
{
    /* Blackbox t=27340..27390: after ALIGN left wheel was reversing at -215/-245 PWM and still
     * coasted -2 mm at 45..60 ms before stopping. Adaptive settle (up to 100 ms) must wait
     * until dl>=0 && dr>=0, then verify 30 mm onto AVOID_FOLLOW. */
    ObstacleAvoidance avoidance = {
        .phase = AVOID_ALIGN, .side = 1, .align_stage = 2u,
        .rejoin_travel_mm = 400u, .align_start_yaw_mm = 20, .align_saw_center = true,
        .pose_left_mm = 1000, .pose_right_mm = 1000,
    };
    uint32_t now = 100u;
    int32_t l = 1000, r = 1000;
    for (int k = 0; k < 8; ++k) {
        now += 5u;
        scan(&avoidance, now, 800u, 800u, 800u);
        (void)obstacle_avoidance_step(&avoidance, now, l, r, &centered);
        if (avoidance.phase == AVOID_VERIFY) {
            break;
        }
    }
    assert(avoidance.phase == AVOID_VERIFY);

    /* Coast backward -2 mm/tick for 60 ms (12 ticks < 100 ms max), then settle cleanly. */
    for (int k = 0; k < 12; ++k) {
        now += 5u;
        l -= 2;
        scan(&avoidance, now, 800u, 800u, 800u);
        const AvoidanceCommand cmd = obstacle_avoidance_step(&avoidance, now, l, r, &centered);
        assert(avoidance.phase == AVOID_VERIFY && cmd.action == AVOID_BRAKE);
    }
    for (int k = 1; k <= 30; ++k) {
        now += 5u;
        l += 1;
        r += 1;
        scan(&avoidance, now, 800u, 800u, 800u);
        const AvoidanceCommand cmd = obstacle_avoidance_step(&avoidance, now, l, r, &centered);
        if (k < 30) {
            assert(avoidance.phase == AVOID_VERIFY && cmd.action == AVOID_DRIVE);
        } else {
            assert(cmd.action == AVOID_RESUME_TRACK && avoidance.phase == AVOID_FOLLOW);
        }
    }
}

static void test_scan_retains_sweep_echo_across_specular_dwell(int8_t hint)
{
    ObstacleAvoidance a;
    obstacle_avoidance_reset(&a);
    uint32_t now = 10u;
    int32_t l = 0;
    int32_t r = 0;
    scan(&a, now, 900u, 900u, 900u);
    assert(obstacle_avoidance_step(&a, now, l, r, &centered).action == AVOID_USE_TRACK);

    now += 20u;
    scan(&a, now, 900u, 220u, 900u);
    assert(step(&a, now) == AVOID_LIMIT_TRACK && a.phase == AVOID_FOLLOW);
    now += 20u;
    scan(&a, now, 900u, 220u, 900u);
    assert(step(&a, now) == AVOID_BRAKE && a.phase == AVOID_CHECK);

    for (int i = 0; i < 4 && a.phase == AVOID_CHECK; ++i) {
        now += 40u;
        scan(&a, now, 900u, 220u, 900u);
        (void)obstacle_avoidance_step(&a, now, l, r, &centered);
    }
    assert(a.phase == AVOID_SCAN);
    a.visual_bypass = hint;

    for (int i = 0; i < 120 && a.scan_stage == 0u; ++i) {
        now += 10u;
        l -= 4;
        r += 4;
        scan(&a, now, 900u, 900u, 900u);
        (void)obstacle_avoidance_step(&a, now, l, r, &centered);
    }
    assert(a.scan_stage == 1u);

    /* Mid-dwell catches F=228, R=194 before specular drop to 65535 prior to dwell end. */
    now += 20u;
    scan(&a, now, 900u, 228u, 194u);
    (void)obstacle_avoidance_step(&a, now, l, r, &centered);
    for (int i = 0; i < 30 && a.scan_stage == 1u; ++i) {
        now += 10u;
        scan(&a, now, 900u, 65535u, 900u);
        (void)obstacle_avoidance_step(&a, now, l, r, &centered);
    }
    assert(a.scan_stage == 2u);

    for (int i = 0; i < 160 && a.scan_stage == 2u; ++i) {
        now += 10u;
        l += 4;
        r -= 4;
        const int32_t yaw = l - r;
        const uint16_t f = (yaw >= -30 && yaw <= 30) ? 234u : 65535u;
        scan(&a, now, 900u, f, 900u);
        (void)obstacle_avoidance_step(&a, now, l, r, &centered);
    }
    assert(a.scan_stage == 3u);

    now += 20u;
    scan(&a, now, 900u, 229u, 900u);
    (void)obstacle_avoidance_step(&a, now, l, r, &centered);
    for (int i = 0; i < 30 && a.scan_stage == 3u; ++i) {
        now += 10u;
        scan(&a, now, 900u, 65535u, 900u);
        (void)obstacle_avoidance_step(&a, now, l, r, &centered);
    }
    assert(a.scan_stage == 4u);

    for (int i = 0; i < 160 && a.phase == AVOID_SCAN; ++i) {
        now += 10u;
        if (a.scan_stage == 4u || a.scan_stage == 6u) {
            if (l > r) {
                l -= 3;
                r += 3;
            } else if (l < r) {
                l += 3;
                r -= 3;
            }
        }
        scan(&a, now, 900u, 65535u, 900u);
        (void)obstacle_avoidance_step(&a, now, l, r, &centered);
    }
    assert(a.phase == AVOID_TURN_OUT && a.pass_mm <= 228u);
    assert(a.visual_used == (hint != 0) && (!hint || a.side == hint));
}

static void test_approach_specular_clear_enters_scan_not_follow(void)
{
    ObstacleAvoidance a;
    obstacle_avoidance_reset(&a);
    scan(&a, 10u, 900u, 290u, 900u);
    assert(obstacle_avoidance_step(&a, 10u, 260, 0, &centered).action == AVOID_LIMIT_TRACK);
    assert(a.phase == AVOID_FOLLOW);

    /* Advance past APPROACH recheck travel while front echo drops to 65535 (specular). */
    scan(&a, 50u, 900u, 65535u, 900u);
    assert(obstacle_avoidance_step(&a, 50u, 380, 120, &centered).action == AVOID_BRAKE);
    assert(a.phase == AVOID_CHECK);

    /* 18:22:58: the echo disappears before CHECK. The same inputs
     * without a confirmed preset must still reach the ordinary scan below. */
    for (int8_t side = -1; side <= 1; side += 2) {
        ObstacleAvoidance pin = a, blocked_lane = a, live = a;
        pin.visual_bypass = blocked_lane.visual_bypass = live.visual_bypass = side;
        pin.preset_confirmed = blocked_lane.preset_confirmed = true;
        for (uint32_t t=90; t<=170; t+=40) {
            scan(&pin,t,65535,65535,65535);
            scan(&live,t,65535,65535,65535);
            scan(&blocked_lane,t,side<0?249:65535,65535,side>0?249:65535);
            (void)obstacle_avoidance_step(&pin,t,380,120,&centered);
            (void)obstacle_avoidance_step(&live,t,380,120,&centered);
            (void)obstacle_avoidance_step(&blocked_lane,t,380,120,&centered);
            if (t < 170) assert(pin.phase==AVOID_CHECK);
        }
        assert(pin.phase==AVOID_TURN_OUT && pin.side==side && pin.preset_used);
        assert(pin.entry_yaw_mm==260 && pin.pass_mm==290u);
        assert(live.phase==AVOID_SCAN && !live.preset_used);
        assert(blocked_lane.phase==AVOID_CHECK && !blocked_lane.preset_used);
    }
    for (int i = 0; i < 6 && a.phase == AVOID_CHECK; ++i) {
        const uint32_t t = 100u + (uint32_t)i * 40u;
        scan(&a, t, 900u, 65535u, 900u);
        (void)obstacle_avoidance_step(&a, t, 380, 120, &centered);
    }
    assert(a.phase == AVOID_SCAN && a.pass_mm == 290u);
    assert(a.entry_yaw_mm == 260);
}

int main(void)
{
    for (int8_t hint=-1;hint<=1;++hint) test_scan_retains_sweep_echo_across_specular_dwell(hint);
    test_approach_specular_clear_enters_scan_not_follow();
    test_verify_waits_for_65ms_reverse_inertia_settle();
    test_scan_cancels_false_alarm_when_all_directions_clear();
    test_scan_uses_cross_sonar_not_rear_clutter();
    test_verify_survives_align_brake_recoil_then_locks();
    test_recent_right_echo_overrides_right_curve_bias();
    test_close_right_obstacle_escapes_without_shift_out_deadlock();
    test_far_side_sonar_only_slows_without_false_bypass();
    test_intermittent_very_close_echo_delays_resume();
    test_scan_checks_fresh_centered_side_ranges();
    test_scan_coast_and_close_peeks();
    test_front_disappears_before_side_echo();
    test_alignment_brakes_when_line_slips_out_of_view();
    test_confirmation_and_faults();
    test_no_space_and_rollover();
    test_curve_bias_selection();
    test_left_curve_forced_right_bypass(0u);
    test_left_curve_forced_right_bypass(21u);
    test_left_curve_forced_right_bypass(22u);
    test_in_place_scan_and_return_to_origin();
    test_post_bypass_ignores_same_obstacle_then_rearms();
    test_close_left_and_right_obstacles_never_freeze();
    test_steep_reentry_aligns_before_resuming_and_rejects_dark_floor(20.0);
    test_steep_reentry_aligns_before_resuming_and_rejects_dark_floor(21.0);
    test_steep_reentry_aligns_before_resuming_and_rejects_dark_floor(22.0);
    test_detour_and_timeout(-1, true);
    test_detour_and_timeout(1, true);
    test_detour_and_timeout(1, false);
    test_median3_never_delays_emergency_brake();
    test_face_hug_escapes_without_reversing();
    test_progressive_small_angle_expands_dynamically_for_wide_obstacle();
    test_post_bypass_directional_suppression();
    test_grazing_contact_requires_align_not_fast_handoff();
    puts("All progressive curve-aware obstacle avoidance tests passed");
    return 0;
}
