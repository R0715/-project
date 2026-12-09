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

static void test_confirmation_and_faults(void)
{
    ObstacleAvoidance avoidance;
    obstacle_avoidance_reset(&avoidance);
    assert(step(&avoidance, 0u) == AVOID_BRAKE);
    scan(&avoidance, 5u, 4500u, 4500u, 4500u);
    assert(step(&avoidance, 5u) == AVOID_USE_TRACK);

    record(&avoidance, PA6_SONAR_FRONT, 310u, 10u);
    const AvoidanceCommand slow = obstacle_avoidance_step(&avoidance, 10u, 0, 0, &centered);
    assert(slow.action == AVOID_LIMIT_TRACK && slow.track_pwm_limit == 200u);
    record(&avoidance, PA6_SONAR_FRONT, 310u, 10u); /* Same echo. */
    record(&avoidance, PA6_SONAR_FRONT, 310u, 9u);  /* Stale callback. */
    assert(step(&avoidance, 15u) == AVOID_LIMIT_TRACK);
    record(&avoidance, PA6_SONAR_FRONT, 310u, 100u);
    assert(step(&avoidance, 100u) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);
    assert(step(&avoidance, 225u) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);

    /* Release requires two fresh reads beyond the hysteresis band. */
    scan(&avoidance, 230u, 4500u, 390u, 4500u);
    assert(avoidance.ranges[PA6_SONAR_FRONT].blocked);
    scan(&avoidance, 320u, 4500u, 4500u, 4500u);
    assert(avoidance.ranges[PA6_SONAR_FRONT].blocked);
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
    assert(step(&avoidance, 1141u) == AVOID_BRAKE && avoidance.fault == AVOID_SONAR_FAULT);
    scan(&avoidance, 1145u, 4500u, 4500u, 4500u);
    assert(step(&avoidance, 1145u) == AVOID_BRAKE && avoidance.phase == AVOID_STOPPED);
}

static void test_no_space_and_rollover(void)
{
    ObstacleAvoidance avoidance = {0};
    const uint32_t start = UINT32_MAX - 40u;
    scan(&avoidance, start, 210u, 80u, 210u);
    assert(step(&avoidance, start) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);
    for (uint32_t elapsed = 100u; elapsed <= 2100u; elapsed += 100u) {
        scan(&avoidance, start + elapsed, 210u, 300u, 210u);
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
    scan(&avoidance, now, 600u, 190u, 1000u);
    assert(obstacle_avoidance_step(&avoidance, now, l, r, &centered).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_CHECK);
    now += 150u;
    scan(&avoidance, now, 600u, 190u, 1000u);
    assert(obstacle_avoidance_step(&avoidance, now, l, r, &centered).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_TURN_OUT && avoidance.side == -1);

    /* Turning right on a right curve: prefer right (inside) when both sides are free. */
    obstacle_avoidance_reset(&avoidance);
    l = r = 0;
    now = 5u;
    for (unsigned i = 0; i < 40u; ++i, now += 20u) {
        scan(&avoidance, now, 1000u, 800u, 800u);
        l += 8;
        r += 4; /* Right turn. */
        assert(obstacle_avoidance_step(&avoidance, now, l, r, &centered).action == AVOID_USE_TRACK);
    }
    scan(&avoidance, now, 1000u, 190u, 600u);
    assert(obstacle_avoidance_step(&avoidance, now, l, r, &centered).action == AVOID_BRAKE);
    now += 150u;
    scan(&avoidance, now, 1000u, 190u, 600u);
    assert(obstacle_avoidance_step(&avoidance, now, l, r, &centered).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_TURN_OUT && avoidance.side == 1);
}

static void test_left_curve_forced_right_bypass(void)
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
    for (unsigned step_i = 0; step_i < 1800u; ++step_i) {
        now += 5u;
        if (now % 100u == 0u) {
            /* Obstacle near (0, 220): once car passes y > 260 or x > 140, inner (left) sonar clears. */
            const uint16_t left_sonar = (y < 280.0 && x < 200.0 && avoidance.phase == AVOID_PASS)
                                        ? 190u : 800u;
            scan(&avoidance, now, left_sonar, 800u, 800u);
        }

        /* Distance from car nose (80 mm ahead of axle) to the left-curving black line circle:
         * Circle center (-420, 0), radius 420 mm, valid for y > 80 (past the entry point). */
        const double nose_x = x + 80.0 * sin(theta);
        const double nose_y = y + 80.0 * cos(theta);
        const double dist_center = hypot(nose_x - (-420.0), nose_y - 0.0);
        const bool on_track = (fabs(dist_center - 420.0) <= 22.0) &&
                              (nose_y > 120.0 || nose_x < -40.0);
        const LineFollowResult line_in = on_track ? centered : white;

        const AvoidanceCommand cmd = obstacle_avoidance_step(
            &avoidance, now, (int32_t)lround(left_mm), (int32_t)lround(right_mm), &line_in);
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
        scan(&avoidance, now, side < 0 ? 4500u : 220u, 250u, side > 0 ? 4500u : 220u);
        (void)step(&avoidance, now);
    }
    assert(avoidance.phase == AVOID_CHECK);
    scan(&avoidance, 230u, side < 0 ? 4500u : 220u, 200u, side > 0 ? 4500u : 220u);
    assert(step(&avoidance, 230u) == AVOID_BRAKE && avoidance.phase == AVOID_TURN_OUT);
    assert(avoidance.side == side);

    /* Turn out to 55 deg (~141 mm yaw -> +-71 mm per wheel). */
    const AvoidanceCommand turn = obstacle_avoidance_step(&avoidance, 235u, 0, 0, &centered);
    assert(turn.action == AVOID_DRIVE && side * turn.left_pwm > 0 && side * turn.right_pwm < 0);
    const int32_t outward = side * 71;
    assert(obstacle_avoidance_step(&avoidance, 240u, outward, -outward, &white).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_SHIFT_OUT);

    /* Short clearance tangent (>= 110 mm) while leaving line. */
    for (uint32_t now = 245u; now <= 255u; now += 5u) {
        assert(obstacle_avoidance_step(&avoidance, now, outward + 20, -outward + 20, &white)
               .action == AVOID_DRIVE);
    }
    assert(avoidance.left_line);
    assert(obstacle_avoidance_step(&avoidance, 260u, outward + 120, -outward + 120, &white)
           .action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_PASS);

    /* Clear inner sonar and curve inward past 0 deg heading -> smooth transition to AVOID_REJOIN. */
    scan(&avoidance, 265u, 4500u, 4500u, 4500u);
    const int32_t l_zero = 260;
    const int32_t r_zero = 260;
    const AvoidanceCommand pass_cmd = obstacle_avoidance_step(&avoidance, 265u, l_zero, r_zero, &white);
    assert(pass_cmd.action == AVOID_DRIVE && avoidance.phase == AVOID_REJOIN);

    /* All-black 0xff must NOT trigger rejoin. */
    for (uint32_t now = 270u; now <= 290u; now += 5u) {
        assert(obstacle_avoidance_step(&avoidance, now, l_zero + 100, r_zero + 100, &wide)
               .action == AVOID_DRIVE);
    }
    assert(avoidance.centered_frames == 0u);

    if (!recover) {
        assert(obstacle_avoidance_step(&avoidance, 295u, l_zero + 950, r_zero + 950, &white)
               .action == AVOID_BRAKE);
        assert(avoidance.phase == AVOID_STOPPED && avoidance.fault == AVOID_LINE_TIMEOUT);
        return;
    }

    assert(obstacle_avoidance_step(&avoidance, 295u, l_zero + 110, r_zero + 110, &centered)
           .action == AVOID_DRIVE);
    (void)obstacle_avoidance_step(&avoidance, 295u, l_zero + 110, r_zero + 110, &centered);
    assert(avoidance.phase == AVOID_REJOIN);
    assert(obstacle_avoidance_step(&avoidance, 300u, l_zero + 115, r_zero + 115, &centered)
           .action == AVOID_RESUME_TRACK);
    assert(avoidance.phase == AVOID_FOLLOW);
}

static void prepare_turn(ObstacleAvoidance *avoidance, uint16_t front_mm, uint16_t right_mm)
{
    const uint16_t approach_right = right_mm <= 200u ? 250u : right_mm;
    scan(avoidance, 5u, 800u, 300u, approach_right);
    assert(step(avoidance, 5u) == AVOID_LIMIT_TRACK);
    scan(avoidance, 95u, 800u, 300u, approach_right);
    assert(step(avoidance, 95u) == AVOID_BRAKE);
    avoidance->curve_bias = -400;
    scan(avoidance, 230u, 800u, front_mm, right_mm);
    assert(step(avoidance, 230u) == AVOID_BRAKE && avoidance->phase == AVOID_TURN_OUT);
}

static int32_t simulate_turn_radius(uint16_t front_mm, uint16_t right_mm)
{
    ObstacleAvoidance avoidance = {0};
    prepare_turn(&avoidance, front_mm, right_mm);
    int32_t left_um = 0;
    int32_t right_um = 0;
    for (uint32_t now = 235u; now < 2500u; now += 5u) {
        if (now % 90u == 0u) {
            scan(&avoidance, now, 800u, front_mm, right_mm);
        }
        const AvoidanceCommand command =
            obstacle_avoidance_step(&avoidance, now, left_um / 1000, right_um / 1000, &white);
        if (avoidance.phase == AVOID_SHIFT_OUT) {
            assert(right_um - left_um >= 134000);
            return 147 * (right_um + left_um) / (2 * (right_um - left_um));
        }
        assert(command.action == AVOID_DRIVE);
        left_um += 3 * command.left_pwm;
        right_um += 3 * command.right_pwm;
    }
    assert(false);
    return -1;
}

static void test_adaptive_radius(void)
{
    assert(simulate_turn_radius(200u, 500u) == 0);
    assert(simulate_turn_radius(280u, 500u) == 73);
    /* Close obstacle on the blocked side forces an in-place pivot even when front is clear. */
    assert(simulate_turn_radius(800u, 200u) == 0);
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
    scan(&avoidance, now, l_side_mm, 290u, r_side_mm);
    assert(obstacle_avoidance_step(&avoidance, now, l_mm, r_mm, &centered).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_SCAN);

    bool saw_left_pivot = false;
    bool saw_right_pivot = false;
    for (unsigned i = 0u; i < 400u; ++i) {
        now += 5u;
        const int32_t yaw_mm = l_mm - r_mm;
        if (yaw_mm <= -40) {
            saw_left_pivot = true;
        }
        if (yaw_mm >= 40) {
            saw_right_pivot = true;
        }
        const uint16_t front_mm = yaw_mm <= -35 ? lf_mm : (yaw_mm >= 35 ? rf_mm : 290u);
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
            l_mm += cmd.left_pwm > 0 ? 2 : (cmd.left_pwm < 0 ? -2 : 0);
            r_mm += cmd.right_pwm > 0 ? 2 : (cmd.right_pwm < 0 ? -2 : 0);
        }
    }
    assert(false);
    return 0;
}

static void test_in_place_scan_and_return_to_origin(void)
{
    /* Case A: Right-curving track -> obstacle sits slightly right (+18 deg sees 260, -18 deg sees 800).
     * Car pivots left, right, returns to 0 deg, and selects RIGHT (inside of right curve). */
    assert(run_scan_case(800u, 260u, 600u, 600u, 0u) == 1);

    /* Case B: Left-curving track -> obstacle sits slightly left (-18 deg sees 260, +18 deg sees 800).
     * Car pivots left, right, returns to 0 deg, and selects LEFT (inside of left curve). */
    assert(run_scan_case(260u, 800u, 600u, 600u, 0u) == -1);

    /* Case C: Gray line detected curving left during left scan -> returns to 0 deg and selects LEFT. */
    assert(run_scan_case(800u, 800u, 600u, 600u, 0x03u) == -1);
}

static void test_post_bypass_ignores_same_obstacle_then_rearms(void)
{
    ObstacleAvoidance avoidance = {0};
    for (uint32_t now = 5u; now <= 185u; now += 90u) {
        scan(&avoidance, now, 4500u, 250u, 220u);
        (void)step(&avoidance, now);
    }
    assert(avoidance.phase == AVOID_CHECK);
    scan(&avoidance, 230u, 4500u, 200u, 220u);
    assert(step(&avoidance, 230u) == AVOID_BRAKE && avoidance.phase == AVOID_TURN_OUT);
    assert(avoidance.side == -1);

    const int32_t outward = -71;
    assert(obstacle_avoidance_step(&avoidance, 235u, outward, -outward, &white).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_SHIFT_OUT);
    for (uint32_t now = 240u; now <= 250u; now += 5u) {
        assert(obstacle_avoidance_step(&avoidance, now, outward + 20, -outward + 20, &white)
               .action == AVOID_DRIVE);
    }
    assert(avoidance.left_line);
    assert(obstacle_avoidance_step(&avoidance, 255u, outward + 120, -outward + 120, &white)
           .action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_PASS);

    scan(&avoidance, 260u, 4500u, 4500u, 4500u);
    const int32_t base_l = 260;
    const int32_t base_r = 260;
    assert(obstacle_avoidance_step(&avoidance, 260u, base_l, base_r, &white).action == AVOID_DRIVE);
    assert(avoidance.phase == AVOID_REJOIN);

    assert(obstacle_avoidance_step(&avoidance, 265u, base_l + 80, base_r + 80, &centered)
           .action == AVOID_DRIVE);
    assert(obstacle_avoidance_step(&avoidance, 270u, base_l + 90, base_r + 90, &centered)
           .action == AVOID_RESUME_TRACK);
    assert(avoidance.phase == AVOID_FOLLOW && avoidance.post_bypass);

    const int32_t rejoin_l = base_l + 90;
    const int32_t rejoin_r = base_r + 90;

    /* 55 mm after rejoin (matching blackbox t=14550) and up to 440 mm: even <= 200 mm must NOT re-trigger. */
    scan(&avoidance, 275u, 4500u, 4500u, 190u);
    assert(obstacle_avoidance_step(&avoidance, 275u, rejoin_l + 55, rejoin_r + 55, &centered)
           .action == AVOID_USE_TRACK);
    scan(&avoidance, 320u, 4500u, 4500u, 190u);
    assert(obstacle_avoidance_step(&avoidance, 320u, rejoin_l + 250, rejoin_r + 250, &centered)
           .action == AVOID_USE_TRACK);
    scan(&avoidance, 365u, 4500u, 4500u, 190u);
    assert(obstacle_avoidance_step(&avoidance, 365u, rejoin_l + 440, rejoin_r + 440, &centered)
           .action == AVOID_USE_TRACK);
    assert(avoidance.phase == AVOID_FOLLOW && avoidance.post_bypass);

    /* At 500 mm (>= 450 mm) while R is still 210 mm (<= 355 mm), wait for side clear before re-arming. */
    scan(&avoidance, 410u, 4500u, 4500u, 210u);
    assert(obstacle_avoidance_step(&avoidance, 410u, rejoin_l + 500, rejoin_r + 500, &centered)
           .action == AVOID_USE_TRACK);
    scan(&avoidance, 455u, 4500u, 4500u, 210u);
    assert(obstacle_avoidance_step(&avoidance, 455u, rejoin_l + 510, rejoin_r + 510, &centered)
           .action == AVOID_USE_TRACK);
    assert(avoidance.phase == AVOID_FOLLOW && avoidance.post_bypass);

    /* Once both side sonars are clear (> 355 mm) at >= 450 mm, post_bypass re-arms normally. */
    scan(&avoidance, 500u, 4500u, 4500u, 4500u);
    assert(obstacle_avoidance_step(&avoidance, 500u, rejoin_l + 520, rejoin_r + 520, &centered)
           .action == AVOID_USE_TRACK);
    assert(avoidance.phase == AVOID_FOLLOW && !avoidance.post_bypass);

    /* A subsequent obstacle on side or front now triggers AVOID_CHECK normally. */
    scan(&avoidance, 545u, 4500u, 4500u, 220u);
    assert(obstacle_avoidance_step(&avoidance, 545u, rejoin_l + 530, rejoin_r + 530, &centered)
           .action == AVOID_LIMIT_TRACK);
    scan(&avoidance, 590u, 4500u, 4500u, 220u);
    assert(obstacle_avoidance_step(&avoidance, 590u, rejoin_l + 540, rejoin_r + 540, &centered)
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
    assert(pivot_right.action == AVOID_DRIVE && pivot_right.left_pwm == 300 && pivot_right.right_pwm == -300);
    assert(obstacle_avoidance_step(&avoidance, 160u, 71, -71, &white).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_SHIFT_OUT);
    assert(obstacle_avoidance_step(&avoidance, 165u, 80, -62, &white).action == AVOID_DRIVE);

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
    assert(pivot_left.action == AVOID_DRIVE && pivot_left.left_pwm == -300 && pivot_left.right_pwm == 300);

    /* 3. Close FRONT obstacle (F = 85 mm <= 110 mm): skips scan, pivots in place immediately. */
    obstacle_avoidance_reset(&avoidance);
    scan(&avoidance, 5u, 800u, 85u, 600u);
    assert(step(&avoidance, 5u) == AVOID_BRAKE && avoidance.phase == AVOID_CHECK);
    scan(&avoidance, 150u, 800u, 85u, 600u);
    assert(step(&avoidance, 150u) == AVOID_BRAKE && avoidance.phase == AVOID_TURN_OUT);
    assert(avoidance.side == -1);
    const AvoidanceCommand pivot_front = obstacle_avoidance_step(&avoidance, 155u, 0, 0, &white);
    assert(pivot_front.action == AVOID_DRIVE && pivot_front.left_pwm == -300 && pivot_front.right_pwm == 300);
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
    if (count > 3 || count != last - first + 1) {
        r.status = LINE_FOLLOW_AMBIGUOUS;
        return r;
    }
    r.status = LINE_FOLLOW_TRACKING;
    r.error_mm = (float)total_mm / (float)count;
    return r;
}

static void test_steep_reentry_aligns_before_resuming_and_rejects_dark_floor(void)
{
    /* 1. Steep +70 deg re-entry after a LEFT bypass (side == -1) with 8-channel sensor bar
     * (CH1..CH8 at s=-42..+42 mm, 80 mm ahead of axle, over 22 mm tape along x = 0). */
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
            const double sx = x + 80.0 * sin(theta) + offset * cos(theta);
            if (fabs(sx) <= 11.0) {
                mask |= (uint8_t)(1u << ch);
            }
        }
        const LineFollowResult line_in = make_line_result(mask);
        const AvoidanceCommand cmd = obstacle_avoidance_step(
            &avoidance, now, (int32_t)lround(left_mm), (int32_t)lround(right_mm), &line_in);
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
        assert(cmd.action != AVOID_RESUME_TRACK && avoidance.phase != AVOID_STOPPED);
        if (avoidance.phase == AVOID_REJOIN) {
            rejected_to_rejoin = true;
            break;
        }
    }
    assert(rejected_to_rejoin && avoidance.dark_floor_retries == 1u);
}

int main(void)
{
    test_confirmation_and_faults();
    test_no_space_and_rollover();
    test_curve_bias_selection();
    test_left_curve_forced_right_bypass();
    test_in_place_scan_and_return_to_origin();
    test_post_bypass_ignores_same_obstacle_then_rearms();
    test_close_left_and_right_obstacles_never_freeze();
    test_steep_reentry_aligns_before_resuming_and_rejects_dark_floor();
    test_detour_and_timeout(-1, true);
    test_detour_and_timeout(1, true);
    test_detour_and_timeout(1, false);
    test_adaptive_radius();
    puts("All curve-aware arc-orbit obstacle avoidance tests passed");
    return 0;
}
