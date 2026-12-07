#include "../src/obstacle_avoidance.h"

#include <assert.h>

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

static void test_detour(int side, bool recover)
{
    ObstacleAvoidance avoidance = {0};
    for (uint32_t now = 5u; now <= 185u; now += 90u) {
        scan(&avoidance, now, side < 0 ? 4500u : 220u, 200u, side > 0 ? 4500u : 220u);
        (void)step(&avoidance, now);
    }
    assert(avoidance.phase == AVOID_CHECK);
    scan(&avoidance, 230u, side < 0 ? 4500u : 220u, 200u, side > 0 ? 4500u : 220u);
    assert(step(&avoidance, 230u) == AVOID_BRAKE && avoidance.phase == AVOID_TURN_OUT);
    assert(avoidance.side == side);

    const AvoidanceCommand turn = obstacle_avoidance_step(&avoidance, 235u, 0, 0, &centered);
    assert(turn.action == AVOID_DRIVE && side * turn.left_pwm > 0 && side * turn.right_pwm < 0);
    const int32_t outward = side * 54;
    assert(obstacle_avoidance_step(&avoidance, 240u, outward, -outward, &white).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_SHIFT_OUT);
    for (uint32_t now = 245u; now <= 255u; now += 5u) {
        assert(obstacle_avoidance_step(&avoidance, now, outward + 15, -outward + 15, &white)
               .action == AVOID_DRIVE);
    }
    assert(avoidance.left_line);
    assert(obstacle_avoidance_step(&avoidance, 260u, 270 + outward, 270 - outward, &white)
           .action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_ALIGN);
    assert(obstacle_avoidance_step(&avoidance, 265u, 270, 270, &white).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_PASS);
    const int32_t remaining = avoidance.pass_mm - (int32_t)(avoidance.forward_scaled / 2000);
    const int32_t after = 270 + remaining;
    const AvoidanceCommand pass =
        obstacle_avoidance_step(&avoidance, 270u, after - 1, after - 1, &centered);
    assert(pass.action == AVOID_DRIVE && pass.left_pwm == 215 && pass.right_pwm == 215);
    scan(&avoidance, 271u, 4500u, 4500u, 4500u);
    const AvoidanceCommand fast =
        obstacle_avoidance_step(&avoidance, 271u, after - 1, after - 1, &centered);
    assert(fast.action == AVOID_DRIVE && fast.left_pwm == 260 && fast.right_pwm == 260);
    assert(obstacle_avoidance_step(&avoidance, 275u, after, after, &white).action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_TURN_IN);
    const int32_t inward = -side * 35;
    assert(obstacle_avoidance_step(&avoidance, 280u, after + inward, after - inward, &white)
           .action == AVOID_BRAKE);
    assert(avoidance.phase == AVOID_REJOIN);
    scan(&avoidance, 285u, 4500u, 4500u, 4500u);

    const int32_t l = after + inward + 300;
    const int32_t r = after - inward + 300;
    for (uint32_t now = 285u; now <= 305u; now += 5u) {
        assert(obstacle_avoidance_step(&avoidance, now, l, r, &wide).action == AVOID_DRIVE);
    }
    assert(avoidance.centered_frames == 0u);
    if (!recover) {
        assert(obstacle_avoidance_step(&avoidance, 310u, l + 130, r + 130, &white).action == AVOID_BRAKE);
        assert(avoidance.phase == AVOID_STOPPED && avoidance.fault == AVOID_LINE_TIMEOUT);
        return;
    }

    for (uint32_t now = 310u; now <= 325u; now += 5u) {
        assert(obstacle_avoidance_step(&avoidance, now, l, r, &centered).action == AVOID_DRIVE);
        (void)obstacle_avoidance_step(&avoidance, now, l, r, &centered);
        assert(avoidance.phase == AVOID_REJOIN);
    }
    assert(obstacle_avoidance_step(&avoidance, 330u, l, r, &centered).action == AVOID_RESUME_TRACK);
    assert(avoidance.phase == AVOID_FOLLOW);
}

static void prepare_turn(ObstacleAvoidance *avoidance, uint16_t front_mm)
{
    scan(avoidance, 5u, 800u, 300u, 210u);
    assert(step(avoidance, 5u) == AVOID_LIMIT_TRACK);
    scan(avoidance, 95u, 800u, 300u, 210u);
    assert(step(avoidance, 95u) == AVOID_BRAKE);
    scan(avoidance, 230u, 800u, front_mm, 210u);
    assert(step(avoidance, 230u) == AVOID_BRAKE && avoidance->phase == AVOID_TURN_OUT);
}

static int32_t simulate_turn_radius(uint16_t front_mm)
{
    ObstacleAvoidance avoidance = {0};
    prepare_turn(&avoidance, front_mm);
    int32_t left_um = 0;
    int32_t right_um = 0;
    for (uint32_t now = 235u; now < 2000u; now += 5u) {
        if (now % 90u == 0u) {
            scan(&avoidance, now, 800u, front_mm, 210u);
        }
        const AvoidanceCommand command =
            obstacle_avoidance_step(&avoidance, now, left_um / 1000, right_um / 1000, &white);
        if (avoidance.phase == AVOID_SHIFT_OUT) {
            assert(right_um - left_um >= 101000);
            const int32_t actual_radius = 147 * (right_um + left_um) / (2 * (right_um - left_um));
            const int64_t lateral_at_turn_end = -avoidance.lateral_scaled;
            assert((actual_radius == 0) == (lateral_at_turn_end == 0));
            assert(lateral_at_turn_end < 180 * 2000);
            return actual_radius;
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
    assert(simulate_turn_radius(200u) == 0);
    assert(simulate_turn_radius(280u) == 73);
    const int32_t open_radius = simulate_turn_radius(390u);
    assert(open_radius >= 280 && open_radius <= 320);

    ObstacleAvoidance avoidance = {0};
    prepare_turn(&avoidance, 390u);
    AvoidanceCommand command = obstacle_avoidance_step(&avoidance, 235u, 0, 0, &white);
    assert(command.action == AVOID_DRIVE && command.left_pwm > 0);
    record(&avoidance, PA6_SONAR_FRONT, 280u, 240u);
    command = obstacle_avoidance_step(&avoidance, 240u, 0, 3, &white);
    assert(command.action == AVOID_DRIVE && command.left_pwm == 0 && command.right_pwm > 0);
    record(&avoidance, PA6_SONAR_FRONT, 800u, 245u);
    command = obstacle_avoidance_step(&avoidance, 245u, 0, 6, &white);
    assert(command.left_pwm == 0); /* A longer echo during yaw cannot widen the arc. */
    record(&avoidance, PA6_SONAR_FRONT, 110u, 250u);
    assert(obstacle_avoidance_step(&avoidance, 250u, 0, 8, &white).action == AVOID_BRAKE);
}

int main(void)
{
    test_confirmation_and_faults();
    test_no_space_and_rollover();
    test_detour(-1, true);
    test_detour(1, true);
    test_detour(1, false);
    test_adaptive_radius();
}
