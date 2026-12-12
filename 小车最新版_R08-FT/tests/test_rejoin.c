/* Exercise the actual gray decoder and obstacle state machine together. */
#include <assert.h>
#include <stdio.h>
#include "obstacle_avoidance.h"

typedef struct {
    ObstacleAvoidance a;
    LineFollowState line;
    uint32_t now;
    int32_t left, right;
} Run;

static Run start(AvoidancePhase phase, int side)
{
    Run r = { .a = { .phase = phase, .phase_ms = 10, .left_line = true,
                      .entry_left_mm = 3, .entry_right_mm = 2, .orbit_arc_twice_mm = 340 },
              .now = 100, .left = 20, .right = 20 };
    r.a.side = (int8_t)side;
    r.a.pose_left_mm = r.left;
    r.a.pose_right_mm = r.right;
    r.a.target_yaw_scaled = side * 10000;
    return r;
}

static AvoidanceCommand sample(Run *r, uint8_t mask, int dl, int dr, unsigned ms, unsigned front)
{
    r->now += ms;
    r->left += dl;
    r->right += dr;
    for (unsigned i = 0; i < 3; ++i) {
        Pa6SonarReading reading = {(Pa6SonarSensor)i, PA6_SONAR_ECHO,
                                    (uint16_t)(i == PA6_SONAR_FRONT ? front : 900u), r->now};
        obstacle_avoidance_record(&r->a, &reading);
    }
    LineFollowConfig config = line_follow_default_config(false, true);
    config.search_timeout_ms = 0;
    LineFollowResult line = line_follow_step(&r->line, &config, (uint8_t)~mask, r->now);
    assert(line.black_mask == mask);
    return obstacle_avoidance_step(&r->a, r->now, r->left, r->right, &line);
}

static AvoidanceCommand tick(Run *r, uint8_t mask, int mm)
{
    return sample(r, mask, mm, mm, 5, 900);
}

static Run verifying(AvoidancePhase phase, int side)
{
    Run r = start(phase, side);
    if (phase == AVOID_PASS) r.a.entry_yaw_mm = -side * 12;
    for (int k = 0; k < 5; ++k) {
        tick(&r, 0x18, 0);
        assert(r.a.phase == (k == 4 ? AVOID_VERIFY : phase));
    }
    return r;
}

static void test_split_and_jump(void)
{
    for (unsigned mask = 0; mask <= 255; ++mask) {
        unsigned runs = 0;
        for (unsigned i = 0; i < 8; ++i) {
            if ((mask >> i & 1u) && (!i || !(mask >> (i - 1) & 1u))) ++runs;
        }
        assert(line_mask_split((uint8_t)mask) == (runs > 1));
        if (runs <= 1) continue;
        Run r = start(AVOID_REJOIN, 1);
        tick(&r, 0x18, 0);
        for (int k = 0; k < 6; ++k) tick(&r, (uint8_t)mask, 0);
        assert(r.a.phase == AVOID_REJOIN && r.a.check.blanked && !r.a.contact_frames);
    }
    Run r = start(AVOID_REJOIN, 1);
    tick(&r, 0x5a, 0);
    for (int i = 0; i < 7; ++i) tick(&r, 0x18, 0);
    tick(&r, 0x58, 0); /* Another stroke extends blanking. */
    for (int i = 0; i < 8; ++i) tick(&r, 0x18, 0);
    assert(r.a.check.blanked && !r.a.centered_frames);
    tick(&r, 0x08, 0);
    assert(!r.a.check.blanked && r.a.centered_frames == 1);
    for (int i = 0; i < 10; ++i) {
        sample(&r, 0x08, 0, 0, 0, 900);
        assert(r.a.centered_frames == 1);
    }
    for (int i = 0; i < 10; ++i) tick(&r, i % 2 ? 0x04 : 0x20, 0);
    assert(r.a.phase == AVOID_REJOIN && r.a.centered_frames == 1);
    for (int i = 0; i < 5; ++i) tick(&r, 0x08, 0);
    assert(r.a.phase == AVOID_VERIFY);
    for (int i = 0; i < 30; ++i) tick(&r, 0x08, 1);
    assert(r.a.phase == AVOID_FOLLOW);
}

static void test_rollback(void)
{
    for (int side = -1; side <= 1; side += 2) {
        for (int k = 0; k < 2; ++k) {
            const AvoidancePhase phase = k ? AVOID_PASS : AVOID_REJOIN;
            Run r = verifying(phase, side);
            const int64_t target = r.a.target_yaw_scaled;
            const int64_t arc = r.a.orbit_arc_twice_mm;
            tick(&r, 0x18, 2);
            assert(tick(&r, 0x58, 1).action == AVOID_BRAKE);
            assert(r.a.phase == phase && r.a.phase_ms == 10 && r.a.side == side);
            assert(r.a.entry_left_mm == 3 && r.a.entry_right_mm == 2);
            assert(r.a.target_yaw_scaled == target && r.a.orbit_arc_twice_mm == arc + 6);
            assert(!r.a.post_bypass && r.a.check.blanked);
            assert(tick(&r, 0x18, 0).action == AVOID_DRIVE && r.a.phase == phase);
        }
    }
    Run r = start(AVOID_REJOIN, 1);
    tick(&r, 1, 1);
    tick(&r, 3, 1);
    assert(r.a.phase == AVOID_ALIGN);
    tick(&r, 0x52, 1);
    assert(r.a.phase == AVOID_REJOIN && r.a.phase_ms == 10 && r.a.check.blanked);
}

static void test_distance(void)
{
    for (int gaps = 0; gaps <= 5; ++gaps) {
        Run r = verifying(AVOID_REJOIN, -1);
        for (int i = 0; i < 25; ++i) tick(&r, 0x18, 0);
        assert(!r.a.check.travel_twice && r.a.phase == AVOID_VERIFY);
        for (int i = 1; i <= 30; ++i) {
            AvoidanceCommand cmd = tick(&r, i <= gaps ? 0 : 0x18, 1);
            if (i < 30) {
                assert(cmd.action == AVOID_DRIVE && cmd.left_pwm <= 180 && cmd.right_pwm <= 180);
            } else if (gaps <= 4) {
                assert(cmd.action == AVOID_RESUME_TRACK && r.a.post_bypass);
            } else {
                assert(cmd.action == AVOID_BRAKE && r.a.phase == AVOID_REJOIN);
            }
        }
    }
    Run r = verifying(AVOID_REJOIN, 1);
    for (int i = 0; i < 6; ++i) tick(&r, 0, 1);
    assert(r.a.phase == AVOID_REJOIN);
    r = verifying(AVOID_REJOIN, 1);
    for (int i = 0; i <= 16; ++i) tick(&r, 0, 0);
    assert(r.a.phase == AVOID_REJOIN);
    r = verifying(AVOID_REJOIN, 1);
    assert(sample(&r, 0x18, 1, 1, 5, 50).action == AVOID_BRAKE);
    assert(r.a.phase == AVOID_REJOIN);
    r = verifying(AVOID_REJOIN, 1);
    assert(sample(&r, 0x18, 1, 1, 20, 900).action == AVOID_BRAKE);
    assert(r.a.phase == AVOID_REJOIN);
    r = verifying(AVOID_REJOIN, 1);
    tick(&r, 0x18, -1);
    assert(r.a.phase == AVOID_REJOIN);
    r = verifying(AVOID_REJOIN, 1);
    for (int i = 0; i < 30; ++i) sample(&r, 0x18, 0, 2, 5, 900);
    assert(r.a.phase == AVOID_REJOIN);
}

static void test_transverse(void)
{
    for (int n = 0; n < 3; ++n) {
        Run r = start(AVOID_REJOIN, -1);
        r.a.entry_yaw_mm = -210;
        const int width = n == 0 ? 5 : n == 1 ? 22 : 50;
        for (int i = 0; i < width; ++i) tick(&r, 0xff, 1);
        assert(r.a.phase == AVOID_REJOIN);
        tick(&r, 0, 1);
        assert(r.a.phase == (width == 22 ? AVOID_ALIGN : AVOID_REJOIN));
    }
}

int main(void)
{
    test_split_and_jump();
    test_rollback();
    test_distance();
    test_transverse();
    return 0;
}
