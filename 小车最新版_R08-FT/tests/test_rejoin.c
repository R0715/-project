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
                      .entry_left_mm = -80, .entry_right_mm = -80, .obstacle_count = 1 },
              .now = 100, .left = 20, .right = 20 };
    r.a.side = (int8_t)side;
    r.a.pose_left_mm = r.left;
    r.a.pose_right_mm = r.right;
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
        const AvoidancePhase phases[] = { AVOID_PASS, AVOID_TURN_IN, AVOID_REJOIN };
        for (int k = 0; k < 3; ++k) {
            const AvoidancePhase phase = phases[k];
            Run r = verifying(phase, side);
            tick(&r, 0x18, 2);
            assert(tick(&r, 0x58, 1).action == AVOID_BRAKE);
            assert(r.a.phase == phase && r.a.phase_ms == 10 && r.a.side == side);
            assert(r.a.entry_left_mm == -80 && r.a.entry_right_mm == -80);
            assert(r.a.obstacle_count == 1 && r.a.pose_left_mm == 23 && r.a.pose_right_mm == 23);
            assert(!r.a.post_bypass && r.a.check.blanked);
            assert(tick(&r, 0x18, 0).action == AVOID_DRIVE && r.a.phase == phase);
        }
    }
    Run r = start(AVOID_REJOIN, 1);
    tick(&r, 1, 1);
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
    for (int side = -1; side <= 1; side += 2) {
        for (int count = 4; count <= 8; ++count) {
            Run r = start(AVOID_REJOIN, side);
            uint8_t mask = (uint8_t)((1u << count) - 1);
            AvoidanceCommand cmd = tick(&r, mask, 1);
            if (count < 6) {
                assert(r.a.phase == AVOID_REJOIN);
                cmd = tick(&r, mask, 1);
            }
            assert(r.a.phase == AVOID_PERP_RETRY);
            assert(side < 0 ? (!cmd.left_pwm && cmd.right_pwm) : (cmd.left_pwm && !cmd.right_pwm));
            for (int i = 0; i < 40; ++i) tick(&r, 0xff, 1);
            assert(r.a.phase == AVOID_PERP_RETRY);
            for (int i = 0; i < 5; ++i) tick(&r, 0x18, 1);
            assert(r.a.phase == AVOID_VERIFY);
            tick(&r, 0x58, 1);
            assert(r.a.phase == AVOID_PERP_RETRY && r.a.side == side && r.a.obstacle_count == 1);
        }
    }
}

static void test_bend_handoff(void)
{
    for (int dir = -1; dir <= 1; dir += 2) {
        const uint8_t edge = dir < 0 ? 0x06u : 0x60u;
        /* First pass from a narrow lock to a short oblique stripe, then
         * towards an edge opposite to the original bypass direction. */
        Run r = verifying(AVOID_TURN_IN, -dir);
        tick(&r, 0x3c, 1);
        tick(&r, dir < 0 ? 0x3e : 0x7c, 1);
        tick(&r, 0x3c, 1);
        assert(r.a.phase == AVOID_VERIFY && r.a.check.missed_twice == 6);
        tick(&r, dir < 0 ? 0x0cu : 0x30u, 1);
        assert(tick(&r, edge, 1).action == AVOID_BRAKE);
        assert(tick(&r, edge, 0).action == AVOID_BRAKE);
        assert(r.a.phase == AVOID_VERIFY);
        AvoidanceCommand cmd = tick(&r, edge, 0);
        assert(r.a.phase == AVOID_BEND && r.a.bend_dir == dir && r.a.side == -dir);
        assert(cmd.left_pwm == (dir < 0 ? 0 : 280) && cmd.right_pwm == (dir < 0 ? 280 : 0));
        Run limit = r;
        cmd = sample(&limit, 0, dir > 0 ? 375 : 0, dir < 0 ? 375 : 0, 5, 900);
        assert(cmd.action == AVOID_BRAKE && limit.a.fault == AVOID_LINE_TIMEOUT);
        limit = r;
        for (int i = 0; i < 360; ++i) cmd = tick(&limit, 0, 0);
        assert(cmd.action == AVOID_BRAKE && limit.a.fault == AVOID_LINE_TIMEOUT);
        for (int i = 0; i < 5; ++i) tick(&r, 0x18, 1);
        assert(r.a.phase == AVOID_VERIFY && !r.a.check.travel_twice);
        Run noise = r;
        tick(&noise, 0x42, 1);
        assert(noise.a.phase == AVOID_TURN_IN && noise.a.check.blanked);
        for (int i = 0; i < 29; ++i) tick(&r, 0x18, 1);
        assert(r.a.phase == AVOID_VERIFY && r.a.obstacle_count == 1);
        assert(tick(&r, 0x18, 1).action == AVOID_RESUME_TRACK);

        r = verifying(AVOID_REJOIN, -dir);
        tick(&r, edge, 1);
        tick(&r, 0x18, 1);
        tick(&r, edge, 1);
        tick(&r, edge, 0);
        assert(r.a.phase == AVOID_VERIFY);
        const Pa6SonarReading close = {
            dir < 0 ? PA6_SONAR_LEFT : PA6_SONAR_RIGHT, PA6_SONAR_ECHO, 115, r.now + 5
        };
        obstacle_avoidance_record(&r.a, &close);
        assert(tick(&r, edge, 0).action == AVOID_BRAKE);
        assert(r.a.phase == AVOID_BEND && r.a.blocked_wait);
        assert(tick(&r, edge, 0).action == AVOID_DRIVE);
    }
    Run r = verifying(AVOID_REJOIN, -1);
    for (int i = 0; i < 6; ++i) tick(&r, 0x3c, 1);
    assert(r.a.phase == AVOID_REJOIN && !r.a.post_bypass);
    r = verifying(AVOID_REJOIN, -1);
    tick(&r, 0x80, 1); /* Impossible jump from the middle. */
    assert(r.a.phase == AVOID_REJOIN && !r.a.post_bypass);
}

int main(void)
{
    test_split_and_jump();
    test_rollback();
    test_distance();
    test_transverse();
    test_bend_handoff();
    return 0;
}
