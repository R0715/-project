/* Exercise the actual gray decoder and obstacle state machine together. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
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
    for (int k = 0; k < 9; ++k) {
        tick(&r, 0x18, 0);
        assert(r.a.phase == AVOID_VERIFY);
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
    for (int i = 0; i < 38; ++i) tick(&r, 0x08, 1);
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
            assert(r.a.target_yaw_scaled == target && r.a.orbit_arc_twice_mm == arc + 4);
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
                assert(cmd.action == AVOID_DRIVE && cmd.left_pwm <= 220 && cmd.right_pwm <= 220);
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
    tick(&r, 0x18, 1);
    tick(&r, 0x18, -2);
    assert(r.a.phase == AVOID_REJOIN);
    r = verifying(AVOID_REJOIN, 1);
    for (int i = 0; i < 30; ++i) sample(&r, 0x18, 0, 2, 5, 900);
    assert(r.a.phase == AVOID_REJOIN);
}

/* Model the 19.55 s track log: a candidate entered VERIFY near the 900 mm
 * search limit and the stripe reached CH6-7. Intermediate frames are synthetic. */
static Run late_stripe(int side, uint8_t mask)
{
    Run r = verifying(AVOID_REJOIN, side);
    r.a.check.search_left = r.left - 888;
    r.a.check.search_right = r.right - 888;
    for (int i = 0; i < 24; ++i) tick(&r, 0x18, 1);
    for (int i = 0; i < 5; ++i) tick(&r, mask, 1);
    const AvoidanceCommand cmd = tick(&r, mask, 1);
    assert(r.a.phase == AVOID_VERIFY && cmd.action == AVOID_DRIVE);
    assert(mask == 0x60 ? cmd.left_pwm > cmd.right_pwm : cmd.left_pwm < cmd.right_pwm);
    return r;
}

static void test_late_stripe(void)
{
    for (int side = -1; side <= 1; side += 2) {
        const uint8_t mask = side < 0 ? 0x60 : 0x06;
        Run r = late_stripe(side, mask);
        for (int i = 0; i < 8; ++i) tick(&r, mask, 1);
        assert(tick(&r, 0x18, 1).action == AVOID_DRIVE);
        assert(tick(&r, 0x18, 1).action == AVOID_RESUME_TRACK);
        assert(r.a.phase == AVOID_FOLLOW && r.a.post_bypass);
        assert(r.a.check.correcting && !strcmp(r.a.check.verify_exit, "OK"));

        r = late_stripe(side, mask);
        for (int i = 0; i < 19; ++i) assert(tick(&r, mask, 1).action == AVOID_DRIVE);
        assert(tick(&r, mask, 1).action == AVOID_BRAKE && r.a.phase == AVOID_REJOIN);
        assert(!strcmp(r.a.check.verify_exit, "LIMIT"));
        tick(&r, mask, 0);
        assert(r.a.phase == AVOID_REJOIN && r.a.check.grace);
        const uint32_t granted = r.a.check.grace_ms;
        for (int i = 0; i < 160 && r.a.phase == AVOID_REJOIN; ++i) tick(&r, 0, 1);
        assert(r.a.phase == AVOID_RESCUE && r.a.check.grace_ms == granted);
        assert(tick(&r, 0, 0).action == AVOID_REQUEST_VISION);
        assert(sample(&r, 0, 0, 0, 2000, 900).action == AVOID_BRAKE);
        assert(r.a.phase == AVOID_STOPPED && r.a.fault == AVOID_LINE_TIMEOUT);
    }
    const uint8_t invalid[] = {0, 0x58, 0x3c, 0x80, 0x06};
    for (unsigned i = 0; i < sizeof invalid; ++i) {
        Run r = late_stripe(-1, 0x60);
        assert(tick(&r, invalid[i], 1).action == AVOID_BRAKE && r.a.phase == AVOID_REJOIN);
    }
    Run r = late_stripe(-1, 0x60);
    assert(sample(&r, 0x60, 1, 1, 5, 50).action == AVOID_BRAKE && r.a.phase == AVOID_REJOIN);
    assert(!strcmp(r.a.check.verify_exit, "RANGE"));
    r = late_stripe(-1, 0x60);
    assert(sample(&r, 0x60, 1, 1, 20, 900).action == AVOID_BRAKE && r.a.phase == AVOID_REJOIN);
    assert(!strcmp(r.a.check.verify_exit, "INTERRUPT"));
    r = late_stripe(-1, 0x60);
    for (int i = 0; i < 40; ++i) tick(&r, 0x60, 0);
    assert(r.a.phase == AVOID_REJOIN);
    r = verifying(AVOID_REJOIN, -1);
    tick(&r, 0, 1);
    for (int i = 0; i < 29; ++i) tick(&r, 0x60, 1);
    assert(r.a.phase == AVOID_REJOIN);
    assert(!strcmp(r.a.check.verify_exit, "OFFSET"));
    r = verifying(AVOID_PASS, 1);
    for (int i = 0; i < 30; ++i) tick(&r, 0x60, 1);
    assert(r.a.phase == AVOID_PASS && !r.a.check.correcting);
    r = verifying(AVOID_REJOIN, 1);
    for (int i = 0; i < 30; ++i) sample(&r, 0x60, 0, 2, 5, 900);
    assert(r.a.phase == AVOID_REJOIN && !strcmp(r.a.check.verify_exit, "WHEEL"));
}

/* live.log 224738: VERIFY_EXIT=EDGE LR_MM=19,17 G=11000000.
 * Intermediate masks are synthetic. The curve can present either edge. */
static void test_curve_edge(void)
{
    for (int side = -1; side <= 1; side += 2) {
        for (int dir = -1; dir <= 1; dir += 2) {
            Run r = verifying(AVOID_REJOIN, side);
            const uint8_t near = dir < 0 ? 0x06 : 0x60;
            const uint8_t edge = dir < 0 ? 0x03 : 0xc0;
            for (int i = 0; i < 12; ++i) tick(&r, 0x18, 1);
            for (int i = 0; i < 5; ++i) tick(&r, near, 1);
            AvoidanceCommand cmd = sample(&r, edge, 1-dir, 1+dir, 5, 318);
            assert(r.a.phase == AVOID_VERIFY && cmd.action == AVOID_DRIVE);
            assert((cmd.left_pwm - cmd.right_pwm) * dir > 0);
            assert(cmd.left_pwm >= 0 && cmd.right_pwm >= 0);
            assert(cmd.left_pwm + cmd.right_pwm < 440);
            Run lost = r;
            assert(tick(&lost, 0, 1).action == AVOID_BRAKE);
            assert(lost.a.phase == AVOID_REJOIN);
            Run stuck = r;
            for (int i = 0; i < 40 && stuck.a.phase == AVOID_VERIFY; ++i)
                tick(&stuck, edge, 0);
            assert(stuck.a.phase == AVOID_REJOIN);
            for (int i = 0; i < 6; ++i) tick(&r, near, 1);
            for (int i = 0; i < 8 && r.a.phase == AVOID_VERIFY; ++i) tick(&r, 0x18, 1);
            assert(r.a.phase == AVOID_FOLLOW && r.a.post_bypass);
        }
    }
}

static void test_grace_and_rescue_bounds(void)
{
    Run aligning = start(AVOID_ALIGN, -1);
    aligning.a.align_stage = 1;
    aligning.a.check.search = AVOID_REJOIN;
    aligning.a.check.search_ms = 10;
    aligning.a.check.search_left = aligning.left - 910;
    aligning.a.check.search_right = aligning.right - 910;
    assert(tick(&aligning, 0, 0).action == AVOID_DRIVE);
    assert(aligning.a.phase == AVOID_ALIGN && !aligning.a.check.grace);

    Run r = start(AVOID_REJOIN, 1);
    r.a.entry_left_mm = r.left - 898;
    r.a.entry_right_mm = r.right - 898;
    tick(&r, 0x18, 1);
    tick(&r, 0x18, 1);
    assert(r.a.check.grace && r.a.phase == AVOID_REJOIN);
    const uint32_t granted = r.a.check.grace_ms;
    Run late = r;
    for (int i = 0; i < 3; ++i) tick(&late, 0x18, 1);
    assert(late.a.phase == AVOID_VERIFY);
    for (int i = 0; i < 45 && late.a.phase == AVOID_VERIFY; ++i) tick(&late, 0x18, 1);
    assert(late.a.phase == AVOID_FOLLOW);

    /* Repeated brief centered hits never restart the clock. */
    for (int i = 0; i < 240; ++i) {
        tick(&r, i%3 ? 0x18 : 0, 0);
        assert(r.a.check.grace_ms == granted);
    }
    assert(r.a.phase == AVOID_RESCUE);
    assert(tick(&r, 0, 0).action == AVOID_REQUEST_VISION);
    Run end = r;
    /* Center just before the 2 s deadline: dwell at rest, verify once. */
    for (int i = 0; i < 397; ++i) tick(&end, 0, 0);
    for (int i = 0; i < 5; ++i) assert(tick(&end, 0x18, 0).action == AVOID_BRAKE);
    assert(end.a.phase == AVOID_VERIFY);
    Run failed = end;
    tick(&failed, 0x55, 0);
    assert(failed.a.phase == AVOID_STOPPED);
    for (int i = 0; i < 45 && end.a.phase == AVOID_VERIFY; ++i) tick(&end, 0x18, 1);
    assert(end.a.phase == AVOID_FOLLOW);

    /* Split strokes cannot buy 150 mm. */
    r = start(AVOID_REJOIN, -1);
    r.a.entry_left_mm = r.left - 899;
    r.a.entry_right_mm = r.right - 899;
    tick(&r, 0x55, 1);
    assert(r.a.phase == AVOID_RESCUE && !r.a.check.grace);
    for (int i = 0; i < 8; ++i) assert(tick(&r, 0, 0).action == AVOID_BRAKE);
    assert(tick(&r, 0, 0).action == AVOID_REQUEST_VISION);
    assert(tick(&r, 0x03, 0).action == AVOID_BRAKE);
    assert(tick(&r, 0xc0, 0).action == AVOID_BRAKE);
    const AvoidanceCommand turn = tick(&r, 0xc0, 0);
    assert(turn.action == AVOID_DRIVE && turn.left_pwm > turn.right_pwm);

    /* The original nine-second limit works independently of odometry. */
    r = start(AVOID_REJOIN, 1);
    r.now = r.a.phase_ms + 8995;
    assert(tick(&r, 0, 0).action == AVOID_BRAKE && r.a.phase == AVOID_RESCUE);
    assert(sample(&r, 0, 0, 0, 5, 130).action == AVOID_BRAKE && r.a.phase == AVOID_STOPPED);
}

static Run pivoting(int side)
{
    Run r = start(AVOID_ALIGN, side);
    r.a.align_stage = 1;
    r.a.check.search = AVOID_REJOIN;
    r.a.check.search_ms = 10;
    r.a.rejoin_travel_mm = 500;
    return r;
}

static void test_directional_alignment(void)
{
    for (int side = -1; side <= 1; side += 2) {
        Run r = pivoting(side);
        const AvoidanceCommand primary = tick(&r, 0, 0);
        assert(primary.action == AVOID_DRIVE && primary.left_pwm * side > 0 &&
               primary.right_pwm * side < 0);
        const AvoidanceCommand slow = tick(&r, side < 0 ? 0x03 : 0xc0, 0);
        assert(slow.left_pwm * side > 0 && slow.left_pwm * side < primary.left_pwm * side);
        /* An edge alone cannot authorize a blind reverse sweep. */
        for (int i = 0; i < 60 && r.a.phase == AVOID_ALIGN; ++i) {
            AvoidanceCommand cmd = sample(&r, 0, 2*side, -2*side, 5, 900);
            assert(cmd.action == AVOID_BRAKE || cmd.left_pwm * side > 0);
        }
        assert(r.a.phase == AVOID_REJOIN && r.a.phase_ms == 10);
        assert(r.a.target_yaw_scaled == (int64_t)(r.left-r.right) * 1000);

        r = pivoting(side);
        tick(&r, 0x18, 0);
        assert(tick(&r, side < 0 ? 0x10 : 0x08, 0).action == AVOID_BRAKE);
        assert(sample(&r, 0, 10*side, -10*side, 5, 900).action == AVOID_BRAKE);
        assert(r.a.align_stage == 2);
        const AvoidanceCommand trim = tick(&r, 0, 0);
        assert(trim.action == AVOID_DRIVE && trim.left_pwm * side < 0);
        Run missed = r;
        for (int i = 0; i < 13 && missed.a.phase == AVOID_ALIGN; ++i)
            sample(&missed, 0, -2*side, 2*side, 5, 900);
        assert(missed.a.phase == AVOID_REJOIN);
        for (int i = 0; i < 8; ++i) assert(tick(&r, 0x18, 0).action == AVOID_BRAKE);
        assert(r.a.phase == AVOID_VERIFY);

        /* At ~135 deg of inward yaw, do not give up after the old 77 deg. */
        r = pivoting(side);
        r.a.entry_yaw_mm = 346 * side;
        r.a.align_start_yaw_mm = -346 * side;
        AvoidanceCommand cmd = sample(&r, 0, 102*side, -102*side, 5, 900);
        assert(cmd.action == AVOID_DRIVE && cmd.left_pwm * side > 0);
        cmd = sample(&r, 0, 72*side, -72*side, 5, 900);
        assert(cmd.action == AVOID_BRAKE && r.a.phase == AVOID_REJOIN);
    }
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
    test_curve_edge();
    test_grace_and_rescue_bounds();
    test_late_stripe();
    test_directional_alignment();
    test_transverse();
    return 0;
}
