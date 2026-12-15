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

static void approach_sample(Run *r, unsigned front, unsigned right)
{
    const LineFollowResult line = { .black_mask = 0x18, .status = LINE_FOLLOW_TRACKING };
    r->now += 5;
    const Pa6SonarReading readings[] = {
        { PA6_SONAR_LEFT, PA6_SONAR_CLEAR, 4000, r->now },
        { PA6_SONAR_FRONT, front ? PA6_SONAR_ECHO : PA6_SONAR_CLEAR, (uint16_t)front, r->now },
        { PA6_SONAR_RIGHT, PA6_SONAR_ECHO, (uint16_t)right, r->now },
    };
    for (unsigned i = 0; i < 3; ++i) obstacle_avoidance_record(&r->a, readings+i);
    obstacle_avoidance_step(&r->a, r->now, r->left, r->right, &line);
}

static void test_check_reason(void)
{
    /* Clear front and 167 mm right alone are insufficient. Check the same
     * final snapshot with a recent approach, or a latched right trigger. */
    Run r = start(AVOID_FOLLOW, -1);
    approach_sample(&r, 0, 167);
    assert(r.a.phase == AVOID_FOLLOW && !r.a.check_trigger);
    approach_sample(&r, 300, 167);
    approach_sample(&r, 0, 167);
    assert(r.a.phase == AVOID_CHECK && !strcmp(r.a.check_trigger, "APPROACH"));
    r = start(AVOID_FOLLOW, -1);
    for (unsigned i = 1; i <= 2; ++i) {
        const Pa6SonarReading reading = {PA6_SONAR_RIGHT, PA6_SONAR_ECHO, 158, r.now+i};
        obstacle_avoidance_record(&r.a, &reading);
    }
    approach_sample(&r, 0, 167);
    assert(r.a.phase == AVOID_CHECK && !strcmp(r.a.check_trigger, "BLOCK_R"));
    r = start(AVOID_FOLLOW, -1);
    r.a.post_bypass = true;
    approach_sample(&r, 0, 167);
    assert(r.a.phase == AVOID_FOLLOW && !r.a.check_trigger);
    approach_sample(&r, 0, 139);
    assert(r.a.phase == AVOID_CHECK && !strcmp(r.a.check_trigger, "POST_OLD"));
    r = start(AVOID_FOLLOW, 1);
    approach_sample(&r, 0, 139);
    assert(r.a.phase == AVOID_CHECK && !strcmp(r.a.check_trigger, "NEAR_R"));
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

/* Model the 19.55 s track log: a candidate entered VERIFY near the 1500 mm
 * search limit and the stripe reached CH6-7. Intermediate frames are synthetic. */
static Run late_stripe(int side, uint8_t mask)
{
    Run r = verifying(AVOID_REJOIN, side);
    r.a.check.search_left = r.left - 1488;
    r.a.check.search_right = r.right - 1488;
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
        for (int i = 0; i < 260 && r.a.phase == AVOID_REJOIN; ++i) tick(&r, 0, 1);
        assert(r.a.phase == AVOID_RESCUE && r.a.check.grace_ms == granted);
        assert(tick(&r, 0, 0).action == AVOID_REQUEST_VISION);
        assert(sample(&r, 0, 0, 0, 5000, 900).action == AVOID_REQUEST_VISION);
        assert(r.a.phase == AVOID_RESCUE && r.a.fault == AVOID_NO_FAULT);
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

/* A possible continuous 16.63-16.92 s crossing. Only the two endpoint
 * positions and the ~47 mm mean distance are from the run. Intermediate
 * gray masks, wheel deltas, and subsequent motion are synthetic. */
static Run crossing(int side, int dir)
{
    const uint8_t first = dir > 0 ? 0x0c : 0x30;
    const uint8_t near = dir > 0 ? 0x60 : 0x06;
    Run r = start(AVOID_REJOIN, side);
    r.now = 16605;
    r.a.phase_ms = 14520;
    for (int i = 0; i < 5; ++i) tick(&r, first, 0);
    assert(r.a.phase == AVOID_VERIFY && r.now == 16630);
    for (int i = 0; i < 9; ++i) tick(&r, first, 0);
    for (int i = 0; i < 2; ++i) tick(&r, first, 0);
    for (int i = 0; i < 28; ++i) {
        const uint8_t mask = i < 6 ? first : i < 13 ? 0x18 :
                             i < 20 ? (dir > 0 ? 0x30 : 0x0c) : (dir > 0 ? 0x20 : 0x04);
        tick(&r, mask, 1);
    }
    const AvoidanceCommand turn = tick(&r, near, 1);
    assert((turn.left_pwm - turn.right_pwm) * dir > 0);
    assert(turn.left_pwm + turn.right_pwm <= 220); /* Slow before 30 mm. */
    for (int i = 0; i < 18; ++i) sample(&r, near, 1+dir, 1-dir, 5, 900);
    assert(r.now == 16920 && r.a.phase == AVOID_VERIFY && r.a.check.travel_twice == 94);
    return r;
}

static void test_continuous_bend(void)
{
    for (int side = -1; side <= 1; side += 2) {
        for (int dir = -1; dir <= 1; dir += 2) {
            const uint8_t near = dir > 0 ? 0x60 : 0x06;
            Run r = crossing(side, dir);
            for (int i = 0; i < 6; ++i) {
                const AvoidanceCommand turn = sample(&r, near, 1+dir, 1-dir, 5, 900);
                assert(turn.action == AVOID_DRIVE && (turn.left_pwm - turn.right_pwm) * dir > 0);
                assert(r.a.phase == AVOID_VERIFY);
            }
            Run distance = r, time = r;
            for (int i = 0; i < 27; ++i) sample(&distance, near, 1+dir, 1-dir, 5, 900);
            assert(distance.a.phase == AVOID_REJOIN && !strcmp(distance.a.check.verify_exit, "LIMIT"));
            for (int i = 0; i < 66; ++i) tick(&time, near, 0);
            assert(time.a.phase == AVOID_REJOIN && !strcmp(time.a.check.verify_exit, "LIMIT"));
            const uint8_t invalid[] = {0, 0x55, 0xff};
            for (unsigned i = 0; i < sizeof invalid; ++i) {
                Run lost = r;
                assert(tick(&lost, invalid[i], 0).action == AVOID_BRAKE);
                assert(lost.a.phase == AVOID_REJOIN);
            }
            assert(tick(&r, dir > 0 ? 0x20 : 0x04, 1).action == AVOID_DRIVE);
            assert(tick(&r, dir > 0 ? 0x30 : 0x0c, 1).action == AVOID_RESUME_TRACK);
            assert(r.a.phase == AVOID_FOLLOW && r.a.side == side);

            /* Opposite yaw despite continuous contact cannot extend the old limit. */
            Run wrong = late_stripe(side, near);
            for (int i = 0; i < 20; ++i) sample(&wrong, near, 1-dir, 1+dir, 5, 900);
            assert(wrong.a.phase == AVOID_REJOIN && !strcmp(wrong.a.check.verify_exit, "LIMIT"));
        }
    }
}

static void test_contact_and_turn_confirmation(void)
{
    for (int dir = -1; dir <= 1; dir += 2) {
        Run edge = start(AVOID_REJOIN, -dir);
        const AvoidanceCommand slow = tick(&edge, dir > 0 ? 0xc0 : 0x03, 1);
        assert(slow.action == AVOID_DRIVE && slow.left_pwm + slow.right_pwm == 380);
        assert(slow.left_pwm <= 220 && slow.right_pwm <= 220);
        const uint8_t mask = dir > 0 ? 0x60 : 0x06;
        Run r = late_stripe(-dir, mask);
        for (int i=0; i<5; ++i) sample(&r, mask, 1+dir, 1-dir, 5, 900);
        for (int i=0; i<12; ++i) assert(tick(&r, 0x18, 1).action == AVOID_DRIVE);
        assert(r.a.check.travel_twice == 94);
        Run stroke = r;
        assert(tick(&stroke, 0, 1).action == AVOID_BRAKE);
        assert(stroke.a.phase == AVOID_REJOIN && !strcmp(stroke.a.check.verify_exit, "LOST"));
        assert(tick(&r, 0x18, 1).action == AVOID_RESUME_TRACK);
    }
}

static void test_last_alignment(void)
{
    /* ALIGN already started 70 ms before the grace odometer expires. */
    Run r = start(AVOID_REJOIN, -1);
    r.a.check.grace = true;
    r.a.check.grace_ms = 1;
    r.a.check.grace_left = r.left - 234;
    r.a.check.grace_right = r.right - 234;
    tick(&r, 0x60, 1);
    tick(&r, 0x60, 1);
    assert(r.a.phase == AVOID_ALIGN);
    for (int i = 0; i < 14; ++i) tick(&r, 0x60, 1);
    assert(r.a.phase == AVOID_ALIGN && r.now - r.a.phase_ms == 70);
    Run time = r, distance = r, split = r, blocked = r, rollback = r;
    assert(tick(&rollback, 0, -1).action == AVOID_BRAKE && rollback.a.phase == AVOID_RESCUE);
    for (int i = 0; i < 286; ++i) tick(&time, 0x60, 0);
    assert(time.a.phase == AVOID_RESCUE);
    for (int i = 0; i < 82; ++i) tick(&distance, 0x60, 1);
    assert(distance.a.phase == AVOID_RESCUE);
    assert(tick(&split, 0x55, 1).action == AVOID_BRAKE && split.a.phase == AVOID_RESCUE);
    assert(sample(&blocked, 0x60, 0, 0, 5, 140).action == AVOID_BRAKE);
    assert(blocked.a.phase == AVOID_RESCUE);
    for (int i = 0; i < 40; ++i) tick(&r, 0x18, 1);
    assert(r.a.phase == AVOID_VERIFY);
    Run rejected = r;
    tick(&rejected, 0x55, 1);
    assert(rejected.a.phase == AVOID_REJOIN);
    tick(&rejected, 0, 0);
    assert(rejected.a.phase == AVOID_RESCUE); /* No renewal on failed verify. */
    for (int i = 0; i < 45 && r.a.phase == AVOID_VERIFY; ++i) tick(&r, 0x18, 1);
    assert(r.a.phase == AVOID_FOLLOW);
}

static void test_grace_and_rescue_bounds(void)
{
    Run aligning = start(AVOID_ALIGN, -1);
    aligning.a.align_stage = 1;
    aligning.a.check.search = AVOID_REJOIN;
    aligning.a.check.search_ms = 10;
    aligning.a.check.search_left = aligning.left - 1510;
    aligning.a.check.search_right = aligning.right - 1510;
    assert(tick(&aligning, 0, 0).action == AVOID_DRIVE);
    assert(aligning.a.phase == AVOID_ALIGN && !aligning.a.check.grace);

    Run r = start(AVOID_REJOIN, 1);
    r.a.entry_left_mm = r.left - 1498;
    r.a.entry_right_mm = r.right - 1498;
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
    for (int i = 0; i < 360; ++i) {
        tick(&r, i%3 ? 0x18 : 0, 0);
        assert(r.a.check.grace_ms == granted);
    }
    assert(r.a.phase == AVOID_RESCUE);
    assert(tick(&r, 0, 0).action == AVOID_REQUEST_VISION);
    Run end = r;
    /* Center just before the 5 s deadline: dwell at rest, verify once. */
    for (int i = 0; i < 997; ++i) tick(&end, 0, 0);
    for (int i = 0; i < 5; ++i) assert(tick(&end, 0x18, 0).action == AVOID_BRAKE);
    assert(end.a.phase == AVOID_VERIFY);
    Run failed = end;
    tick(&failed, 0x55, 0);
    assert(failed.a.phase == AVOID_RESCUE && failed.a.fault == AVOID_NO_FAULT);
    for (int i = 0; i < 45 && end.a.phase == AVOID_VERIFY; ++i) tick(&end, 0x18, 1);
    assert(end.a.phase == AVOID_FOLLOW);

    /* Split strokes cannot buy 250 mm, and rescue requests vision immediately without blanking brake. */
    r = start(AVOID_REJOIN, -1);
    r.a.entry_left_mm = r.left - 1499;
    r.a.entry_right_mm = r.right - 1499;
    tick(&r, 0x55, 1);
    assert(r.a.phase == AVOID_RESCUE && !r.a.check.grace);
    assert(tick(&r, 0x55, 0).action == AVOID_REQUEST_VISION);
    for (int i = 0; i < 8; ++i) assert(tick(&r, 0, 0).action == AVOID_REQUEST_VISION);
    assert(tick(&r, 0x03, 0).action == AVOID_BRAKE);
    assert(tick(&r, 0xc0, 0).action == AVOID_BRAKE);
    const AvoidanceCommand turn = tick(&r, 0xc0, 0);
    assert(turn.action == AVOID_DRIVE && turn.left_pwm > turn.right_pwm);

    /* Nine-second REJOIN limit still enters RESCUE, where sonar restrictions are lifted. */
    r = start(AVOID_REJOIN, 1);
    r.now = r.a.phase_ms + 8995;
    assert(tick(&r, 0, 0).action == AVOID_BRAKE && r.a.phase == AVOID_RESCUE);
    assert(sample(&r, 0, 0, 0, 5, 130).action == AVOID_REQUEST_VISION && r.a.phase == AVOID_RESCUE);
    assert(rescue_permitted(&r.a, 0, false) && rescue_permitted(&r.a, 1, true));
    assert(sample(&r, 0, 0, 0, 5, 80).action == AVOID_REQUEST_VISION && r.a.phase == AVOID_RESCUE);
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

static void test_steep_crossing(void)
{
    for (int side=-1;side<=1;side+=2) {
        Run r = start(AVOID_ALIGN,side);
        r.a.phase_ms=r.now;
        r.a.check.search=AVOID_REJOIN;
        r.a.check.search_ms=10;
        r.a.check.search_left=r.a.check.search_right=-500;
        r.a.entry_left_mm=r.left;
        r.a.entry_right_mm=r.right;
        r.a.entry_yaw_mm=side*355;
        r.a.align_start_yaw_mm=-side*355;
        for(int i=0;i<6;i++) assert(tick(&r,1,0).action==AVOID_BRAKE);
        AvoidanceCommand motion=tick(&r,3,1);
        assert(motion.left_pwm==155 && motion.right_pwm==155);
        for(int i=0;i<53;i++) tick(&r,0x0c,1);
        assert(r.a.align_stage==1 && r.a.phase==AVOID_ALIGN);
        tick(&r,0x55,0);
        assert(r.a.phase==AVOID_REJOIN && r.a.steep_miss);
        for(int i=0;i<15 && r.a.phase==AVOID_REJOIN;i++) tick(&r,0,1);
        assert(r.a.phase==AVOID_RESCUE);
    }
    Run drift=start(AVOID_REJOIN,1);
    drift.a.failed_align=1;
    drift.a.entry_left_mm=drift.a.entry_right_mm=-470;
    drift.a.entry_yaw_mm=235;
    drift.a.lateral_scaled=-210000;
    for(int i=0;i<82 && drift.a.phase==AVOID_REJOIN;i++) tick(&drift,0,1);
    assert(drift.a.phase==AVOID_RESCUE);
    Run r=start(AVOID_RESCUE,1);
    r.a.rescue_left=r.left; r.a.rescue_right=r.right;
    for(int i=0;i<4;i++) sample(&r,0,0,0,5,192);
    r.a.ranges[0].raw_mm=205;
    assert(rescue_permitted(&r.a,0,false) && rescue_permitted(&r.a,-1,true));
    assert(rescue_permitted(&r.a,1,true));
}

static void test_opposite_edge(void)
{
    for (int side=-1; side<=1; side+=2) {
        Run r=start(AVOID_REJOIN,side);
        const uint8_t edge=side>0?3:192;
        tick(&r,side>0?1:128,1);
        tick(&r,edge,1);
        assert(r.a.phase==AVOID_ALIGN);
        for(int i=0;i<10;i++) tick(&r,edge,5);
        for(int i=0;i<8;i++) {
            AvoidanceCommand cmd=tick(&r,side>0?2:64,5);
            assert(cmd.left_pwm>0 && cmd.right_pwm>0 && r.a.align_stage==0);
        }
        Run lost=r, limit=r, across=r;
        assert(tick(&lost,0,0).action==AVOID_BRAKE && lost.a.phase==AVOID_REJOIN);
        assert(tick(&limit,edge,40).action==AVOID_BRAKE && limit.a.phase==AVOID_REJOIN);
        tick(&across,side>0?192:3,0);
        AvoidanceCommand cmd=tick(&across,side>0?192:3,0);
        assert(cmd.left_pwm*side>0 && cmd.right_pwm*side<0);
        for(int i=0;i<8;i++) assert(tick(&r,0x18,0).action==AVOID_BRAKE);
        assert(r.a.phase==AVOID_VERIFY && r.a.side==side);
    }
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

static void test_early_pass(void)
{
    for (int side=-1;side<=1;side+=2) {
        Run r = start(AVOID_PASS,side);
        r.a.entry_yaw_mm = -side*12;
        r.a.orbit_arc_twice_mm = 420;
        for (int k=0;k<15;k++) tick(&r,0x18,0);
        assert(r.a.phase==AVOID_VERIFY && r.a.check.early);
        for (int k=0;k<14;k++) tick(&r,0x18,1);
        Run stroke=r, straight=r;
        for (int k=0;k<36;k++) tick(&straight,0x18,1);
        assert(straight.a.phase==AVOID_VERIFY); /* 50 mm isolated stroke */
        Run real=straight;
        for (int k=0;k<6;k++) tick(&real,0x18,1);
        assert(real.a.phase==AVOID_FOLLOW);
        for (int k=0;k<6;k++) tick(&straight,0,1);
        assert(straight.a.phase==AVOID_PASS && straight.a.check.suppress);
        for (int k=0;k<6;k++) tick(&r,0x60,1);
        assert(r.a.check.correcting);
        for (int k=0;k<5;k++) sample(&r,0x60,2,0,5,900);
        for (int k=0;k<31;k++) tick(&r,0x18,1);
        assert(r.a.phase==AVOID_FOLLOW && r.a.check.converged);
        for (int k=0;k<6;k++) tick(&stroke,0x60,1);
        tick(&stroke,0xc0,1);
        assert(stroke.a.phase==AVOID_PASS && stroke.a.check.suppress);
        for (int k=0;k<12;k++) tick(&stroke,0x60,1);
        assert(stroke.a.phase!=AVOID_VERIFY && stroke.a.phase!=AVOID_ALIGN);
    }
}

/* Reproduce 131831 11.317->11.357 (00111000->00001111 post-brake coast shift):
 * allow a brief post-brake 4-bit contiguous shift to steer back and narrow
 * to <=3 bits before OK, while rejecting calligraphy, >=5 bits, split, brief
 * touches, and persistent wide dark patches without resetting total budget. */
static void test_post_brake_wide_shift(void)
{
    for (int side = -1; side <= 1; side += 2) {
        for (int dir = -1; dir <= 1; dir += 2) {
            /* 00111000 (0x1c) -> 00001111 (0xf0) for right shift, mirrored for left. */
            const uint8_t enter_mask = dir > 0 ? 0x1c : 0x38;
            const uint8_t wide_mask = dir > 0 ? 0xf0 : 0x0f;
            const uint8_t narrow_mask = dir > 0 ? 0x60 : 0x06;
            Run r = start(AVOID_REJOIN, side);
            for (int k = 0; k < 5; ++k) tick(&r, enter_mask, 0);
            assert(r.a.phase == AVOID_VERIFY);
            const uint32_t search_ms = r.a.check.search_ms;
            /* Brake settle (45 ms) with wheel coasting obliquely onto 4-bit edge. */
            for (int k = 0; k < 7; ++k) sample(&r, enter_mask, 0, 1, 5, 900);
            assert(sample(&r, wide_mask, 0, 1, 5, 900).action == AVOID_BRAKE);
            assert(r.a.phase == AVOID_VERIFY && r.a.check.travel_twice == 0);
            /* First post-brake tick (LR_MM=0,1): must steer toward shifted stripe, not MASK-reject. */
            AvoidanceCommand cmd = sample(&r, wide_mask, 0, 1, 5, 900);
            assert(r.a.phase == AVOID_VERIFY && cmd.action == AVOID_DRIVE);
            assert(r.a.check.correcting && r.a.check.wide_shift);
            assert((cmd.left_pwm - cmd.right_pwm) * dir > 0);
            assert(r.a.side == side && r.a.check.search_ms == search_ms);

            /* Brief touch disappearing to white during wide shift -> immediate LOST reject. */
            Run brief = r;
            assert(tick(&brief, 0, 1).action == AVOID_BRAKE && brief.a.phase == AVOID_REJOIN);
            assert(!strcmp(brief.a.check.verify_exit, "LOST"));
            assert(brief.a.phase_ms == search_ms && brief.a.side == side);

            /* Persistent 4-bit calligraphy/wide dark (>140 ms or >18 mm) -> MASK reject. */
            Run wide_time = r, wide_dist = r, five_bit = r, split = r;
            for (int k = 0; k < 32 && wide_time.a.phase == AVOID_VERIFY; ++k)
                tick(&wide_time, wide_mask, 0);
            assert(wide_time.a.phase == AVOID_REJOIN && !strcmp(wide_time.a.check.verify_exit, "MASK"));
            for (int k = 0; k < 20 && wide_dist.a.phase == AVOID_VERIFY; ++k)
                tick(&wide_dist, wide_mask, 1);
            assert(wide_dist.a.phase == AVOID_REJOIN && !strcmp(wide_dist.a.check.verify_exit, "MASK"));
            assert(tick(&five_bit, dir > 0 ? 0xf8 : 0x1f, 1).action == AVOID_BRAKE);
            assert(five_bit.a.phase == AVOID_REJOIN && !strcmp(five_bit.a.check.verify_exit, "MASK"));
            assert(tick(&split, 0xd8, 1).action == AVOID_BRAKE);
            assert(split.a.phase == AVOID_REJOIN && !strcmp(split.a.check.verify_exit, "SPLIT"));

            /* Valid recovery: steers back, narrows to <=3 bits, centers, rolls to OK. */
            for (int k = 0; k < 4; ++k) sample(&r, wide_mask, 1 + dir, 1 - dir, 5, 900);
            for (int k = 0; k < 6; ++k) sample(&r, narrow_mask, 1 + dir, 1 - dir, 5, 900);
            for (int k = 0; k < 42 && r.a.phase == AVOID_VERIFY; ++k) tick(&r, 0x18, 1);
            assert(r.a.phase == AVOID_FOLLOW && r.a.post_bypass && r.a.side == side);
            assert(!strcmp(r.a.check.verify_exit, "OK"));
        }
    }
    /* Early PASS must never accept 4-bit masks during VERIFY. */
    Run pass = verifying(AVOID_PASS, 1);
    assert(tick(&pass, 0xf0, 1).action == AVOID_BRAKE && pass.a.phase == AVOID_PASS);
    assert(!strcmp(pass.a.check.verify_exit, "MASK"));
}

static void test_rescue_contact(void)
{
    /* CH1 is bit 0. Sample-and-hold the 25 Hz observations at 200 Hz. */
    Run r = start(AVOID_RESCUE, 1);
    r.a.rescue_left = r.left;
    r.a.rescue_right = r.right;
    const uint8_t edge[] = {64,224,96,64,0,192,192,192,192,64,64};
    for (unsigned i=0; i<sizeof edge; ++i) {
        for (int j=0; j<8; ++j) {
            AvoidanceCommand cmd = tick(&r, edge[i], 0);
            assert(cmd.action != AVOID_REQUEST_VISION && r.a.phase == AVOID_RESCUE);
            if (!edge[i]) assert(cmd.left_pwm > 0 && !cmd.right_pwm);
        }
    }
    for (int j=0; j<20; ++j) tick(&r,0,0);
    assert(tick(&r,0,0).action == AVOID_REQUEST_VISION);

    const uint8_t crossing[] = {1,7,15,63,124,224,192,0};
    for (unsigned i=0; i<sizeof crossing; ++i) {
        for (int j=0; j<8; ++j) {
            AvoidanceCommand cmd = tick(&r, crossing[i], 0);
            assert(cmd.action != AVOID_REQUEST_VISION && r.a.phase == AVOID_RESCUE);
            if (i==2 && j<5) assert(cmd.action == AVOID_BRAKE);
            if (i==3 || i==4) assert(!cmd.left_pwm && cmd.right_pwm > 0);
            if (i==7) assert(cmd.left_pwm > 0 && !cmd.right_pwm);
        }
    }
    Run split=r, wide=r, near=r, gap=r, turn=r;
    assert(tick(&split,0x55,0).action == AVOID_REQUEST_VISION && !split.a.contact.active);
    assert(tick(&wide,0xff,0).action == AVOID_BRAKE && !wide.a.contact.active);
    assert(sample(&near,0,0,0,5,70).action == AVOID_BRAKE);
    assert(sample(&gap,0,0,0,20,900).action == AVOID_REQUEST_VISION);
    assert(sample(&turn,0,105,0,5,900).action == AVOID_REQUEST_VISION);
    for(int j=0;j<5;j++) tick(&r,0x18,0);
    assert(r.a.phase == AVOID_VERIFY);
    for(int j=0;j<45 && r.a.phase==AVOID_VERIFY;j++) tick(&r,0x18,1);
    assert(r.a.phase == AVOID_FOLLOW);
}

static void test_edge_retry(void)
{
    for (int variant=0;variant<4;variant++) {
        Run r = verifying(AVOID_PASS,-1);
        /* 18:36:20: central sensors -> 0x07 -> 0x03 at LR=8,13. */
        sample(&r,0x0e,3,4,5,900);
        sample(&r,0x07,3,5,5,900);
        AvoidanceCommand cmd = sample(&r,0x03,2,4,5,900);
        assert(r.a.edge_dir==-1 && cmd.action==AVOID_BRAKE);
        for (int i=0;i<6;i++) cmd=tick(&r,3,0);
        assert(cmd.left_pwm==0 && cmd.right_pwm==170);
        if (variant==0) {
            tick(&r,7,1);
            tick(&r,14,1);
            for (int i=0;i<6;i++) tick(&r,24,0);
            assert(!r.a.edge_dir && r.a.phase==AVOID_VERIFY && !r.a.check.travel_twice);
            assert(r.a.check.search==AVOID_PASS && r.a.edge_tried);
        } else {
            if (variant==1) tick(&r,0,0);
            if (variant==2) tick(&r,0x81,0);
            if (variant==3) for(int i=0;i<30 && r.a.edge_dir;i++) tick(&r,3,0);
            assert(!r.a.edge_dir && r.a.phase!=AVOID_FOLLOW && r.a.phase!=AVOID_VERIFY);
        }
    }
}

static void test_pin_speed(void)
{
    for (uint8_t pin=0; pin<=4; ++pin) {
        Run r = start(AVOID_REJOIN,-1);
        r.a.route_pin=pin;
        AvoidanceCommand cmd=tick(&r,0,1);
        assert(cmd.action==AVOID_DRIVE);
        assert(cmd.left_pwm+cmd.right_pwm==2*(pin==1 ? 235 : 255));
        r.a.speed_word=1u<<30; /* A lower user setting wins over the pin cap. */
        cmd=tick(&r,0,1);
        assert(cmd.left_pwm+cmd.right_pwm==450);
    }
}

static void test_repeat_check(void)
{
    Run r=start(AVOID_FOLLOW,-1);
    r.a.last_side=-1;
    r.a.handoff_ms=r.now-50;
    approach_sample(&r,0,123);
    assert(r.a.phase==AVOID_CHECK && r.a.repeat_check);
    for(int i=0;i<40;i++) approach_sample(&r,0,123);
    assert(r.a.phase==AVOID_CHECK);
    for(int i=0;i<12 && r.a.phase==AVOID_CHECK;i++) approach_sample(&r,0,123);
    assert(r.a.phase==AVOID_TURN_OUT && r.a.side==-1);
}

int main(void)
{
    test_edge_retry();
    test_repeat_check();
    test_pin_speed();
    test_early_pass();
    test_check_reason();
    test_split_and_jump();
    test_rollback();
    test_distance();
    test_curve_edge();
    test_continuous_bend();
    test_contact_and_turn_confirmation();
    test_last_alignment();
    test_rescue_contact();
    test_grace_and_rescue_bounds();
    test_late_stripe();
    test_steep_crossing();
    test_opposite_edge();
    test_directional_alignment();
    test_transverse();
    test_post_brake_wide_shift();
    return 0;
}
