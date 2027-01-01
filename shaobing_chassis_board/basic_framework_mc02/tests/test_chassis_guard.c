#include <assert.h>
#include <stdio.h>
#include "../application/chassis/chassis_guard.h"
#include "../application/chassis/chassis_follow.h"

enum { STOP = 0, ROTATE = 1, NO_FOLLOW = 2, FOLLOW = 3 };

static void test_follow(void)
{
    ChassisFollow f = {0};
    for (int sign = -1; sign <= 1; sign += 2) {
        for (uint32_t i = 0; i < 250; ++i) {
            float offset = sign * (i % 2 ? 2.38f : 1.99f);
            assert(!ChassisFollowStep(&f, offset, 1, i * 5));
        }
        float start = ChassisFollowStep(&f, sign * 2.6f, 1, UINT32_MAX - 2u);
        assert(fabsf(start + sign * 2.4f) < 0.001f);
        assert(ChassisFollowStep(&f, sign * 90, 1, UINT32_MAX - 2u) == start);
        assert(fabsf(ChassisFollowStep(&f, sign * 90, 1, 2u) + sign * 4.8f) < 0.001f);
        for (uint32_t t = 7; t <= 402; t += 5) ChassisFollowStep(&f, sign * 90, 1, t);
        assert(f.dps == -sign * 160);
        assert(ChassisFollowStep(&f, sign * 5, 1, 407) == -sign * 20);
        assert(ChassisFollowStep(&f, sign * 2, 1, 412) * sign < 0 && fabsf(f.dps) < 2);
        assert(!ChassisFollowStep(&f, sign * 1.35f, 1, 417));
        assert(!ChassisFollowStep(&f, sign * 2.59f, 1, 422));
        assert(ChassisFollowStep(&f, sign * 30, 1, 427) == start);
        assert(!ChassisFollowStep(&f, sign * 2, 2, 432)); /* new run */
        assert(ChassisFollowStep(&f, sign * 30, 2, 437) == start);
        assert(!ChassisFollowStep(&f, sign * 2, 2, 487)); /* stale */
        assert(ChassisFollowStep(&f, sign * 30, 2, 492) == start);
        assert(!ChassisFollowStep(&f, -sign * 2, 2, 497));
        assert(ChassisFollowStep(&f, sign * 30, 2, 502) == start);
        assert(!ChassisFollowStep(&f, NAN, 2, 507) && !f.active);
    }
    puts("PASS follow: hysteresis, sign, ramp, brake, wrap, timeout and restart");
}

static void test_motor_feedback(void)
{
    ChassisFeedback feedback = {0};
    for (unsigned i = 0; i < 7; ++i)
        ChassisFeedbackCapture(&feedback, i, UINT32_MAX - 10u);
    assert(!ChassisFeedbackReady(&feedback, UINT32_MAX - 10u));
    ChassisFeedbackCapture(&feedback, 7, UINT32_MAX - 10u);
    assert(ChassisFeedbackReady(&feedback, 8));
    for (unsigned i = 0; i < 7; ++i)
        ChassisFeedbackCapture(&feedback, i, 8);
    assert(!ChassisFeedbackReady(&feedback, 9));
    ChassisFeedbackCapture(&feedback, 7, 10);
    assert(ChassisFeedbackReady(&feedback, 10));
    /* A new frame before the first poll after a 20 ms loss must still trip. */
    for (unsigned i = 0; i < 8; ++i)
        ChassisFeedbackCapture(&feedback, i, 28);
    assert(!ChassisFeedbackReady(&feedback, 28));
    assert(ChassisFeedbackReady(&feedback, 29));
    ChassisFeedbackCapture(&feedback, 8, 30);
    assert(!ChassisFeedbackReady(&feedback, 30));
}

static void test_startup_and_stop(void)
{
    ChassisGuard g = {0};
    ChassisGuardPoll(&g, 0, 1);
    assert(!g.armed && !g.running);
    ChassisGuardReceive(&g, 1, ROTATE, 1, 1);
    assert(!g.running);
    ChassisGuardReceive(&g, 2, STOP, 1, 0);
    ChassisGuardReceive(&g, 3, ROTATE, 1, 1);
    assert(!g.running);
    ChassisGuardReceive(&g, 4, STOP, 1, 1);
    ChassisGuardReceive(&g, 5, STOP, 1, 1);
    assert(g.armed && !g.running);
    ChassisGuardReceive(&g, 6, FOLLOW, 1, 1);
    assert(g.running && !ChassisGuardTargetsReady(&g, 6, 0, 0));
    uint32_t previous = g.run_id;
    assert(ChassisGuardTargetsReady(&g, 7, previous, 6));
    ChassisGuardReceive(&g, 8, STOP, 1, 1);
    assert(!ChassisGuardTargetsReady(&g, 8, previous, 6));
    ChassisGuardReceive(&g, 9, NO_FOLLOW, 1, 1);
    assert(g.running && !ChassisGuardTargetsReady(&g, 9, previous, 6));
}

static void test_timeout_and_recovery(void)
{
    ChassisGuard g = {0};
    ChassisGuardReceive(&g, 10, STOP, 1, 1);
    ChassisGuardReceive(&g, 11, ROTATE, 1, 1);
    ChassisGuardPoll(&g, 60, 1);
    assert(g.running);
    ChassisGuardPoll(&g, 61, 1);
    assert(!g.armed && !g.running);
    ChassisGuardReceive(&g, 62, ROTATE, 1, 1);
    assert(!g.running);
    ChassisGuardReceive(&g, 63, STOP, 1, 1);
    ChassisGuardReceive(&g, 64, ROTATE, 1, 1);
    assert(g.running);
    /* No poll between the last pre-fault and first post-fault packet. */
    ChassisGuardReceive(&g, 114, ROTATE, 1, 1);
    assert(!g.armed && !g.running);
    ChassisGuardReceive(&g, 200, STOP, 1, 1);
    ChassisGuardReceive(&g, 201, ROTATE, 1, 1);
    ChassisGuardPoll(&g, 202, 0);
    ChassisGuardReceive(&g, 203, FOLLOW, 1, 1);
    assert(!g.running);
}

static void test_tick_wrap_and_stale_targets(void)
{
    ChassisGuard g = {0};
    ChassisGuardReceive(&g, UINT32_MAX - 11u, STOP, 1, 1);
    ChassisGuardReceive(&g, UINT32_MAX - 10u, FOLLOW, 1, 1);
    ChassisGuardPoll(&g, 38, 1);
    assert(g.running);
    ChassisGuardPoll(&g, 39, 1);
    assert(!g.running);
    ChassisGuardReceive(&g, 40, STOP, 1, 1);
    ChassisGuardReceive(&g, 41, ROTATE, 1, 1);
    ChassisGuardReceive(&g, 80, ROTATE, 1, 1);
    assert(ChassisGuardTargetsReady(&g, 90, g.run_id, 41));
    assert(!ChassisGuardTargetsReady(&g, 91, g.run_id, 41));
    assert(!g.armed);
}

static void test_invalid_frames(void)
{
    assert(ChassisCommandValid(FOLLOW, 0, 1, -1, 90, 0, 0));
    assert(!ChassisCommandValid(4, 0, 0, 0, 0, 0, 0));
    assert(!ChassisCommandValid(STOP, NAN, 0, 0, 0, 0, 0));
    assert(!ChassisCommandValid(ROTATE, 0, INFINITY, 0, 0, 0, 0));
    assert(!ChassisCommandValid(ROTATE, 0, 0, -INFINITY, 0, 0, 0));
    assert(!ChassisCommandValid(ROTATE, 0, 0, 0, NAN, 0, 0));
    assert(!ChassisCommandValid(ROTATE, 0, 0, 0, 0, NAN, 0));
    assert(!ChassisCommandValid(ROTATE, 0, 0, 0, 0, 0, NAN));
    ChassisGuard g = {0};
    ChassisGuardReceive(&g, 0, STOP, 1, 1);
    ChassisGuardReceive(&g, 1, ROTATE, 1, 1);
    ChassisGuardReceive(&g, 2, 255, 1, 1);
    assert(!g.armed && !g.running);
    ChassisGuardReceive(&g, 3, STOP, 1, 1);
    ChassisGuardReceive(&g, 4, ROTATE, 0, 1);
    ChassisGuardReceive(&g, 5, ROTATE, 1, 1);
    assert(!g.armed && !g.running);
}

int main(void)
{
    test_follow();
    test_motor_feedback();
    test_startup_and_stop();
    test_timeout_and_recovery();
    test_tick_wrap_and_stale_targets();
    test_invalid_frames();
    puts("chassis guard: PASS");
    return 0;
}
