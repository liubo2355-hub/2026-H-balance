#include "balance_profile.h"
#define CHECK(x) do { if (!(x)) return __LINE__; } while (0)

static PID_TypeDef gains(float target)
{
    PID_TypeDef p = {0};
    p.Kp = 0.10f; p.Ki = 0.035f; p.Kd = 0.12f;
    p.setpoint = target; p.output_min = -30.0f; p.output_max = 30.0f;
    return p;
}

int task_test(void)
{
    BalanceProfile s = {0}, mirror = {0};
    PID_TypeDef p = gains(60.0f), m = gains(-60.0f);
    CHECK(Profile_Update(&s, &p, 0.0f, 100U, 7.0f) == 7.0f);
    CHECK(s.velocity == 0.0f); /* Reacquisition must not invent a large speed. */
    Profile_Reset(&s);
    Profile_Update(&s, &p, 0.0f, 100U, 0.0f);
    Profile_Update(&mirror, &m, 0.0f, 100U, 0.0f);
    float previous = 0.0f;
    for (uint32_t i = 1; i <= 100; ++i) {
        float u = Profile_Update(&s, &p, 0.0f, 100U + 20U*i, 0.0f);
        float opposite = Profile_Update(&mirror, &m, 0.0f, 100U + 20U*i, 0.0f);
        CHECK(isfinite(u) && u >= 0.0f && u <= 30.0f);
        CHECK(fabsf(u - previous) <= 0.541f);
        CHECK(fabsf(u + opposite) < 0.0001f);
        CHECK(s.reference <= PROFILE_MAX_SPEED_MM_S);
        previous = u;
    }
    /* Fast approach: braking must oppose motion before reaching the target. */
    p = gains(10.0f); s = (BalanceProfile){0};
    Profile_Update(&s, &p, 0.0f, 0U, 0.0f);
    s.velocity = 100.0f; s.reference = 80.0f;
    Profile_Update(&s, &p, 0.0f, 20U, 0.0f);
    CHECK(s.braking && s.stopping_distance > 10.0f);
    CHECK(p.raw_out < 0.0f && s.command < 0.0f);
    CHECK(s.reference < 41.0f); /* Falling envelope applied immediately. */
    s.velocity = -20.0f;
    Profile_Update(&s, &p, 0.0f, 40U, 0.0f);
    CHECK(!s.braking && s.stopping_distance == 0.0f);

    /* Holding tolerates image noise; a changed endpoint releases the latch. */
    p = gains(0.0f); s = (BalanceProfile){0};
    Profile_Update(&s, &p, 0.0f, 0U, 0.0f);
    for (uint32_t i = 1; i <= 100; ++i) {
        float u = Profile_Update(&s, &p, (i & 1U) ? 0.2f : -0.2f, i*20U, 0.0f);
        CHECK(s.settled && u == 0.0f && s.integral == 0.0f);
    }
    p.setpoint = 20.0f;
    Profile_Update(&s, &p, 0.0f, 2020U, 0.0f);
    CHECK(!s.settled && s.reference > 0.0f && s.command > 0.0f);
    p.setpoint = -20.0f;
    Profile_Update(&s, &p, 0.0f, 2040U, 0.0f);
    CHECK(s.reference == 0.0f); /* Remove old direction on target crossing. */

    /* Integral is local, bounded, and decays outside its active region. */
    p = gains(8.0f); s = (BalanceProfile){0};
    Profile_Update(&s, &p, 0.0f, 0U, 0.0f);
    for (uint32_t i = 1; i <= 500; ++i)
        Profile_Update(&s, &p, 0.0f, i*20U, 0.0f);
    CHECK(s.integral > 0.0f && s.integral <= 0.6751f);
    float old_i = s.integral;
    p.setpoint = 60.0f;
    Profile_Update(&s, &p, 0.0f, 10020U, 0.0f);
    CHECK(s.integral < old_i);

    /* Tick wrap and abnormal intervals cannot create an unbounded angle jump. */
    p = gains(120.0f); s = (BalanceProfile){0};
    Profile_Update(&s, &p, 0.0f, UINT32_MAX - 9U, 0.0f);
    Profile_Update(&s, &p, 0.0f, 10U, 0.0f);
    CHECK(s.command > 0.53f && s.command < 0.55f);
    previous = s.command;
    Profile_Update(&s, &p, 0.0f, 1010U, 0.0f);
    CHECK(fabsf(s.command - previous) <= 0.541f);
    Profile_Reset(&s);
    CHECK(!s.initialized && !s.settled && !s.braking && s.integral == 0.0f);
    CHECK(Profile_Update(&s, &p, 100.0f, 1040U, -9.0f) == -9.0f);
    CHECK(s.velocity == 0.0f);
    /* Regression from t=164940: old slew kept -5.32 deg accelerating tilt
     * for ~200 ms even though raw control already demanded positive braking.
     * These synthetic 20ms samples test the command delay, not plant stability.
     */
    p = gains(60.0f);
    s = (BalanceProfile){0};
    Profile_Update(&s, &p, 84.8305f, 164940U, -5.3179f);
    s.velocity = -98.4441f;
    s.reference = -67.5729f;
    for (uint32_t i = 1; i <= 4; ++i) {
        previous = s.command;
        Profile_Update(&s, &p, 80.0f - 2.3f*i, 164940U + 20U*i, 0.0f);
        CHECK(fabsf(s.command - previous) <= 3.01f);
    }
    CHECK(p.raw_out > 0.0f && s.command > 0.0f);
    /* An overshoot moving away also needs rapid counter-tilt even though
     * the approach-only stopping-distance flag remains zero. */
    p = gains(60.0f); s = (BalanceProfile){0};
    Profile_Update(&s, &p, 90.0f, 0U, 5.0f);
    s.velocity = 120.0f;
    Profile_Update(&s, &p, 92.0f, 20U, 0.0f);
    CHECK(!s.braking && isfinite(s.command) && s.command <= 5.01f);
    CHECK(Profile_AngleFrequency(4.1679f) > 200U);
    CHECK(Profile_AngleFrequency(-4.1679f) == Profile_AngleFrequency(4.1679f));
    CHECK(Profile_AngleFrequency(0.5f) == 200U);
    CHECK(Profile_AngleFrequency(5.0f) == 800U);
    CHECK(Profile_AngleFrequency(31.0f) == 2200U);
    return 0;
}
