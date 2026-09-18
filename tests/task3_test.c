#include "task3.h"
#define CHECK(x) do { if (!(x)) return __LINE__; } while (0)
#define NEAR(x,y,tol) (fabsf((x)-(y)) < (tol))
static PID_TypeDef gains(void)
{
    PID_TypeDef g = {0};
    g.Kp = 0.10f; g.Kd = 0.07f;
    g.output_min = -30.0f; g.output_max = 30.0f;
    return g;
}
int task_test(void)
{
    Task3Reference r = Task3_Reference(0);
    CHECK(NEAR(r.position, 0, 0.001f));
    CHECK(NEAR(r.velocity, 125.6637f, 0.001f));
    r = Task3_Reference(1000);
    CHECK(NEAR(r.position, 80, 0.001f) && fabsf(r.velocity) < 0.001f);
    CHECK(r.acceleration < -197.0f);
    r = Task3_Reference(2000);
    CHECK(fabsf(r.position) < 0.001f && r.velocity < -125.0f);
    r = Task3_Reference(3000);
    CHECK(NEAR(r.position, -80, 0.001f) && r.acceleration > 197.0f);
    CHECK(NEAR(Task3_Reference(4000).position, 0, 0.001f));
    CHECK(NEAR(Task3_Reference(TASK3_PHASE_LEAD_MS).position,
              Task3_Reference(4000U + TASK3_PHASE_LEAD_MS).position, 0.001f));
    CHECK(NEAR(Task3_Reference(4010).position, Task3_Reference(10).position, 0.001f));
    CHECK(fabsf(Task3_Reference(3999).position - Task3_Reference(4000).position) < 0.13f);

    Task3 s;
    PID_TypeDef g = gains();
    Task3_Start(&s, 100U, 1);
    CHECK(s.phase == TASK3_RUNNING && !s.initialized);
    CHECK(NEAR(s.control_reference.position,
               Task3_Reference(TASK3_PHASE_LEAD_MS).position + 7.0f, 0.001f));
    Task3_Update(&s, &g, 0, 99, 0, 0);
    CHECK(!s.initialized && s.samples == 0); /* Pre-start frame. */
    CHECK(Task3_Update(&s, &g, 0, 100, 2, 0) == 2.0f);
    float previous = s.command;
    Task3_Update(&s, &g, 0, 100, 2, 0);
    CHECK(s.samples == 1 && s.command == previous); /* Duplicate. */
    Task3_Update(&s, &g, 0, 122, 2, 0);
    CHECK(s.reference.velocity > 125.0f && g.d_out > 8.0f);
    CHECK(fabsf(s.command - previous) <= 1.541f);

    /* Two ideal measured cycles at ~45 FPS: no hidden endpoint dwell,
     * no 40mm/s cap, no false error violations; bounded motor command. */
    Task3_Start(&s, 100U, 1); g = gains();
    previous = Task3_Update(&s, &g, 0, 100, 0, 0);
    uint32_t last = 0;
    for (uint32_t i = 1; i <= 360; ++i) {
        uint32_t elapsed = i * 4000U / 180U;
        r = Task3_Reference(elapsed);
        float u = Task3_Update(&s, &g, r.position, 100U + elapsed, 0, 0);
        CHECK(s.phase == TASK3_RUNNING && isfinite(u) && fabsf(u) <= 30.0f);
        CHECK(fabsf(u - previous) <= 70.0f*(elapsed-last)*0.001f + 0.001f);
        CHECK(fabsf(s.reference.position) <= 80.001f);
        Task3Reference led = Task3_Reference(elapsed + TASK3_PHASE_LEAD_MS);
        CHECK(NEAR(s.control_reference.position, led.position + 7.0f, 0.001f));
        CHECK(NEAR(s.control_reference.velocity, led.velocity, 0.001f));
        CHECK(NEAR(s.control_reference.acceleration, led.acceleration, 0.001f));
        CHECK(NEAR(g.setpoint, r.position, 0.001f));
        CHECK(NEAR(g.p_out, g.Kp * (led.position + 7.0f - s.position), 0.001f));
        previous = u; last = elapsed;
    }
    CHECK(s.samples == 361 && s.violations == 0 && s.max_error < 0.001f);
    CHECK(s.elapsed_ms == 8000U && s.reference.velocity > 125.0f);

    /* Error statistics use the unfiltered position, inclusive 15mm threshold. */
    Task3_Start(&s, 0, 1); g = gains();
    Task3_Update(&s, &g, -15, 0, 0, 0);
    CHECK(s.violations == 0 && s.max_error == 15.0f);
    Task3_Update(&s, &g, -30, 22, 0, 0);
    CHECK(s.violations == 1 && s.max_error > 30.0f);

    /* Loss is latched; later frames do not silently resume a moving target. */
    Task3_Update(&s, &g, 0, 123, 0, 0);
    CHECK(s.phase == TASK3_VISION_LOST);
    uint32_t count = s.samples;
    Task3_Update(&s, &g, 0, 145, 0, 0);
    CHECK(s.phase == TASK3_VISION_LOST && s.samples == count);
    Task3_Start(&s, 200, 0);
    Task3_Update(&s, &g, 0, 222, 0, 0);
    CHECK(s.phase == TASK3_BAD_START && !s.initialized);
    Task3_Start(&s, 200, 1);
    CHECK(s.max_error == 0 && s.samples == 0);
    Task3_Update(&s, &g, NAN, 222, 0, 0);
    CHECK(s.phase == TASK3_VISION_LOST);

    /* Timestamp wrap does not jump the phase. */
    Task3_Start(&s, UINT32_MAX - 9U, 1); g = gains();
    Task3_Update(&s, &g, 0, UINT32_MAX - 9U, 0, 0);
    Task3_Update(&s, &g, 0, 12U, 0, 0);
    CHECK(s.elapsed_ms == 22 && s.phase == TASK3_RUNNING);
    CHECK(NEAR(s.reference.position, Task3_Reference(22).position, 0.001f));

    /* Isolate feedforward from feedback to check endpoint direction and scale.
     * These are controller tests, not open-loop instructions for the hardware. */
    CHECK(Task3_LimitKa(-1.0f) == 0.0f);
    CHECK(Task3_LimitKa(1.0f) == TASK3_MAX_KA);
    CHECK(Task3_LimitKa(NAN) == 0.0f);
    for (unsigned trial = 0; trial < 3; ++trial) {
        Task3_Start(&s, 0, 1); g = gains(); g.Kp = g.Kd = 0;
        float ka = trial == 0 ? 0 : (trial == 1 ? TASK3_DEFAULT_KA : 1.0f);
        previous = Task3_Update(&s, &g, 0, 0, 0, ka);
        for (uint32_t t = 20; t <= 4000; t += 20) {
            float u = Task3_Update(&s, &g, 0, t, 0, ka);
            CHECK(fabsf(u - previous) <= 1.401f);
            CHECK(fabsf(u) <= 7.7f);
            if (trial == 0) CHECK(NEAR(u, 0.0f, 0.001f) && s.ff == 0);
            CHECK(NEAR(g.raw_out, 1.5f * s.ff, 0.001f));
            /* Verify restoring feed-forward polarity at both extrema. */
            if (trial == 1 && t == 1000) CHECK(u < -1.0f);
            if (trial == 1 && t == 3000) CHECK(u > 1.0f);
            if (trial == 0 && (t == 2000 || t == 4000)) CHECK(NEAR(u, 0.0f, 0.001f));
            previous = u;
        }
    }
    return 0;
}
