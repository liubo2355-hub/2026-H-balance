#include "task3.h"
#define CHECK(x) do { if (!(x)) return __LINE__; } while (0)
#define NEAR(x,y,tol) (fabsf((x)-(y)) < (tol))
static PID_TypeDef gains(void)
{
    PID_TypeDef g = {0};
    g.Kp = 0.10f; g.Kd = 0.10f;
    g.output_min = -30.0f; g.output_max = 30.0f;
    return g;
}

static int bias_test(void)
{
    Task3 s;
    PID_TypeDef g = gains();
    g.Kp = g.Kd = 0; /* Isolate the extra angle output from P/D/feedforward. */
    Task3_Start(&s, 0, 1);
    Task3_Update(&s, &g, -10, 0, 0, 0);
    float previous_command = 0;
    uint32_t previous_tick = 0;
    for (uint32_t t = 23; t <= 16100; t += 23) {
        float measured = Task3_Reference(t).position - 10;
        Task3_Update(&s, &g, measured, t, 0, 0);
        if (t < 12000) CHECK(s.bias_deg == 0);
        else if (t < 16000) CHECK(NEAR(s.bias_deg, 0.3f, 0.0001f));
        else CHECK(NEAR(s.bias_deg, 0.6f, 0.0001f));
        CHECK(NEAR(g.raw_out, s.bias_deg, 0.0001f));
        CHECK(fabsf(s.command-previous_command) <= 70*(t-previous_tick)*0.001f+0.0001f);
        CHECK(NEAR(s.error, 10, 0.0001f) && s.violations == 0);
        previous_command=s.command; previous_tick=t;
    }
    CHECK(s.bias_cycles == 4 && NEAR(s.cycle_mean_error,10,0.0001f));
    CHECK(NEAR(s.max_error,10,0.0001f)); /* Scoring was not debiased. */
    Task3 saved = s;
    Task3_Update(&s,&g,100,previous_tick,0,0); /* Duplicate cannot change cycle/bias. */
    CHECK(s.bias_deg==saved.bias_deg && s.cycle_error_area==saved.cycle_error_area);
    Task3_Update(&s,&g,0,previous_tick+101,0,0);
    CHECK(s.phase==TASK3_VISION_LOST && s.bias_cycles==saved.bias_cycles);
    Task3_Start(&s,100,1);
    CHECK(s.bias_deg==0 && s.bias_cycles==0 && s.cycle_mean_error==0 && s.cycle_coverage_ms==0);

    /* A late first frame must not fabricate a complete first cycle. */
    Task3_Start(&s,0,1);
    for (uint32_t t=37;t<12050;t+=23)
        Task3_Update(&s,&g,Task3_Reference(t).position-5,t,0,0);
    CHECK(s.bias_cycles==2 && NEAR(s.bias_deg,0.15f,0.0001f));

    /* Time weighting and interpolation at a non-sample cycle boundary:
     * error rises linearly 0 -> 20 mm during 8..12 s; exact mean is 10 mm. */
    Task3_Start(&s,0,1);
    uint32_t prev=8000;
    float error=0;
    for (uint32_t t=8027;t<12050;t+=27) {
        s.elapsed_ms=t; s.error=(float)(t-8000)/200;
        Task3_AccumulateBias(&s,prev,error);
        prev=t; error=s.error;
    }
    CHECK(s.bias_cycles==1 && NEAR(s.cycle_mean_error,10,0.001f));
    CHECK(NEAR(s.bias_deg,0.3f,0.0001f));
    CHECK(s.cycle_coverage_ms==s.elapsed_ms-12000);
    Task3_Start(&s,0,1); prev=8000; error=0;
    for (uint32_t t=8020;t<=16000;t+=20) {
        s.elapsed_ms=t; s.error=20*sinf(1.57079632679f*(float)(t%4000)*0.001f);
        Task3_AccumulateBias(&s,prev,error); prev=t; error=s.error;
    }
    CHECK(s.bias_cycles==2 && fabsf(s.bias_deg)<0.0001f);

    /* Both saturation directions: block windup but permit reverse unloading.
     * A brief saturation anywhere in the cycle is remembered. */
    for (unsigned negative=0;negative<2;negative++) {
        float sign=negative ? -1.0f : 1.0f;
        Task3_Start(&s,0,1); s.bias_deg=sign*0.4f;
        prev=8000; error=sign*10;
        for (uint32_t t=8020;t<=12000;t+=20) {
            s.output_limit_flags=t==9000 ? (negative ? 2U : 1U) : 0U;
            s.elapsed_ms=t; s.error=error;
            Task3_AccumulateBias(&s,prev,error); prev=t;
        }
        CHECK(NEAR(s.bias_deg,sign*0.4f,0.0001f) && s.bias_blocked);
        error=-sign*10;
        for (uint32_t t=12020;t<=16000;t+=20) {
            s.output_limit_flags=negative ? 2U : 1U;
            s.elapsed_ms=t; s.error=error;
            Task3_AccumulateBias(&s,prev,error); prev=t;
        }
        CHECK(NEAR(s.bias_deg,sign*0.1f,0.0001f) && !s.bias_blocked);
        s.bias_deg=sign*1.95f; s.output_limit_flags=0;
        error=sign*100;
        for (uint32_t t=16020;t<=20000;t+=20) {
            s.elapsed_ms=t; s.error=error;
            Task3_AccumulateBias(&s,prev,error); prev=t;
        }
        CHECK(NEAR(s.bias_deg,sign*2.0f,0.0001f) && s.bias_blocked);
    }

    /* Real controller saturation feeds the same anti-windup state. */
    Task3_Start(&s,0,1); g=gains(); g.Kp=1; g.Kd=0;
    for(uint32_t t=0;t<=12000;t+=50)
        Task3_Update(&s,&g,Task3_Reference(t).position-50,t,0,0);
    CHECK(s.bias_cycles==3 && s.bias_deg==0 && s.bias_blocked);
    CHECK(s.output_limit_flags & 1U);

    /* Absolute MCU timestamp wrap must not shift task-cycle boundaries. */
    uint32_t start=UINT32_MAX-100;
    Task3_Start(&s,start,1); g=gains(); g.Kp=g.Kd=0;
    for(uint32_t elapsed=0;elapsed<=12000;elapsed+=50)
        Task3_Update(&s,&g,Task3_Reference(elapsed).position+10,start+elapsed,0,0);
    CHECK(s.elapsed_ms==12000 && s.bias_cycles==3 && NEAR(s.bias_deg,-0.3f,0.0001f));
    return 0;
}

int task_test(void)
{
    int bias_result=bias_test();
    if (bias_result) return bias_result;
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
               Task3_Reference(TASK3_PHASE_LEAD_MS).position + TASK3_CONTROL_OFFSET_MM, 0.001f));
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
        CHECK(NEAR(s.control_reference.position, led.position + TASK3_CONTROL_OFFSET_MM, 0.001f));
        CHECK(NEAR(s.control_reference.velocity, led.velocity, 0.001f));
        CHECK(NEAR(s.control_reference.acceleration, led.acceleration, 0.001f));
        CHECK(NEAR(g.setpoint, r.position, 0.001f));
        CHECK(NEAR(g.p_out, g.Kp * (led.position + TASK3_CONTROL_OFFSET_MM - s.position), 0.001f));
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
    CHECK(Task3_LimitKa(1.0f) == 1.0f);
    CHECK(Task3_LimitKa(NAN) == 0.0f);
    for (unsigned trial = 0; trial < 3; ++trial) {
        Task3_Start(&s, 0, 1); g = gains(); g.Kp = g.Kd = 0;
        float ka = trial == 0 ? 0 : (trial == 1 ? TASK3_DEFAULT_KA : 1.0f);
        s.negative_ka = ka;
        previous = Task3_Update(&s, &g, 0, 0, 0, ka);
        for (uint32_t t = 20; t <= 4000; t += 20) {
            float u = Task3_Update(&s, &g, 0, t, 0, ka);
            CHECK(fabsf(u - previous) <= 1.401f);
            CHECK(fabsf(u) <= 30.001f);
            if (trial == 0) CHECK(NEAR(u, 0.0f, 0.001f) && s.ff == 0);
            CHECK(NEAR(g.raw_out, 1.5f * s.ff, 0.001f));
            /* Verify restoring feed-forward polarity at both extrema. */
            if (trial == 1 && t == 1000) CHECK(u < -1.0f);
            if (trial == 1 && t == 3000) CHECK(u > 1.0f);
            if (trial == 0 && (t == 2000 || t == 4000)) CHECK(NEAR(u, 0.0f, 0.001f));
            previous = u;
        }
    }

    /* Ka+ and Ka- are independent values selected by reference position. */
    Task3_Start(&s, 0, 1); g = gains(); g.Kp = g.Kd = 0;
    s.negative_ka = 0.025f;
    Task3_Update(&s, &g, 0, 0, 0, 0.021f);
    for (uint32_t t = 20; t <= 1000; t += 20)
        Task3_Update(&s, &g, 0, t, 0, 0.021f);
    CHECK(NEAR(s.ka_used, 0.021f, 0.000001f));
    for (uint32_t t = 1020; t <= 3000; t += 20)
        Task3_Update(&s, &g, 0, t, 0, 0.021f);
    CHECK(NEAR(s.ka_used, 0.025f, 0.000001f));
    return 0;
}
