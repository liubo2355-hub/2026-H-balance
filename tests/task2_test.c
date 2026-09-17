#include "task2.h"
#define CHECK(x) do { if (!(x)) return __LINE__; } while (0)
static void sample(Task2 *s, uint32_t t, float x, float v)
{
    Task2_Update(s, t, t, x, v, 1, 1);
}
int task_test(void)
{
    Task2 s;
    Task2_Start(&s, 0, 1);
    CHECK(Task2_Target(&s, 0) == 0.0f);
    CHECK(Task2_Target(&s, 400) == 30.0f);
    sample(&s, 700, 60, 0);
    CHECK(!s.timing);
    for (uint32_t t = 800; t <= 1300; t += 100) sample(&s, t, 60, 0);
    CHECK(s.phase == 2 && Task2_Target(&s, 1300) == 60.0f);
    CHECK(Task2_Target(&s, 2000) == 0.0f);
    for (uint32_t t = 2700; t <= 3200; t += 100) sample(&s, t, -60, 0);
    CHECK(s.phase == 3 && Task2_Target(&s, 3200) == -60.0f);
    for (uint32_t t = 4000; t <= 4500; t += 100) sample(&s, t, 0, 0);
    CHECK(s.phase == 4 && s.elapsed_ms == 4500 && s.stable_ms == 500);
    sample(&s, 9000, 0, 0);
    CHECK(s.phase == 4 && s.elapsed_ms == 4500 && Task2_Target(&s, 9000) == 0);

    Task2_Start(&s, 0, 1);
    sample(&s, 800, 50, 10); /* Inclusive position/speed limits. */
    sample(&s, 900, 70, -10);
    CHECK(s.stable_ms == 100);
    sample(&s, 1000, 49.9f, 0);
    CHECK(!s.timing && s.stable_ms == 0);
    sample(&s, 1100, 60, 0);
    sample(&s, 1200, 60, 10.1f);
    CHECK(!s.timing);
    sample(&s, 1300, 60, 0);
    Task2_Update(&s, 1400, 1300, 60, 0, 0, 1);
    CHECK(s.stable_ms == 0);
    Task2_Update(&s, 1420, 1300, 60, 0, 0, 1);
    CHECK(!s.timing);
    sample(&s, 1500, 60, 0);
    Task2_Update(&s, 1600, 1600, 60, 0, 1, 0);
    CHECK(!s.timing);
    sample(&s, 1700, 60, 0);
    sample(&s, 1900, 60, 0);
    CHECK(s.stable_ms == 0); /* Missing frames cannot count as dwell. */
    sample(&s, 6020, 60, 0);
    CHECK(s.phase == 1 && s.stable_ms == 0 && s.elapsed_ms == 6020);
    sample(&s, 7000, -60, 0);
    CHECK(s.phase == 1 && !s.timing);
    for (uint32_t t = 10000; t <= 10500; t += 100) sample(&s, t, 60, 0);
    CHECK(s.phase == 2 && s.elapsed_ms == 10500);
    for (uint32_t t = 20000; t <= 20500; t += 100) sample(&s, t, -60, 0);
    CHECK(s.phase == 3 && s.elapsed_ms == 20500);
    for (uint32_t t = 30000; t <= 30500; t += 100) sample(&s, t, 0, 0);
    CHECK(s.phase == 4 && s.elapsed_ms == 30500 && s.stable_ms == 500);

    Task2_Start(&s, 0, 1);
    sample(&s, 100, 70.0f, 0);
    CHECK(s.phase == 1);
    sample(&s, 200, 70.1f, 0);
    CHECK(s.phase == 7);
    Task2_Start(&s, 0, 1);
    sample(&s, 100, -70.1f, 0);
    CHECK(s.phase == 7);
    Task2_Start(&s, 0, 0);
    sample(&s, 800, 60, 0);
    CHECK(s.phase == 6);
    Task2_Start(&s, 0, 1);
    s.phase = 3; s.ramp_start = 4000;
    for (uint32_t t = 5500; t <= 6000; t += 100) sample(&s, t, 0, 0);
    CHECK(s.phase == 4 && s.elapsed_ms == 6000);
    Task2_Start(&s, UINT32_MAX - 999U, 1);
    for (uint32_t dt = 800; dt <= 1300; dt += 100)
        sample(&s, (UINT32_MAX - 999U) + dt, 60, 0);
    CHECK(s.phase == 2 && s.elapsed_ms == 1300);
    return 0;
}
