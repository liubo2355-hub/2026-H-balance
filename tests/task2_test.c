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
    sample(&s, 500, 51.9f, 100);
    CHECK(s.phase == 1);
    sample(&s, 600, 52, 100); /* No ramp-end, speed or dwell gate. */
    CHECK(s.phase == 2 && !s.timing && s.stable_ms == 0);
    CHECK(Task2_Target(&s, 600) == 52.0f);
    CHECK(Task2_Target(&s, 1300) == -4.0f);
    sample(&s, 1400, -51.9f, -100);
    CHECK(s.phase == 2);
    sample(&s, 1500, -52, -100);
    CHECK(s.phase == 3 && Task2_Target(&s, 1500) == -52.0f);
    sample(&s, 2200, 0, 0);
    CHECK(!s.timing); /* Final zero still waits for ramp completion. */
    for (uint32_t t = 2300; t <= 2800; t += 100) sample(&s, t, 0, 0);
    CHECK(s.phase == 4 && s.elapsed_ms == 2800 && s.stable_ms == 500);
    sample(&s, 9000, 0, 0);
    CHECK(s.phase == 4 && s.elapsed_ms == 2800);

    Task2_Start(&s, 0, 1);
    Task2_Update(&s, 200, 200, 52, 100, 0, 1);
    Task2_Update(&s, 200, 200, 52, 100, 1, 0);
    Task2_Update(&s, 200, 99, 52, 100, 1, 1);
    sample(&s, 300, NAN, 0);
    sample(&s, 400, 52, NAN);
    sample(&s, 500, -52, -100);
    CHECK(s.phase == 1);
    sample(&s, 7000, 51, 0);
    CHECK(s.phase == 1 && s.elapsed_ms == 7000);
    sample(&s, 7100, 58, 80); /* Crossing need not hit exactly 52. */
    CHECK(s.phase == 2 && s.from == 58);
    sample(&s, 7200, 52, 80);
    CHECK(s.phase == 2);
    Task2_Update(&s, 7300, 7300, -52, -80, 0, 1);
    Task2_Update(&s, 7300, 7300, -52, -80, 1, 0);
    Task2_Update(&s, 7300, 7199, -52, -80, 1, 1);
    sample(&s, 7400, -52, NAN);
    CHECK(s.phase == 2);
    sample(&s, 9000, -58, -80);
    CHECK(s.phase == 3 && s.from == -58);

    sample(&s, 9800, 10, 10); /* Inclusive final position/speed limits. */
    sample(&s, 9900, -10, -10);
    CHECK(s.stable_ms == 100);
    sample(&s, 10000, 10.1f, 0);
    CHECK(!s.timing);
    sample(&s, 10100, 0, 10.1f);
    CHECK(!s.timing);
    sample(&s, 10200, 0, 0);
    Task2_Update(&s, 10300, 10200, 0, 0, 0, 1);
    CHECK(s.stable_ms == 0);
    Task2_Update(&s, 10320, 10200, 0, 0, 0, 1);
    CHECK(!s.timing);
    sample(&s, 10400, 0, 0);
    sample(&s, 10600, 0, 0);
    CHECK(s.stable_ms == 0);
    Task2_Update(&s, 10700, 10700, 0, 0, 1, 0);
    CHECK(!s.timing);
    for (uint32_t t = 10800; t <= 11300; t += 100) sample(&s, t, 0, 0);
    CHECK(s.phase == 4 && s.elapsed_ms == 11300);

    Task2_Start(&s, 0, 1);
    sample(&s, 100, 70, 100);
    CHECK(s.phase == 2);
    Task2_Start(&s, 0, 1);
    sample(&s, 100, 70.1f, 0);
    CHECK(s.phase == 7); /* Bounds take precedence over turning. */
    Task2_Start(&s, 0, 1);
    sample(&s, 100, -70.1f, 0);
    CHECK(s.phase == 7);
    Task2_Start(&s, 0, 0);
    sample(&s, 800, 60, 0);
    CHECK(s.phase == 6);
    Task2_Start(&s, UINT32_MAX - 99U, 1);
    sample(&s, 100U, 52, 100);
    CHECK(s.phase == 2 && s.elapsed_ms == 200 && s.ramp_start == 100);
    return 0;
}
