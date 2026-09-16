#include "task1.h"
#define CHECK(x) do { if (!(x)) return __LINE__; } while (0)
int task_test(void)
{
    Task1 s;
    Task1_Start(&s, 0);
    CHECK(Task1_Target(&s, 0, 3000) == 0.0f);
    CHECK(Task1_Target(&s, 1500, 3000) == 30.0f);
    CHECK(Task1_Target(&s, 3000, 3000) == 60.0f);
    Task1_Update(&s, 1000, 1000, 60, 1, 1, 3000);
    CHECK(s.stable_ms == 0 && !s.timing);
    for (uint32_t t=3000; t<=6000; t+=20) Task1_Update(&s,t,t,52,1,1,3000);
    CHECK(s.phase == 1 && s.stable_ms == 3000);
    Task1_Update(&s,6020,6020,51,1,1,3000);
    CHECK(s.stable_ms == 0 && !s.timing);
    for (uint32_t t=6040; t<=10020; t+=20) Task1_Update(&s,t,t,68,1,1,3000);
    CHECK(s.phase == 1 && s.stable_ms == 3980);
    Task1_Update(&s,10040,10040,68,1,1,3000);
    CHECK(s.phase == 2 && s.stable_ms == 0);
    CHECK(Task1_Target(&s,10040,3000)==60.0f);
    CHECK(Task1_Target(&s,11540,3000)==0.0f);
    CHECK(Task1_Target(&s,13040,3000)==-60.0f);
    for (uint32_t t=13040; t<=15040; t+=20) Task1_Update(&s,t,t,-60,1,1,3000);
    Task1_Update(&s,15060,15060,-60,1,0,3000);
    CHECK(s.stable_ms == 0);
    Task1_Update(&s,15080,15080,-60,1,1,3000);
    Task1_Update(&s,15100,15080,-60,0,1,3000);
    CHECK(s.stable_ms == 0);
    Task1_Update(&s,15200,15080,-60,0,1,3000);
    CHECK(!s.timing);
    for (uint32_t t=15220; t<=19200; t+=20) Task1_Update(&s,t,t,-68,1,1,3000);
    CHECK(s.phase == 2);
    Task1_Update(&s,19220,19220,-52,1,1,3000);
    CHECK(s.phase == 3 && s.stable_ms == 4000);
    CHECK(Task1_Target(&s,20000,3000)==-60.0f);
    /* Restart and unsigned millisecond wrap. */
    Task1_Start(&s,0xfffffff0U);
    for (uint32_t t=0; t<=4000; t+=20) {
        uint32_t now=0xfffffff0U+t;
        Task1_Update(&s,now,now,60,1,1,0);
    }
    CHECK(s.phase == 2);
    Task1_Start(&s,100);
    CHECK(s.phase == 1 && !s.timing && s.stable_ms == 0);
    return 0;
}
