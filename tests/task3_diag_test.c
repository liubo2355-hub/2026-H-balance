#include "task3_diag.h"
#define CHECK(x) do { if(!(x)) return __LINE__; } while(0)
char diagnostic_fixture[TASK3_DIAG_LINE_BYTES];
static BalanceDebug snapshot(void)
{
    BalanceDebug s={0};
    s.mode=5;s.phase=1;s.pid_valid=s.new_data=1;
    s.capture_ms=1022;s.sample_rx_ms=1017;s.task_elapsed_ms=17;
    s.camera_ms=0xfffffff0U;s.camera_sequence=65535;s.ctrl_dt=20;
    s.tracking_samples=1;s.sample_status=7;
    s.ball_pos=-12;s.ball_vel=-99;s.profile_velocity=-98.7f;
    s.tracking_error=15.25f;s.tracking_max_error=20.75f;s.tracking_violations=1;
    s.tracking_target_velocity=125.6f;s.pid_raw=-12.34f;s.pid_out=-10.5f;
    s.angle=39.2f;s.target_angle=49.7f;s.p_out=1.23f;s.d_out=-2.34f;
    s.ff_out=0.56f;s.bias_deg=0.78f;
    return s;
}
int task_test(void)
{
    Task3DiagQueue q={0};BalanceDebug s=snapshot();
    Task3Diag_Enqueue(&q,&s);
    CHECK(q.count==1 && !q.dropped);
    Task3Diag_Enqueue(&q,&s);CHECK(q.count==1); /* duplicate */
    CHECK(Task3Diag_Pop(&q,diagnostic_fixture)==TASK3_DIAG_LINE_BYTES);
    CHECK(!q.count && diagnostic_fixture[0]=='D' && diagnostic_fixture[97]=='\n');
    CHECK(Task3Diag_Pop(&q,diagnostic_fixture)==0);
    for(unsigned i=2;i<=9;i++) {s.tracking_samples=i;Task3Diag_Enqueue(&q,&s);}
    CHECK(q.count==8);
    s.tracking_samples=10;Task3Diag_Enqueue(&q,&s);Task3Diag_Enqueue(&q,&s);
    CHECK(q.count==8 && q.dropped==1); /* never retry/block control */
    char line[TASK3_DIAG_LINE_BYTES];Task3Diag_Pop(&q,line);
    s.tracking_samples=11;Task3Diag_Enqueue(&q,&s);CHECK(q.count==8);
    for(unsigned i=0;i<7;i++) Task3Diag_Pop(&q,line);
    const uint8_t *p=q.packets[q.read];
    CHECK(p[20]==1 && p[21]==0); /* dropped count in next accepted packet */
    Task3Diag_Pop(&q,line);
    s.new_data=0;s.tracking_samples=12;Task3Diag_Enqueue(&q,&s);CHECK(!q.count);
    s.new_data=1;s.phase=7;Task3Diag_Enqueue(&q,&s);CHECK(!q.count);
    s.phase=1;s.pid_valid=0;Task3Diag_Enqueue(&q,&s);CHECK(!q.count);
    s=snapshot();s.sample_rx_ms=2017;s.capture_ms=2022; /* task restart */
    Task3Diag_Enqueue(&q,&s);CHECK(q.count==1);Task3Diag_Pop(&q,line);
    s.tracking_samples=2;s.pid_raw=400;s.capture_ms=2;s.sample_rx_ms=0xfffffffdU;
    Task3Diag_Enqueue(&q,&s);p=q.packets[q.read];
    CHECK((p[34]&2) && p[32]==5); /* clipping is explicit; age wraps */
    CHECK(Task3Diag_CRC((const uint8_t*)"123456789",9)==0x29b1U);
    return 0;
}
