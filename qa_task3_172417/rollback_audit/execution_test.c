#define ENCODER_AXIS_X 0
#include "task3_angle.h"
#define MOTOR_AXIS_X 0
#define BAL_STATE_TASK3 5
#define CL_START_THRESHOLD_DEG 1.0f
#define CL_STOP_THRESHOLD_DEG .3f
static int s_last_motor_dir, busy, physical_dir, stops, sets, starts;
static unsigned s_last_motor_freq, physical_freq, sys_tick_ms;
static float s_target_angle, actual_angle, s_debug_pre, s_task3_angle_gain;
static int fresh=1, s_bal_state=5;
static Task3Angle s_task3_angle;
float Encoder_GetAngle(int a){return actual_angle;}
void Motor_Stop(int a){busy=0;stops++;}
void Motor_SetDirection(int a,int d){if(!busy){physical_dir=d;sets++;}}
int Motor_IsBusy(int a){return busy;}
void Motor_StartContinuous(unsigned f,int d){Motor_Stop(0);Motor_SetDirection(0,d);physical_freq=f;busy=1;starts++;}
void old_control(void){
    float cur_angle = Encoder_GetAngle(ENCODER_AXIS_X);
    float angle_err = s_target_angle - cur_angle;
    while (angle_err >  180.0f) angle_err -= 360.0f;
    while (angle_err < -180.0f) angle_err += 360.0f;

    /* 滞回：停止时用宽阈值防误触发，运行中用窄阈值坚持到位 */
    if (s_last_motor_dir == -1) {
        if (fabsf(angle_err) <= CL_START_THRESHOLD_DEG) return;
    } else {
        if (fabsf(angle_err) <= CL_STOP_THRESHOLD_DEG) {
            Motor_Stop(MOTOR_AXIS_X);
            s_last_motor_dir  = -1;
            s_last_motor_freq = 0;
            return;
        }
    }

    uint8_t dir = (angle_err > 0.0f) ? 1 : 0;
    if ((int)dir != s_last_motor_dir) {
        Motor_Stop(MOTOR_AXIS_X);
        Motor_SetDirection(MOTOR_AXIS_X, dir);
        s_last_motor_dir = dir;
    }

    float abs_err = fabsf(angle_err);
    uint32_t freq = Profile_AngleFrequency(abs_err);
    /* 守卫：仅未运行/方向或频率变化时重启，防止每周期停启卡顿 */
    if (!Motor_IsBusy(MOTOR_AXIS_X) || (int)dir != s_last_motor_dir || freq != s_last_motor_freq) {
        Motor_StartContinuous(freq, dir);
        s_last_motor_dir  = (int)dir;
        s_last_motor_freq = freq;
    }
}
void new_control(void){
    float cur_angle = Encoder_GetAngle(ENCODER_AXIS_X);
    float angle_err = s_target_angle - cur_angle;
    while (angle_err >  180.0f) angle_err -= 360.0f;
    while (angle_err < -180.0f) angle_err += 360.0f;

    /* 滞回：停止时用宽阈值防误触发，运行中用窄阈值坚持到位 */
    if (s_bal_state == BAL_STATE_TASK3) {
        s_debug_pre = Task3Angle_Feedforward(&s_task3_angle, s_target_angle,
                                             sys_tick_ms, fresh, s_task3_angle_gain);
        int32_t drive = Task3Angle_Frequency(angle_err, s_debug_pre,
                                             s_last_motor_dir != -1);
        if (!drive) {
            Motor_Stop(MOTOR_AXIS_X);
            s_last_motor_dir = -1;
            s_last_motor_freq = 0;
            return;
        }
        uint8_t direction = drive > 0;
        uint32_t frequency = (uint32_t)(drive > 0 ? drive : -drive);
        if (!Motor_IsBusy(MOTOR_AXIS_X) || direction != s_last_motor_dir ||
            frequency != s_last_motor_freq) {
            Motor_StartContinuous(frequency, direction);
            s_last_motor_dir = direction;
            s_last_motor_freq = frequency;
        }
        return;
    }

    if (s_last_motor_dir == -1) {
        if (fabsf(angle_err) <= CL_START_THRESHOLD_DEG) return;
    } else {
        if (fabsf(angle_err) <= CL_STOP_THRESHOLD_DEG) {
            Motor_Stop(MOTOR_AXIS_X);
            s_last_motor_dir  = -1;
            s_last_motor_freq = 0;
            return;
        }
    }

    uint8_t dir = (angle_err > 0.0f) ? 1 : 0;
    if ((int)dir != s_last_motor_dir) {
        Motor_Stop(MOTOR_AXIS_X);
        Motor_SetDirection(MOTOR_AXIS_X, dir);
        s_last_motor_dir = dir;
    }

    float abs_err = fabsf(angle_err);
    uint32_t freq = Profile_AngleFrequency(abs_err);
    /* 守卫：仅未运行/方向或频率变化时重启，防止每周期停启卡顿 */
    if (!Motor_IsBusy(MOTOR_AXIS_X) || (int)dir != s_last_motor_dir || freq != s_last_motor_freq) {
        Motor_StartContinuous(freq, dir);
        s_last_motor_dir  = (int)dir;
        s_last_motor_freq = freq;
    }
}
int task_test(void){
 for(int running=0;running<2;running++) for(int direction=0;direction<2;direction++)
 for(int f=200;f<=800;f+=50) for(int e=-4000;e<=4000;e++) {
  s_last_motor_dir=running?direction:-1; busy=running; physical_dir=direction;
  physical_freq=f;s_last_motor_freq=running?f:0; s_target_angle=50;
  actual_angle=50-(float)e/100;stops=sets=starts=0;
  old_control();int ob=busy,od=physical_dir,of=physical_freq,os=starts;
  s_last_motor_dir=running?direction:-1;busy=running;physical_dir=direction;
  physical_freq=f;s_last_motor_freq=running?f:0;stops=sets=starts=0;
  Task3Angle_Reset(&s_task3_angle);s_task3_angle_gain=0;sys_tick_ms=20;
  new_control();
  if(busy!=ob || (busy&&(physical_dir!=od || physical_freq!=of)) || starts!=os) return __LINE__;
 }
 return 0;
}
