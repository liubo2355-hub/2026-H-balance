/**
 * @copyright (c) 2026 good1example (hzt), hya, cyx. All rights reserved.
 * @date      2026-08-01
 */


/**
 * @file    balance_pid.c
 * @brief   小球平衡位置�?PID 控制实现
 *
 * 控制�? K230 (x_mm, vx_mm_s) �?位置式PID �?目标角度 �?步进电机闭环
 *
 * ================================================================
 * 调参指南 (TUNING GUIDE)
 * ================================================================
 *
 * 步骤 1 �?方向确认:
 *   �?g_balance_kp=0.5, KI=0, KD=0 �?启动平衡 �?观察小球:
 *   - 小球加速远离中�?�?BALANCE_DIRECTION_SIGN 取反
 *   - 小球向中心靠拢但震荡 �?步骤 2
 *
 * 步骤 2 �?比例调节:
 *   逐步增大 g_balance_kp (+0.2/�?:
 *   - 过冲严重 �?Kp 偏大, 回退
 *   - 回中缓慢 �?Kp 偏小, 继续
 *   - 目标: 小球快速回�? 轻微过冲
 *
 * 步骤 3 �?微分阻尼 (位置微分 + 速度反馈):
 *   逐步增大 g_balance_kd (+0.5/�?:
 *   - 震荡衰减�?�?正确, 继续
 *   - 电机高频抖动 �?KD 过大
 *   - 目标: 1-2 个来回稳�?
 *
 * 步骤 4 �?积分消静�?
 *   逐步增大 g_balance_ki (+0.01/�?:
 *   - 停在偏离位置 �?积分不足
 *   - 来回摆动不收�?�?积分过大
 *   - 目标: 精确停在中心 ±1mm
 *
 * 步骤 5 �?动态速度前馈 (可�? 进阶):
 *   启用 g_balance_kff (线性项) + g_balance_kff2 (平方�?:
 *   输出 = KFF*v + KFF2*v*|v|, 速度越快阻尼越大
 *   - 先调 KFF 至低速稳�? 再逐步�?KFF2 抑制高速过�?
 *   - 小球向中心高速运动时提前减�?
 *   - 改善大偏差瞬态响�?
 */

#include "balance_pid.h"
#include "pid.h"
#include "motor.h"
#include "encoder.h"
#include "mspm0_k230_comm.h"
#include "beep.h"
#include <math.h>

/* ================================================================
 * 调参常量
 * ================================================================ */

/* PID 系数 (全局变量, 菜单可调) */
float g_balance_kp   = 0.40f;
float g_balance_ki   = 0.018f;
float g_balance_kd   = 5.0f;
float g_balance_kff  = -0.050f;
float g_balance_kff2 = -0.000f;
// float g_balance_kff  = -0.325f;
// float g_balance_kff2 = -0.002f;

/* 输出方向 (+1 �?-1) */
#define BALANCE_DIRECTION_SIGN   (-1.0f)

/* 机械参数 */
#define BALANCE_NEUTRAL_ANGLE_DEG  39.8f
#define BALANCE_MAX_ANGLE_DEG      30.0f
#define BALANCE_MIN_TARGET_DEG (BALANCE_NEUTRAL_ANGLE_DEG - BALANCE_MAX_ANGLE_DEG)
#define BALANCE_MAX_TARGET_DEG (BALANCE_NEUTRAL_ANGLE_DEG + BALANCE_MAX_ANGLE_DEG)

static float Balance_ClampTarget(float angle)
{
    if (angle > BALANCE_MAX_TARGET_DEG) return BALANCE_MAX_TARGET_DEG;
    if (angle < BALANCE_MIN_TARGET_DEG) return BALANCE_MIN_TARGET_DEG;
    return angle;
}

/* 保护 */
#define BALANCE_ERROR_TIMEOUT_MS   500U
#define BALANCE_DEADZONE_MM        1.0f
#define CL_TOLERANCE_DEG           0.5f
#define CL_START_THRESHOLD_DEG     1.0f   // 滞回: 电机停止时需超过此值才启动
#define CL_STOP_THRESHOLD_DEG      0.3f   // 滞回: 电机运行中需低于此值才停止
#define STUCK_ERROR_MM             8.0f
#define STUCK_WINDOW_MM            6.0f
#define STUCK_SPEED_MM_S           5.0f
#define STUCK_BOOST_DEG            10.0f
#define STUCK_DETECT_MS            500U
#define STUCK_COOLDOWN_MS          500U

/* ================================================================
 * 全局变量 (�?uart.c ISR 更新, balance_pid / key 读取)
 * ================================================================ */

volatile float   g_ball_error_mm     = 0.0f;
volatile float   g_ball_velocity_mm_s = 0.0f;
volatile uint8_t g_ball_data_valid   = 0;
volatile uint8_t g_ball_confidence   = 0;
volatile uint8_t g_ball_status       = 0;
volatile uint32_t g_ball_rx_tick_ms;
volatile uint8_t g_ball_rx_seen, g_debug_vision_status;
static BalanceDebug s_debug;
static uint8_t s_debug_valid, s_debug_fresh, s_debug_saturated;
static float s_debug_ff, s_debug_pre, s_debug_raw;
static uint8_t s_stuck_boost;
static uint32_t s_stuck_since_ms, s_stuck_cooldown_ms;
static float s_stuck_min_pos, s_stuck_max_pos;

/* 系统时间�?(main.c) */
extern volatile uint32_t sys_tick_ms;

/* ================================================================
 * 静态变�?
 * ================================================================ */

/* 平衡控制状态机 */
typedef enum {
    BAL_STATE_IDLE,         // 空闲
    BAL_STATE_PID,          // PID 闭环控制 (含衰减前�?
    BAL_STATE_AUTO_SEQ,     // 自动序列: +50mm(5s) �?-50mm(稳定)
} BalanceState;

/* 自动序列阶段 */
typedef enum {
    AUTO_SEQ_PHASE_0,       // 阶段0: 目标+50mm, 到达+45mm后切�? 不超�?60mm
    AUTO_SEQ_PHASE_1,       // 阶段1: 目标-50mm, 稳定在[-60,-40]
} AutoSeqPhase;

#define AUTO_SEQ_PHASE0_TARGET_MM     60.0f   // 阶段0 目标
#define AUTO_SEQ_PHASE0_MAX_MM        70.0f   // 阶段0 上限 (超过强制回拉)
#define AUTO_SEQ_PHASE0_SWITCH_MM     60.0f   // 球到达此位置后切换到阶段1
#define AUTO_SEQ_PHASE0_BOOST_MM      10.0f   // 斜坡终点过冲�? 补偿稳态误�?
#define AUTO_SEQ_PHASE1_TARGET_MM    -60.0f   // 阶段1 目标
#define AUTO_SEQ_PHASE1_BOOST_MM     -5.0f    // 斜坡终点过冲�?

/* 预动作可调参�?*/
float    g_ball_target_mm        = 0.0f;   // PID 位置目标 (mm), 菜单可调
float    g_pre_action_angle_deg  = 2.0f;   // 预动作抬升角�?a
float    g_pre_action_hold_s     = 5.0f;   // 预动作持续时�?b
uint32_t g_pre_action_delay_ms   = 100U;   // 预动作延�?(ms)

static PID_TypeDef  balance_pid;
static BalanceState s_bal_state       = BAL_STATE_IDLE;
static int          s_go_home         = 0;
static float        s_target_angle    = 0.0f;
static float        s_last_error      = 0.0f;
static float        s_last_velocity   = 0.0f;
static uint32_t     s_timeout_count    = 0;
static uint32_t     s_pre_action_start = 0;  // 预动作起始时�?(ms)
static int          s_car_start_flag   = 0;  // 小车发车标志 (PA31)
static int          s_beep_count       = 0;  // 蜂鸣剩余周期�?
static int          s_last_motor_dir   = -1; // 上次电机方向, -1=未知
static uint32_t     s_last_motor_freq  = 0;  // 上次电机频率, 用于防卡顿守�?

/* 运行时可切换的速度前馈系数 */
static float s_kff  = 0.0f;
static float s_kff2 = 0.0f;

/* 自动序列变量 */
static AutoSeqPhase s_auto_seq_phase       = AUTO_SEQ_PHASE_0;
static uint32_t     s_auto_seq_start_ms    = 0;
static float        s_ramp_start_pos       = 0.0f;  // 阶段切换时的球位�?
static uint32_t     s_ramp_start_ms        = 0;     // 阶段切换时刻
static uint32_t s_task_stable_ms = 0U;

uint32_t g_auto_seq_phase0_ramp_ms = 800U;   // 阶段0 斜坡时长 (ms), 菜单可调
uint32_t g_auto_seq_phase1_ramp_ms = 1500U;  // 阶段1 斜坡时长 (ms), 菜单可调

/* ================================================================
 * 公开实现
 * ================================================================ */

void Balance_Init(void)
{
    PID_Init(&balance_pid);
    balance_pid.Kp = g_balance_kp;
    balance_pid.Ki = g_balance_ki;
    balance_pid.Kd = g_balance_kd;
    balance_pid.setpoint = 0.0f;

    balance_pid.output_max =  BALANCE_MAX_ANGLE_DEG;
    balance_pid.output_min = -BALANCE_MAX_ANGLE_DEG;
    balance_pid.integral_limit = 300.0f;
    balance_pid.integral_sep   = 10.0f;

    s_kff  = g_balance_kff;
    s_kff2 = g_balance_kff2;

    g_ball_error_mm     = 0.0f;
    g_ball_velocity_mm_s = 0.0f;
    g_ball_data_valid   = 0;
    g_ball_confidence   = 0;
    g_ball_status       = 0;

    s_bal_state      = BAL_STATE_IDLE;
    s_car_start_flag = 0;
    s_go_home        = 1;   // 上电后自动归�?
    s_target_angle   = BALANCE_NEUTRAL_ANGLE_DEG;
    s_last_error     = 0.0f;
    s_last_velocity  = 0.0f;
    s_timeout_count  = 0;

    Encoder_SetZero(ENCODER_AXIS_X);
}


void Balance_Control(void)
{
    s_debug_valid = s_debug_fresh = s_debug_saturated = 0U;
    s_debug_ff = s_debug_pre = s_debug_raw = 0.0f;

    if (s_stuck_boost && (fabsf(s_last_error - balance_pid.setpoint) < 5.0f ||
        fabsf(s_last_velocity) > 15.0f)) {
        s_stuck_boost = 0U;
    }
    /* ---- 蜂鸣计数�?---- */
    if (s_beep_count > 0) {
        s_beep_count--;
        if (s_beep_count == 0) Beep_Off();
    }

    /* ---- 状态机分流 ---- */
    switch (s_bal_state) {

    /* PID 闭环: 检�?PA31 上升�?�?启动衰减前馈 */
    case BAL_STATE_PID: {
        int pa31 = (DL_GPIO_readPins(GPIOA, DL_GPIO_PIN_31) != 0) ? 1 : 0;
        if (pa31 && !s_car_start_flag) {
            s_car_start_flag   = 1;
            s_pre_action_start = sys_tick_ms;
            PID_Reset(&balance_pid);
            Beep_On();
            s_beep_count = 3;   // 3 × 20ms = 60ms 蜂鸣
        }
        s_car_start_flag = pa31;
        break;
    }

    /* 自动序列: 两阶段均用斜坡过�? 防过�?*/
    case BAL_STATE_AUTO_SEQ: {
        if (s_auto_seq_phase == AUTO_SEQ_PHASE_0) {
            /* 斜坡: 0 �?+60mm (目标+boost), 线性过�?*/
            uint32_t elapsed = sys_tick_ms - s_auto_seq_start_ms;
            float    t = (float)elapsed / (float)g_auto_seq_phase0_ramp_ms;
            if (t > 1.0f) t = 1.0f;
            balance_pid.setpoint = t * (AUTO_SEQ_PHASE0_TARGET_MM + AUTO_SEQ_PHASE0_BOOST_MM);

            /* 球到�?+38mm 以上: 进入阶段1 */
            if (fabsf(s_last_error - AUTO_SEQ_PHASE0_TARGET_MM) <= 8.0f) {
                if (s_task_stable_ms == 0U) s_task_stable_ms = sys_tick_ms;
                if ((uint32_t)(sys_tick_ms - s_task_stable_ms) < 4000U) break;
                s_task_stable_ms = 0U;
                s_auto_seq_phase = AUTO_SEQ_PHASE_1;
                s_ramp_start_pos = s_last_error;      // 记录当前球位�?
                s_ramp_start_ms  = sys_tick_ms;
                PID_Reset(&balance_pid);
            }
        } else {
            /* 斜坡: 从切换位置过渡到 -55mm (目标+boost) */
            uint32_t ramp_elapsed = sys_tick_ms - s_ramp_start_ms;
            float    t = (float)ramp_elapsed / (float)g_auto_seq_phase1_ramp_ms;
            if (t > 1.0f) t = 1.0f;
            balance_pid.setpoint = s_ramp_start_pos
                                 + t * (AUTO_SEQ_PHASE1_TARGET_MM + AUTO_SEQ_PHASE1_BOOST_MM - s_ramp_start_pos);
            if (fabsf(s_last_error - AUTO_SEQ_PHASE1_TARGET_MM) <= 8.0f) {
                if (s_task_stable_ms == 0U) s_task_stable_ms = sys_tick_ms;
                if ((uint32_t)(sys_tick_ms - s_task_stable_ms) >= 4000U) { Balance_Stop(); return; }
            } else s_task_stable_ms = 0U;
        }
        break;
    }

    default:
        return;
    }

    /* ---- PID 闭环控制 (BAL_STATE_PID / BAL_STATE_AUTO_SEQ 到达此处) ---- */
    float error_mm    = s_last_error;
    float velocity_mm_s = s_last_velocity;
    uint8_t has_new_data = 0;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (g_ball_data_valid) {
        error_mm        = g_ball_error_mm;
        velocity_mm_s   = g_ball_velocity_mm_s;
        g_ball_data_valid = 0;
        has_new_data    = 1;
    }
    if (primask == 0U) __enable_irq();

    s_debug_fresh = has_new_data;
    if (has_new_data) {
        s_timeout_count   = 0;
        s_last_error      = error_mm;
        s_last_velocity   = velocity_mm_s;

        /* Track a bounded position window for the stuck detector. */
        if (s_stuck_cooldown_ms > sys_tick_ms) {
            /* tick wrap-safe cooldown is handled below; this branch is only
             * retained for readability and does not alter the measurement. */
        }
        float stuck_error_mm = error_mm - balance_pid.setpoint;
        if (fabsf(stuck_error_mm) <= STUCK_ERROR_MM ||
            fabsf(velocity_mm_s) > STUCK_SPEED_MM_S ||
            (g_ball_status & K230_STATUS_LOST) != 0U) {
            s_stuck_since_ms = 0U;
            s_stuck_min_pos = error_mm;
            s_stuck_max_pos = error_mm;
        } else if (s_stuck_since_ms == 0U) {
            s_stuck_since_ms = sys_tick_ms;
            s_stuck_min_pos = error_mm;
            s_stuck_max_pos = error_mm;
        } else {
            if (error_mm < s_stuck_min_pos) s_stuck_min_pos = error_mm;
            if (error_mm > s_stuck_max_pos) s_stuck_max_pos = error_mm;
        }
        if (!s_stuck_boost && s_stuck_since_ms != 0U &&
            (uint32_t)(sys_tick_ms - s_stuck_since_ms) >= STUCK_DETECT_MS &&
            (s_stuck_max_pos - s_stuck_min_pos) < STUCK_WINDOW_MM &&
            (uint32_t)(sys_tick_ms - s_stuck_cooldown_ms) >= STUCK_COOLDOWN_MS) {
            s_stuck_boost = 1U;
            s_stuck_cooldown_ms = sys_tick_ms;
        }
    } else {
        s_timeout_count++;
    }

    if (s_timeout_count > (BALANCE_ERROR_TIMEOUT_MS / CL_CTRL_PERIOD_MS)) {
        Motor_Stop(MOTOR_AXIS_X);
        return;
    }

    if (error_mm >  120.0f) error_mm =  120.0f;
    if (error_mm < -120.0f) error_mm = -120.0f;
    if (fabsf(error_mm) < BALANCE_DEADZONE_MM) error_mm = 0.0f;

    float pid_out = PID_Update(&balance_pid, error_mm);
    s_debug_valid = 1U;
    if (balance_pid.raw_out != balance_pid.out) s_debug_saturated |= 1U;
    pid_out *= BALANCE_DIRECTION_SIGN;
    float abs_v = fabsf(velocity_mm_s);
    s_debug_ff = BALANCE_DIRECTION_SIGN * (s_kff * velocity_mm_s
               + s_kff2 * velocity_mm_s * abs_v);
    pid_out += s_debug_ff;

    /* 机械不对称补�? 逆时针方�?重力辅助)降低有效增益, 防止过冲震荡 */
    if (pid_out < 0.0f) {
        pid_out *= 0.75f;
    }

    /* One-shot static-friction kick in the already-selected correction
     * direction. It is released as soon as the ball moves or settles. */
    if (s_stuck_boost && pid_out != 0.0f) {
        pid_out += (pid_out > 0.0f) ? STUCK_BOOST_DEG : -STUCK_BOOST_DEG;
    }

    s_target_angle = BALANCE_NEUTRAL_ANGLE_DEG + pid_out;
    s_debug_raw = s_target_angle;
    s_target_angle = Balance_ClampTarget(s_target_angle);
    if (s_target_angle != s_debug_raw) s_debug_saturated |= 2U;

    /* 预动作衰减前�? PA31后延�?00ms再叠�? 线性衰减至�? PID始终在线 */
    if (s_car_start_flag) {
        uint32_t pa_elapsed = sys_tick_ms - s_pre_action_start;
        if (pa_elapsed >= g_pre_action_delay_ms) {
            uint32_t active_ms = pa_elapsed - g_pre_action_delay_ms;
            float    pa_dur_ms = g_pre_action_hold_s * 1000.0f;
            if (active_ms < (uint32_t)pa_dur_ms) {
                float decay = 1.0f - (float)active_ms / pa_dur_ms;
                s_debug_pre = g_pre_action_angle_deg * decay;
                s_target_angle += s_debug_pre;
                if (s_target_angle > BALANCE_MAX_TARGET_DEG ||
                    s_target_angle < BALANCE_MIN_TARGET_DEG) s_debug_saturated |= 4U;
                /* 叠加后重新钳�?*/
                s_target_angle = Balance_ClampTarget(s_target_angle);
            }
        }
    }

    /* 自动序列阶段0: 若小球超�?60mm, 强制最大回拉角�?*/
    if (s_bal_state == BAL_STATE_AUTO_SEQ && s_auto_seq_phase == AUTO_SEQ_PHASE_0) {
        if (error_mm > AUTO_SEQ_PHASE0_MAX_MM) {
            s_debug_saturated |= 8U;
            s_target_angle = Balance_ClampTarget(BALANCE_NEUTRAL_ANGLE_DEG
                - BALANCE_DIRECTION_SIGN * BALANCE_MAX_ANGLE_DEG);
        }
    }

    float cur_angle = Encoder_GetAngle(ENCODER_AXIS_X);
    float angle_err = s_target_angle - cur_angle;
    while (angle_err >  180.0f) angle_err -= 360.0f;
    while (angle_err < -180.0f) angle_err += 360.0f;

    /* 滞回: 停止时用宽阈值防误触�? 运行中用窄阈值坚持到�?*/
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
    uint32_t freq;
    if      (abs_err > 30.0f) freq = 2200;
    else if (abs_err > 5.0f)  freq = 800;
    else                      freq = 200;
    /* 守卫: 仅未运行/方向�?频率变时重启, 防止每周期停-启卡�?*/
    if (!Motor_IsBusy(MOTOR_AXIS_X) || (int)dir != s_last_motor_dir || freq != s_last_motor_freq) {
        Motor_StartContinuous(freq, dir);
        s_last_motor_dir  = (int)dir;
        s_last_motor_freq = freq;
    }
}


void Balance_Start(void)
{
    PID_Reset(&balance_pid);
    s_bal_state        = BAL_STATE_PID;
    balance_pid.setpoint = g_ball_target_mm;  // 使用菜单设定的目标�?
    s_target_angle     = BALANCE_NEUTRAL_ANGLE_DEG;
    s_timeout_count    = 0;
    s_car_start_flag   = 0;
    s_beep_count       = 0;
    balance_pid.Kp = g_balance_kp;
    balance_pid.Ki = g_balance_ki;
    s_kff  = g_balance_kff;
    s_kff2 = g_balance_kff2;
    K230_Comm_SendStartBalance();
}

void Balance_StartAutoSeq(void)
{
    PID_Reset(&balance_pid);
    s_bal_state         = BAL_STATE_AUTO_SEQ;
    s_auto_seq_phase    = AUTO_SEQ_PHASE_0;
    s_auto_seq_start_ms = sys_tick_ms;
    balance_pid.setpoint = AUTO_SEQ_PHASE0_TARGET_MM;
    balance_pid.Kp = 0.4f;
    balance_pid.Ki = 0.01f;
    s_kff  = -0.15f;
    s_kff2 = -0.001f;
    s_target_angle      = BALANCE_NEUTRAL_ANGLE_DEG;
    s_timeout_count     = 0;
    s_beep_count        = 0;
    K230_Comm_SendStartBalance();
}

void Balance_SetTarget(float mm)
{
    if (mm >  120.0f) mm =  120.0f;
    if (mm < -120.0f) mm = -120.0f;
    g_ball_target_mm = mm;
}

float Balance_GetBallTarget(void) { return g_ball_target_mm; }


void Balance_Stop(void)
{
    if (s_bal_state == BAL_STATE_PID || s_bal_state == BAL_STATE_AUTO_SEQ) {
        K230_Comm_SendStopBalance();
    }
    s_bal_state       = BAL_STATE_IDLE;
    s_car_start_flag  = 0;
    Motor_Stop(MOTOR_AXIS_X);
    s_last_motor_dir  = -1;
    s_last_motor_freq = 0;
    Balance_RequestGoHome();
}


int Balance_IsActive(void)  { return (s_bal_state != BAL_STATE_IDLE); }
int Balance_IsGoingHome(void) { return s_go_home; }

int  Balance_IsWaitingCar(void)  { return 0; }  // 不再有等待状�? 保持兼容
int  Balance_IsPreAction(void)   {
    if (!s_car_start_flag) return 0;
    uint32_t elapsed = sys_tick_ms - s_pre_action_start;
    return (elapsed < (uint32_t)(g_pre_action_hold_s * 1000.0f)) ? 1 : 0;
}
int  Balance_IsPidRunning(void)  { return (s_bal_state == BAL_STATE_PID); }
int  Balance_IsAutoSeq(void)     { return (s_bal_state == BAL_STATE_AUTO_SEQ); }

const char *Balance_GetStateStr(void)
{
    if (Balance_IsPreAction()) return "Pre-Action";
    switch (s_bal_state) {
    case BAL_STATE_PID:         return "PID Control";
    case BAL_STATE_AUTO_SEQ:    return "Auto Seq";
    default:                    return "Idle";
    }
}

/** 获取自动序列当前阶段字符�?(�?OLED 显示) */
const char *Balance_GetAutoSeqPhaseStr(void)
{
    switch (s_auto_seq_phase) {
    case AUTO_SEQ_PHASE_0: return "Phase0: ->+50mm";
    case AUTO_SEQ_PHASE_1: return "Phase1: ->-50mm";
    default:               return "?";
    }
}


void Balance_RequestGoHome(void)
{
    PID_Reset(&balance_pid);
    s_target_angle = BALANCE_NEUTRAL_ANGLE_DEG;
    s_go_home = 1;
}


/**
 * @brief  执行一次回中性角闭环 (每控制周期调�?
 * @return 1=仍在归零�? 0=已到中性角
 */
int Balance_GoHome(void)
{
    if (!s_go_home) return 0;

    float cur_angle = Encoder_GetAngle(ENCODER_AXIS_X);
    float angle_err = BALANCE_NEUTRAL_ANGLE_DEG - cur_angle;
    while (angle_err >  180.0f) angle_err -= 360.0f;
    while (angle_err < -180.0f) angle_err += 360.0f;

    /* 滞回: 停止时用宽阈�? 运行中用窄阈�? 防止归零到位时的边界震荡 */
    if (s_last_motor_dir == -1) {
        if (fabsf(angle_err) <= CL_START_THRESHOLD_DEG) {
            s_go_home = 0;
            return 0;
        }
    } else {
        if (fabsf(angle_err) <= CL_STOP_THRESHOLD_DEG) {
            Motor_Stop(MOTOR_AXIS_X);
            s_last_motor_dir  = -1;
            s_last_motor_freq = 0;
            s_go_home = 0;
            return 0;
        }
    }

    uint8_t dir = (angle_err > 0.0f) ? 1 : 0;
    if ((int)dir != s_last_motor_dir) {
        Motor_Stop(MOTOR_AXIS_X);
        Motor_SetDirection(MOTOR_AXIS_X, dir);
        s_last_motor_dir = dir;
    }

    float abs_err = fabsf(angle_err);
    uint32_t freq;
    if      (abs_err > 30.0f) freq = 2200;
    else if (abs_err > 5.0f)  freq = 800;
    else                      freq = 200;

    /* 守卫: 仅未运行/方向�?频率变时重启 */
    if (!Motor_IsBusy(MOTOR_AXIS_X) || (int)dir != s_last_motor_dir || freq != s_last_motor_freq) {
        Motor_StartContinuous(freq, dir);
        s_last_motor_dir  = (int)dir;
        s_last_motor_freq = freq;
    }

    return 1;
}

float   Balance_GetError(void)        { return s_last_error; }
float   Balance_GetVelocity(void)     { return s_last_velocity; }
float   Balance_GetTargetAngle(void)  { return s_target_angle; }
float   Balance_GetCurrentAngle(void) { return Encoder_GetAngle(ENCODER_AXIS_X); }
uint8_t Balance_GetConfidence(void)   { return g_ball_confidence; }

void Balance_CaptureDebug(uint32_t now, uint32_t dt)
{
    s_debug.t_ms = now;
    s_debug.ctrl_dt = dt;
    if (dt > s_debug.ctrl_max) s_debug.ctrl_max = dt;
    s_debug.active = (uint32_t)Balance_IsActive();
    s_debug.mode = s_debug.active ? (uint32_t)s_bal_state : (s_go_home ? 3U : 0U);
    s_debug.phase = Balance_IsAutoSeq() ? (uint32_t)s_auto_seq_phase + 1U : 0U;
    s_debug.angle = Balance_GetCurrentAngle();
    s_debug.target_angle = s_debug.active ? s_target_angle : BALANCE_NEUTRAL_ANGLE_DEG;
    s_debug.angle_err = s_debug.target_angle - s_debug.angle;
    while (s_debug.angle_err > 180.0f) s_debug.angle_err -= 360.0f;
    while (s_debug.angle_err < -180.0f) s_debug.angle_err += 360.0f;
    s_debug.ball_pos = s_last_error;
    s_debug.ball_vel = s_last_velocity;
    s_debug.ball_target = g_ball_target_mm;
    s_debug.ctrl_target = balance_pid.setpoint;
    s_debug.pid_valid = s_debug.active && s_debug_valid;
    s_debug.new_data = s_debug.active && s_debug_fresh;
    s_debug.rx_timeout = s_debug.active &&
        s_timeout_count > (BALANCE_ERROR_TIMEOUT_MS / CL_CTRL_PERIOD_MS);
    s_debug.pos_err = s_debug.pid_valid ? balance_pid.last_error : 0.0f;
    s_debug.p_out = s_debug.pid_valid ? balance_pid.p_out : 0.0f;
    s_debug.i_out = s_debug.pid_valid ? balance_pid.i_out : 0.0f;
    s_debug.d_out = s_debug.pid_valid ? balance_pid.d_out : 0.0f;
    s_debug.pid_raw = s_debug.pid_valid ? balance_pid.raw_out : 0.0f;
    s_debug.pid_out = s_debug.pid_valid ? balance_pid.out : 0.0f;
    s_debug.ff_out = s_debug.pid_valid ? s_debug_ff : 0.0f;
    s_debug.pre_out = s_debug.pid_valid ? s_debug_pre : 0.0f;
    s_debug.angle_raw = s_debug.pid_valid ? s_debug_raw : 0.0f;
    s_debug.saturated = s_debug.pid_valid ? s_debug_saturated : 0U;
    s_debug.stuck_active = s_stuck_boost;
    s_debug.stuck_elapsed_ms = s_stuck_since_ms ? (uint32_t)(now - s_stuck_since_ms) : 0U;
    s_debug.stuck_range_mm = s_stuck_since_ms ? (s_stuck_max_pos - s_stuck_min_pos) : 0.0f;
    s_debug.kp_used = balance_pid.Kp;
    s_debug.ki_used = balance_pid.Ki;
    s_debug.kd_used = balance_pid.Kd;
    s_debug.kff_used = s_kff;
    s_debug.kff2_used = s_kff2;
    s_debug.motor_busy = Motor_IsBusy(MOTOR_AXIS_X);
    s_debug.motor_dir = Motor_GetDirection(MOTOR_AXIS_X);
    s_debug.motor_freq = Motor_GetFrequency(MOTOR_AXIS_X);
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t tick = g_ball_rx_tick_ms;
    uint8_t seen = g_ball_rx_seen;
    s_debug.confidence = g_ball_confidence;
    s_debug.vision_status = g_debug_vision_status;
    uint32_t sample_now = sys_tick_ms;
    if (primask == 0U) __enable_irq();
    s_debug.data_age = seen ? (uint32_t)(sample_now - tick) : UINT32_MAX;
}

const BalanceDebug *Balance_GetDebug(void) { return &s_debug; }
