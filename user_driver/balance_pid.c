/**
 * @copyright (c) 2026 good1example (hzt), hya, cyx. All rights reserved.
 * @date      2026-08-01
 */

/*
 * 小球平衡：外环（视觉 mm）→ 梁倾角指令（deg）→ 内环（编码器 + D36A STEP）。
 *
 * 分层
 *   外环：仅在新且有效的 K230 帧上更新（约 50 fps）。TASK1/2 走 Profile 距离-速度规划；
 *         TASK3 走独立 PD+Ka（无 Ki）。无新帧时保持上一拍倾角，只跑内环。
 *   内环：每 20 ms。angle_err = 目标角 − 编码器；STEP 频率 ≈ 160 Hz/°，夹在 200~800 Hz。
 *         滞回 1.0° 才启动、0.3° 才停，方向变化先停再改 DIR。
 *   映射：target = 38.7 + (−1)*u。正 u 对应减小编码器目标角。
 *         上电 Encoder_SetZero，机械中性指令为 38.7°；相对中性角 ±30° 限幅。
 *
 * 调参原则（一次只动一类，改完重启对应任务，用 serial_monitor 看 tracking_error）
 *   1. 先机械：确认方向符号、中性角、限位不碰。方向反了先改 BALANCE_DIRECTION_SIGN。
 *   2. TASK1/2（点到点）：先 PROFILE_ACCEL / MAX_SPEED，再 Kp、Kv(=Kd)、Ki。
 *      到位抖 → 降 Kp 或加强 settled 区；到不了/爬行 → 略加 Kp 或 TASK1 端点辅助。
 *      过冲 → 提前制动（ACCEL）或加大 Kv。斜坡时间只改轨迹，不改正则化增益。
 *   3. TASK3（±80 mm / 4 s，|e|≤15 mm，启动瞬态计入）：
 *      评分轨迹永远是 80*sin(ωt)，ω=π/2。控制轨迹另加相位超前与 CONTROL_OFFSET。
 *      顺序：OFFSET（消直流偏）→ Lead+/Lead−（消滞后）→ Kp → Kv → Ka+/Ka− → 周期 bias。
 *      菜单改 Lead/Ka 后必须重新 Start TASK3 才快照进运行态。
 *      回程超差需结合速度反馈、75°/s 指令限速和内环跟随误差分析，不能仅凭位置误差定因。
 *      终稿1仅在 TASK3 内环启用 Angle FF=0.2；它与外环加速度前馈 Ka 是两条不同路径。
 *      饱和时禁止同向再累 bias，避免积分冲限位。
 *   4. 判据：看 RMS、最大 |e|、超 15 mm 比例、相位，不要只看平均误差。全程含启动。
 *
 * 符号对照（菜单名）
 *   Kp     deg/mm          位置误差
 *   Kv     deg/(mm/s)      速度误差；结构体字段叫 Kd，不是离散 de/dt
 *   Ki     仅 Profile      TASK3 强制 0
 *   Ka+/−  deg/(mm/s²)     加速度前馈，按未超前参考位置的正/负半周切换
 *   Lead   ms              控制参考相对评分正弦的超前，补偿视觉+内环延迟
 */

#include "balance_pid.h"
#include "pid.h"
#include "balance_profile.h"
#include "task1.h"
#include "task2.h"
#include "task3.h"
#include "task3_angle.h"
#include "motor.h"
#include "encoder.h"
#include "mspm0_k230_comm.h"
#include "beep.h"
#include <math.h>

/* ================================================================
 * 调参常量
 * ================================================================ */

/* PID 系数 (全局变量, 菜单可调) */
float g_balance_kp = 0.080f;
float g_balance_ki = 0.035f;
float g_balance_kd = 0.080f;
float g_balance_kff = 0.0f;
float g_balance_kff2 = 0.0f;

// TASK 1 独立调参（与普通模式互不影响）
float g_task1_kp = 0.10f;
float g_task1_ki = 0.035f;
float g_task1_kd = 0.07f;
float g_task1_kff = 0.0f;
float g_task1_kff2 = 0.0f;

/* 输出方向符号（+1 或 -1），用于把控制器输出映射到电机角度 */
#define BALANCE_DIRECTION_SIGN   (-1.0f)

/* 机械参数 */
#define BALANCE_NEUTRAL_ANGLE_DEG  38.7f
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
#define CL_TOLERANCE_DEG           0.5f
#define CL_START_THRESHOLD_DEG     1.0f   // 滞回: 电机停止时需超过此值才启动
#define CL_STOP_THRESHOLD_DEG      0.3f   // 滞回: 电机运行中需低于此值才停止

/* ================================================================
 * 全局变量（由 uart.c ISR 更新，balance_pid / key 读取）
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

/* 系统时间戳（main.c） */
extern volatile uint32_t sys_tick_ms;

/* ================================================================
 * 静态变量
 * ================================================================ */

/* 平衡控制状态机 */
typedef enum {
    BAL_STATE_IDLE,         // 空闲
    BAL_STATE_PID,          // 普通模式：profile 闭环
    BAL_STATE_AUTO_SEQ,     // TASK 1：+65 mm → -60 mm，各端连续稳定 4 s
    BAL_STATE_TASK2 = 4,    // TASK 2：O → +60 → -60 → O
    BAL_STATE_TASK3 = 5,    // TASK 3：±80 mm / 4 s 正弦跟踪
} BalanceState;

/* 菜单目标与遗留预动作参数（预动作已不再使用，保留兼容） */
float    g_ball_target_mm        = 0.0f;   // PID 位置目标 (mm), 菜单可调
float    g_pre_action_angle_deg  = 2.0f;   // 预动作抬升角度 a（遗留，未使用）
float    g_pre_action_hold_s     = 5.0f;   // 预动作持续时间 b（遗留，未使用）
uint32_t g_pre_action_delay_ms   = 100U;   // 预动作延时 (ms)（遗留，未使用）

static PID_TypeDef  balance_pid; /* 增益与遥测字段；外环用 Profile/Task3，不调用 PID_Update */
static BalanceProfile s_profile;
static BalanceState s_bal_state       = BAL_STATE_IDLE;
static int          s_go_home         = 0;
static float        s_target_angle    = 0.0f;
static float        s_last_error      = 0.0f;
static float        s_last_velocity   = 0.0f;
static uint32_t     s_timeout_count    = 0;
static int          s_car_start_flag   = 0;  // 小车发车标志 (PA31)
static int          s_beep_count       = 0;  // 蜂鸣剩余控制周期数
static int          s_last_motor_dir   = -1; // 上次电机方向, -1=未知
static uint32_t     s_last_motor_freq  = 0;  // 上次电机频率，防每周期停启卡顿

/* 任务实例与 TASK 3 当前 Ka */
static Task1 s_task1;
static Task2 s_task2;
static Task3 s_task3;
static Task3Angle s_task3_angle;
static float s_task3_ka;
/* TASK 3 默认增益（上板试调初值）；Lead/Ka− 在 StartTask3 快照，运行中改菜单无效 */
float g_task3_kp = 0.10f;
float g_task3_kv = 0.10f;
float g_task3_ka = TASK3_DEFAULT_KA;
float g_task3_ka_negative = TASK3_NEGATIVE_KA;
uint32_t g_task3_lead_pos_ms = TASK3_PHASE_LEAD_POS_MS;
uint32_t g_task3_lead_neg_ms = TASK3_PHASE_LEAD_NEG_MS;
float g_task2_kp = 0.10f;
float g_task2_ki = 0.035f;
float g_task2_kd = 0.07f;
float g_task2_kff = 0.0f;
float g_task2_kff2 = 0.0f;
uint32_t g_auto_seq_phase0_ramp_ms = 3000U;
uint32_t g_auto_seq_phase1_ramp_ms = 3000U;

void Balance_Init(void)
{
    PID_Init(&balance_pid);
    Profile_Reset(&s_profile);
    balance_pid.Kp = g_balance_kp;
    balance_pid.Ki = g_balance_ki;
    balance_pid.Kd = g_balance_kd;
    balance_pid.setpoint = 0.0f;

    balance_pid.output_max =  BALANCE_MAX_ANGLE_DEG;
    balance_pid.output_min = -BALANCE_MAX_ANGLE_DEG;
    balance_pid.integral_limit = 300.0f;
    balance_pid.integral_sep   = 10.0f;

    g_ball_error_mm     = 0.0f;
    g_ball_velocity_mm_s = 0.0f;
    g_ball_data_valid   = 0;
    g_ball_confidence   = 0;
    g_ball_status       = 0;

    s_bal_state      = BAL_STATE_IDLE;
    s_car_start_flag = 0;
    s_go_home        = 1;   // 上电后自动回中性角
    s_target_angle   = BALANCE_NEUTRAL_ANGLE_DEG;
    s_last_error     = 0.0f;
    s_last_velocity  = 0.0f;
    s_timeout_count  = 0;
    Task3Angle_Reset(&s_task3_angle);

    Encoder_SetZero(ENCODER_AXIS_X); /* 软件零点=初始化位姿；中性指令为 38.7° */
}


/* 视觉无效/丢失：停电机并重置估计器；恢复时从当前实测角度接续，避免跳变。 */
static void Balance_VisionStop(void)
{
    Motor_Stop(MOTOR_AXIS_X);
    s_last_motor_dir = -1;
    s_last_motor_freq = 0U;
    Profile_Reset(&s_profile);
    PID_Reset(&balance_pid);
    s_target_angle = Balance_ClampTarget(Encoder_GetAngle(ENCODER_AXIS_X));
}

void Balance_Control(void)
{
    s_debug_valid = s_debug_fresh = s_debug_saturated = 0U;
    s_debug_ff = s_debug_pre = s_debug_raw = 0.0f;
    if (s_beep_count > 0 && --s_beep_count == 0) Beep_Off();
    if (s_bal_state == BAL_STATE_IDLE) return;
    if (s_bal_state == BAL_STATE_TASK2 && s_task2.phase == 6U) {
        Balance_VisionStop();
        return;
    }

    if (s_bal_state == BAL_STATE_TASK3 && s_task3.phase != TASK3_RUNNING) {
        Balance_VisionStop();
        return;
    }

    float position = s_last_error;
    float velocity = s_last_velocity;
    uint8_t fresh = 0U;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t sample_tick = g_ball_rx_tick_ms;
    uint8_t status = g_debug_vision_status;
    uint8_t seen = g_ball_rx_seen;
    if (g_ball_data_valid) {
        position = g_ball_error_mm;
        velocity = g_ball_velocity_mm_s;
        g_ball_data_valid = 0U;
        fresh = 1U;
    }
    if (mask == 0U) __enable_irq();
    uint32_t age = (uint32_t)(sys_tick_ms - sample_tick);
    int valid = seen && K230_DATA_VALID(status) &&
        !(status & (K230_STATUS_PREDICTED | K230_STATUS_HELD)) &&
        isfinite(position) && isfinite(velocity);
    s_debug_fresh = fresh;
    s_timeout_count = seen ? age / CL_CTRL_PERIOD_MS : BALANCE_ERROR_TIMEOUT_MS / CL_CTRL_PERIOD_MS + 1U;

    /* 轨迹由 TaskN 维护。TASK1/2 把 setpoint 当 Profile 终点；TASK3 评分正弦只写遥测 setpoint。 */
    if (s_bal_state == BAL_STATE_AUTO_SEQ) {
        uint32_t duration = s_task1.phase == 1U ? g_auto_seq_phase0_ramp_ms : g_auto_seq_phase1_ramp_ms;
        Task1_Update(&s_task1, sys_tick_ms, sample_tick, position, fresh, valid, duration);
        balance_pid.setpoint = Task1_Target(&s_task1, sys_tick_ms,
            s_task1.phase == 1U ? g_auto_seq_phase0_ramp_ms : g_auto_seq_phase1_ramp_ms);
    } else if (s_bal_state == BAL_STATE_TASK2) {
        Task2_Update(&s_task2, sys_tick_ms, sample_tick, position, velocity,
                     fresh, valid && age <= 100U);
        balance_pid.setpoint = Task2_Target(&s_task2, sys_tick_ms);
    } else if (s_bal_state == BAL_STATE_TASK3) {
        balance_pid.setpoint = Task3_Reference(sys_tick_ms - s_task3.start).position;
    } else {
        balance_pid.setpoint = g_ball_target_mm;
    }
    if (!valid || age > ((s_bal_state == BAL_STATE_TASK2 || s_bal_state == BAL_STATE_TASK3)
                         ? 100U : BALANCE_ERROR_TIMEOUT_MS)) {
        if (s_bal_state == BAL_STATE_TASK3) Task3_Fault(&s_task3);
        Balance_VisionStop();
        return;
    }
    if (fresh) {
        s_last_error = position;
        s_last_velocity = velocity;
        /* seed：把当前实测梁角映回控制器 u，避免外环首拍从 0 甩目标角。 */
        float seed = BALANCE_DIRECTION_SIGN *
            (Encoder_GetAngle(ENCODER_AXIS_X) - BALANCE_NEUTRAL_ANGLE_DEG);
        float output;
        if (s_bal_state == BAL_STATE_TASK3) {
            output = Task3_Update(&s_task3, &balance_pid, position, sample_tick, seed, s_task3_ka);
            if (s_task3.phase != TASK3_RUNNING) {
                Balance_VisionStop();
                return;
            }
        } else {
            output = Profile_Update(&s_profile, &balance_pid, position, sample_tick, seed);
            if (s_bal_state == BAL_STATE_AUTO_SEQ) {
                output += Task1_EndAssist(&s_task1, position, velocity);
                output = Profile_Clamp(output, balance_pid.output_min, balance_pid.output_max);
            }
        }
        s_target_angle = Balance_ClampTarget(BALANCE_NEUTRAL_ANGLE_DEG + BALANCE_DIRECTION_SIGN * output);
    }
    /* 无新视觉帧：保持外环倾角指令，仅继续内环角度跟踪；不对旧位置再积分/微分。 */
    if (!(s_bal_state == BAL_STATE_TASK3 ? s_task3.initialized : s_profile.initialized)) {
        Balance_VisionStop();
        return;
    }
    s_debug_valid = 1U;
    if (s_bal_state == BAL_STATE_TASK3) s_debug_ff = s_task3.ff;
    if (balance_pid.raw_out > balance_pid.output_max || balance_pid.raw_out < balance_pid.output_min)
        s_debug_saturated |= 1U;
    s_debug_raw = s_target_angle;

    /* 内环：TASK3 合成角度反馈和目标角速度前馈；其他模式走后面的比例追角路径。 */
    float cur_angle = Encoder_GetAngle(ENCODER_AXIS_X);
    float angle_err = s_target_angle - cur_angle;
    while (angle_err >  180.0f) angle_err -= 360.0f;
    while (angle_err < -180.0f) angle_err += 360.0f;

    /* 滞回：停止时用宽阈值防误触发，运行中用窄阈值坚持到位 */
    if (s_bal_state == BAL_STATE_TASK3) {
        s_debug_pre = Task3Angle_Feedforward(&s_task3_angle, s_target_angle,
                                             sys_tick_ms, fresh,
                                             TASK3_ANGLE_DEFAULT_GAIN);
        int32_t signed_freq = Task3Angle_Frequency(
            angle_err, s_debug_pre, s_last_motor_dir != -1);
        if (signed_freq == 0) {
            if (s_last_motor_dir != -1) Motor_Stop(MOTOR_AXIS_X);
            s_last_motor_dir = -1;
            s_last_motor_freq = 0U;
            return;
        }

        uint8_t ff_dir = signed_freq > 0 ? 1U : 0U;
        uint32_t ff_freq = (uint32_t)(signed_freq > 0 ? signed_freq : -signed_freq);
        if ((int)ff_dir != s_last_motor_dir) {
            Motor_Stop(MOTOR_AXIS_X);
            Motor_SetDirection(MOTOR_AXIS_X, ff_dir);
            s_last_motor_dir = (int)ff_dir;
        }
        if (!Motor_IsBusy(MOTOR_AXIS_X) ||
            (int)ff_dir != s_last_motor_dir || ff_freq != s_last_motor_freq) {
            Motor_StartContinuous(ff_freq, ff_dir);
            s_last_motor_dir = (int)ff_dir;
            s_last_motor_freq = ff_freq;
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


void Balance_Start(void)
{
    PID_Reset(&balance_pid);
    Profile_Reset(&s_profile);
    s_bal_state        = BAL_STATE_PID;
    balance_pid.setpoint = g_ball_target_mm;  // 使用菜单设定的目标位置
    s_target_angle     = BALANCE_NEUTRAL_ANGLE_DEG;
    s_timeout_count    = 0;
    s_car_start_flag   = 0;
    s_beep_count       = 0;
    balance_pid.Kp = g_balance_kp;
    balance_pid.Ki = g_balance_ki;
    balance_pid.Kd = g_balance_kd;
    K230_Comm_SendStartBalance();
}

void Balance_StartAutoSeq(void)
{
    PID_Reset(&balance_pid);
    Profile_Reset(&s_profile);
    s_bal_state         = BAL_STATE_AUTO_SEQ;
    Task1_Start(&s_task1, sys_tick_ms);
    balance_pid.setpoint = 0.0f;
    s_car_start_flag = 0;
    s_go_home = 0;
    balance_pid.Kp = g_task1_kp;
    balance_pid.Ki = g_task1_ki;
    balance_pid.Kd = g_task1_kd;
    s_target_angle      = BALANCE_NEUTRAL_ANGLE_DEG;
    s_timeout_count     = 0;
    s_beep_count        = 0;
    K230_Comm_SendStartBalance();
}

void Balance_StartTask2(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t now = sys_tick_ms;
    uint8_t status = g_debug_vision_status;
    int ready = g_ball_rx_seen && (uint32_t)(now - g_ball_rx_tick_ms) <= 100U &&
        K230_DATA_VALID(status) && !(status & (K230_STATUS_PREDICTED | K230_STATUS_HELD)) &&
        isfinite(g_ball_error_mm) && fabsf(g_ball_error_mm) <= 10.0f &&
        isfinite(g_ball_velocity_mm_s) && fabsf(g_ball_velocity_mm_s) <= 10.0f;
    s_last_error = g_ball_error_mm;
    s_last_velocity = g_ball_velocity_mm_s;
    if (mask == 0U) __enable_irq();
    PID_Reset(&balance_pid);
    Profile_Reset(&s_profile);
    Task2_Start(&s_task2, now, ready);
    s_bal_state = BAL_STATE_TASK2;
    balance_pid.setpoint = 0.0f;
    balance_pid.Kp = g_task2_kp;
    balance_pid.Ki = g_task2_ki;
    balance_pid.Kd = g_task2_kd;
    s_target_angle = BALANCE_NEUTRAL_ANGLE_DEG;
    s_go_home = s_car_start_flag = 0;
    s_timeout_count = 0U;
    Motor_Stop(MOTOR_AXIS_X);
    s_last_motor_dir = -1;
    s_last_motor_freq = 0U;
    K230_Comm_SendStartBalance();
}

void Balance_StartTask3(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t now = sys_tick_ms;
    uint8_t status = g_debug_vision_status;
    int ready = g_ball_rx_seen && (uint32_t)(now - g_ball_rx_tick_ms) <= TASK3_VISION_AGE_MS &&
        K230_DATA_VALID(status) && !(status & (K230_STATUS_PREDICTED | K230_STATUS_HELD)) &&
        isfinite(g_ball_error_mm) && fabsf(g_ball_error_mm) <= 10.0f &&
        isfinite(g_ball_velocity_mm_s) && fabsf(g_ball_velocity_mm_s) <= 10.0f;
    s_last_error = g_ball_error_mm;
    s_last_velocity = g_ball_velocity_mm_s;
    if (mask == 0U) __enable_irq();
    PID_Reset(&balance_pid);
    Profile_Reset(&s_profile);
    Task3_Start(&s_task3, now, ready);
    s_task3.lead_pos_ms = g_task3_lead_pos_ms;
    s_task3.lead_neg_ms = g_task3_lead_neg_ms;
    s_task3.control_reference = Task3_Reference(s_task3.lead_pos_ms);
    s_task3.control_reference.position += TASK3_CONTROL_OFFSET_MM;
    Task3Angle_Reset(&s_task3_angle);
    s_bal_state = BAL_STATE_TASK3;
    balance_pid.setpoint = 0.0f;
    balance_pid.Kp = g_task3_kp;
    balance_pid.Ki = 0.0f;
    balance_pid.Kd = g_task3_kv;
    g_task3_ka = Task3_LimitKa(g_task3_ka);
    g_task3_ka_negative = Task3_LimitKa(g_task3_ka_negative);
    s_task3_ka = g_task3_ka;
    s_task3.negative_ka = g_task3_ka_negative;
    s_target_angle = BALANCE_NEUTRAL_ANGLE_DEG;
    s_go_home = s_car_start_flag = s_beep_count = 0;
    s_timeout_count = 0U;
    Motor_Stop(MOTOR_AXIS_X);
    s_last_motor_dir = -1;
    s_last_motor_freq = 0U;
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
    if (s_bal_state != BAL_STATE_IDLE) {
        K230_Comm_SendStopBalance();
    }
    s_bal_state       = BAL_STATE_IDLE;
    s_car_start_flag  = 0;
    Motor_Stop(MOTOR_AXIS_X);
    s_last_motor_dir  = -1;
    s_last_motor_freq = 0;
    Balance_RequestGoHome();
}


int Balance_IsTask2Running(void) { return s_bal_state == BAL_STATE_TASK2 && s_task2.phase <= 3U; }

int Balance_IsTask3Running(void) { return s_bal_state == BAL_STATE_TASK3 && s_task3.phase == TASK3_RUNNING; }

int Balance_IsActive(void)  { return (s_bal_state != BAL_STATE_IDLE); }
int Balance_IsGoingHome(void) { return s_go_home; }

int  Balance_IsWaitingCar(void)  { return 0; }  // 遗留接口：已无等待发车状态，恒返回 0
int  Balance_IsPreAction(void) { return 0; } /* 遗留接口：当前 profile 无预动作，恒返回 0 */
int  Balance_IsPidRunning(void)  { return (s_bal_state == BAL_STATE_PID); }
int  Balance_IsAutoSeq(void)     { return (s_bal_state == BAL_STATE_AUTO_SEQ || s_bal_state == BAL_STATE_TASK2 || s_bal_state == BAL_STATE_TASK3); }

const char *Balance_GetStateStr(void)
{
    if (Balance_IsPreAction()) return "Pre-Action";
    switch (s_bal_state) {
    case BAL_STATE_PID:         return "Profile Control";
    case BAL_STATE_AUTO_SEQ:    return "TASK 1";
    case BAL_STATE_TASK2:       return "TASK 2";
    case BAL_STATE_TASK3:       return "TASK 3";
    default:                    return "Idle";
    }
}

/** 获取自动序列当前阶段字符串（供 OLED 显示） */
const char *Balance_GetAutoSeqPhaseStr(void)
{
    if (s_bal_state == BAL_STATE_TASK3) {
        if (s_task3.phase == TASK3_RUNNING) return "Sine +/-80mm 4s";
        if (s_task3.phase == TASK3_VISION_LOST) return "Vision lost; retry";
        return "Place at O; retry";
    }
    if (s_bal_state == BAL_STATE_TASK2) {
        switch (s_task2.phase) {
        case 1U: return "Task2: +60mm";
        case 2U: return "Task2: -60mm";
        case 3U: return "Task2: O";
        case 4U: return "Task2: DONE";
        case 5U: return "Task2: TIMEOUT";
        case 7U: return "Task2: OVER 70mm";
        default: return "Place at O; retry";
        }
    }
    switch (s_task1.phase) {
    case 1U: return "Task1: +65mm";
    case 2U: return "Task1: -60mm";
    case 3U: return "Task1: DONE";
    default: return "Task1: idle";
    }
}


void Balance_RequestGoHome(void)
{
    PID_Reset(&balance_pid);
    Profile_Reset(&s_profile);
    s_target_angle = BALANCE_NEUTRAL_ANGLE_DEG;
    s_go_home = 1;
}


/**
 * @brief  执行一次回中性角闭环（每 20 ms 控制周期调用）
 * @return 1=仍在归零，0=已到中性角
 */
int Balance_GoHome(void)
{
    if (!s_go_home) return 0;

    float cur_angle = Encoder_GetAngle(ENCODER_AXIS_X);
    float angle_err = BALANCE_NEUTRAL_ANGLE_DEG - cur_angle;
    while (angle_err >  180.0f) angle_err -= 360.0f;
    while (angle_err < -180.0f) angle_err += 360.0f;

    /* 滞回：停止时用宽阈值，运行中用窄阈值，防止归零到位边界震荡 */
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

    /* 守卫：仅未运行/方向或频率变化时重启 */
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
    s_debug.task_stable_ms = s_bal_state == BAL_STATE_TASK2 ? s_task2.stable_ms :
        (s_bal_state == BAL_STATE_AUTO_SEQ ? s_task1.stable_ms : 0U);
    s_debug.task_elapsed_ms = s_bal_state == BAL_STATE_TASK2 ? s_task2.elapsed_ms :
        (s_bal_state == BAL_STATE_TASK3 ? s_task3.elapsed_ms : 0U);
    s_debug.phase = s_bal_state == BAL_STATE_TASK2 ? s_task2.phase :
        (s_bal_state == BAL_STATE_AUTO_SEQ ? s_task1.phase :
         (s_bal_state == BAL_STATE_TASK3 ? s_task3.phase : 0U));
    s_debug.angle = Balance_GetCurrentAngle();
    s_debug.target_angle = s_debug.active ? s_target_angle : BALANCE_NEUTRAL_ANGLE_DEG;
    s_debug.angle_err = s_debug.target_angle - s_debug.angle;
    while (s_debug.angle_err > 180.0f) s_debug.angle_err -= 360.0f;
    while (s_debug.angle_err < -180.0f) s_debug.angle_err += 360.0f;
    s_debug.ball_pos = s_last_error;
    s_debug.ball_vel = s_last_velocity;
    s_debug.ball_target = s_bal_state == BAL_STATE_TASK3 ? balance_pid.setpoint : g_ball_target_mm;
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
    s_debug.stuck_active = s_debug.stuck_elapsed_ms = 0U;
    s_debug.stuck_range_mm = 0.0f;
    s_debug.profile_velocity = s_profile.velocity;
    s_debug.profile_reference = s_profile.reference;
    s_debug.stopping_distance = s_profile.stopping_distance;
    s_debug.braking = s_profile.braking;
    s_debug.settled = s_profile.settled;
    s_debug.kp_used = balance_pid.Kp;
    s_debug.ki_used = balance_pid.Ki;
    s_debug.kd_used = balance_pid.Kd;
    s_debug.kff_used = s_debug.kff2_used = 0.0f;
    s_debug.motor_busy = Motor_IsBusy(MOTOR_AXIS_X);
    s_debug.motor_dir = Motor_GetDirection(MOTOR_AXIS_X);
    s_debug.motor_freq = Motor_GetFrequency(MOTOR_AXIS_X);
    s_debug.tracking_error = s_debug.tracking_max_error = s_debug.tracking_target_velocity = 0.0f;
    s_debug.tracking_samples = s_debug.tracking_violations = 0U;
    s_debug.bias_deg = s_debug.cycle_mean_error = 0.0f;
    s_debug.bias_cycles = s_debug.bias_blocked = 0U;
    if (s_bal_state == BAL_STATE_TASK3) {
        s_debug.tracking_error = s_task3.error;
        s_debug.tracking_max_error = s_task3.max_error;
        s_debug.tracking_target_velocity = s_task3.reference.velocity;
        s_debug.tracking_samples = s_task3.samples;
        s_debug.tracking_violations = s_task3.violations;
        s_debug.bias_deg = s_task3.bias_deg;
        s_debug.cycle_mean_error = s_task3.cycle_mean_error;
        s_debug.bias_cycles = s_task3.bias_cycles;
        s_debug.bias_blocked = s_task3.bias_blocked;
        s_debug.profile_velocity = s_task3.velocity;
        s_debug.profile_reference = s_task3.reference.velocity;
        s_debug.stopping_distance = 0.0f;
        s_debug.braking = s_debug.settled = 0U;
        s_debug.kff_used = s_task3.ka_used;
        s_debug.rx_timeout = s_timeout_count > TASK3_VISION_AGE_MS / CL_CTRL_PERIOD_MS;
    }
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
