/**
 * @copyright (c) 2026 good1example (hzt), hya, cyx. All rights reserved.
 * @date      2026-08-01
 */


/* 小球位置/速度规划控制器，带编码器角度内环反馈。
 * K230 位置(mm) → 滤波位置与估计速度 → 距离速度参考 → 电机目标角(度)。
 * 保留旧 API 名；详见 docs/balance_profile.md。
 */

#ifndef BALANCE_PID_H
#define BALANCE_PID_H

#include <stdint.h>

/* 上一拍控制调试快照：在 main 中捕获，不重新计算控制量。 */
typedef struct {
    float angle, target_angle, ball_pos, ball_vel, ball_target;
    float ctrl_target, pos_err, p_out, i_out, d_out, pid_raw, pid_out;
    float ff_out, pre_out, angle_raw, angle_err;
    float kp_used, ki_used, kd_used, kff_used, kff2_used;
    float profile_velocity, profile_reference, stopping_distance;
    uint32_t braking, settled;
    uint32_t t_ms, ctrl_dt, ctrl_max, data_age, motor_freq;
    uint32_t confidence, active, motor_busy, motor_dir, mode, phase;
    uint32_t pid_valid, new_data, rx_timeout, saturated, vision_status;
    uint32_t stuck_active, stuck_elapsed_ms;
    uint32_t task_stable_ms, task_elapsed_ms;
    float stuck_range_mm;
    float tracking_error, tracking_max_error, tracking_target_velocity;
    uint32_t tracking_samples, tracking_violations;
    float bias_deg, cycle_mean_error;
    uint32_t bias_cycles, bias_blocked;
} BalanceDebug;
void Balance_CaptureDebug(uint32_t now, uint32_t dt);
const BalanceDebug *Balance_GetDebug(void);
extern volatile uint32_t g_ball_rx_tick_ms;
extern volatile uint8_t g_ball_rx_seen, g_debug_vision_status;

/* 控制周期 (ms), 与 K230 数据发送间隔 (≤20ms) 匹配 */
/* 外环仅在新视觉帧更新；角度内环按此周期运行。 */
#define CL_CTRL_PERIOD_MS  20U  /* 匹配 K230 50fps 帧间隔 */

/* ================================================================
 * 全局变量 (由 uart.c ISR 写入)
 * ================================================================ */
extern volatile float   g_ball_error_mm;       // 位置偏差 (mm)
extern volatile float   g_ball_velocity_mm_s;  // 钢球速度 (mm/s)
extern volatile uint8_t g_ball_data_valid;     // 1=新数据就绪
extern volatile uint8_t g_ball_confidence;     // 置信度 0~100
extern volatile uint8_t g_ball_status;         // 状态标志位

/* ================================================================
 * 公开 API
 * ================================================================ */

/** 初始化 */
void Balance_Init(void);

/** 执行一次控制循环（每 20 ms 由 g_cl_trigger 驱动） */
void Balance_Control(void);

/** 启动/停止 */
void Balance_Start(void);
void Balance_StartAutoSeq(void);    // TASK 1：+65 mm / -60 mm，各端连续稳定 4 s
void Balance_StartTask2(void);
void Balance_StartTask3(void);
int Balance_IsTask3Running(void);
int Balance_IsTask2Running(void);
void Balance_Stop(void);
int  Balance_IsActive(void);

/** 位置环目标值 (mm, 菜单 Set Target 调整) */
extern float g_ball_target_mm;
void  Balance_SetTarget(float mm);
float Balance_GetBallTarget(void);

/** 平衡 PID 参数 (菜单可调) */
extern float g_balance_kp;
extern float g_balance_ki;
extern float g_balance_kd; /* 兼容名：实际为 Kv，单位 deg/(mm/s)，不是旧式微分 Kd */
/* 遗留 KFF/预动作符号，仅为源码兼容保留，当前未参与控制。 */
extern float g_balance_kff;
extern float g_balance_kff2;
extern float g_task1_kp;
extern float g_task1_ki;
extern float g_task1_kd;
extern float g_task1_kff;
extern float g_task1_kff2;
extern float g_task2_kp, g_task2_ki, g_task2_kd, g_task2_kff, g_task2_kff2;
extern float g_task3_kp, g_task3_kv, g_task3_ka, g_task3_ka_negative;
extern uint32_t g_task3_lead_pos_ms, g_task3_lead_neg_ms;

/** 预动作参数 (菜单可调) */
extern float    g_pre_action_angle_deg;   // 预动作抬升角度 a
extern float    g_pre_action_hold_s;      // 预动作持续时间 b
extern uint32_t g_pre_action_delay_ms;    // 预动作延时 (ms)

/** 自动序列参数 (菜单可调) */
extern uint32_t g_auto_seq_phase0_ramp_ms;  // 阶段0 斜坡时长
extern uint32_t g_auto_seq_phase1_ramp_ms;  // 阶段1 斜坡时长

/** 查询当前控制阶段 (供 OLED 显示) */
int         Balance_IsWaitingCar(void);   // 遗留：等待发车（现恒为 0）
int         Balance_IsPreAction(void);    // 遗留：预动作（现恒为 0）
int         Balance_IsPidRunning(void);   // 普通 profile 闭环运行中
int         Balance_IsAutoSeq(void);      // TASK 1/2/3 任一任务运行中
const char *Balance_GetStateStr(void);
const char *Balance_GetAutoSeqPhaseStr(void);  // 自动序列阶段描述

/** 请求回到中性角 (退出平衡/上电时调用) */
void Balance_RequestGoHome(void);

/** 执行一次归零角度闭环 (主循环控制周期调用), 返回 1=进行中 0=已完成 */
int  Balance_GoHome(void);

/** 查询是否正在归零 */
int  Balance_IsGoingHome(void);

/** 获取当前状态 (供 OLED 显示) */
float Balance_GetError(void);           // 最近位置偏差 (mm)
float Balance_GetVelocity(void);        // 最近速度 (mm/s)
float Balance_GetTargetAngle(void);     // PID 目标角度 (deg)
float Balance_GetCurrentAngle(void);    // 编码器当前角度 (deg)
uint8_t Balance_GetConfidence(void);    // 置信度

#endif /* BALANCE_PID_H */
