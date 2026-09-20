/**
 * @copyright (c) 2026 good1example (hzt), hya, cyx. All rights reserved.
 * @date      2026-08-01
 */


/**
 * @file    pid.h
 * @brief   位置式 PID 结构体（调参/遥测字段）
 *
 * 普通模式与 TASK1/2 的真正更新在 Profile_Update，TASK3 在 Task3_Update。
 * 平衡环不调用 PID_Update()。Kd 在平衡里表示 Kv（deg/(mm/s)）。
 */

#ifndef PID_H
#define PID_H

#include <stdint.h>
#include <math.h>

typedef struct {
    float Kp;                  // 比例系数
    float Ki;                  // 积分系数
    float Kd;                  // 微分系数
    float setpoint;            // 期望值（通常为 0）

    float integral;            // 积分累积和
    float last_error;          // 上一次误差
    /* 最近一次更新的观测值：限幅前/后各项输出 */
    float p_out, i_out, d_out, raw_out, out;

    float output_max;          // 输出上限
    float output_min;          // 输出下限
    float integral_limit;      // 积分项限幅
    float integral_sep;        // 积分分离阈值（|误差|大于此值时不累积积分）
} PID_TypeDef;

void  PID_Init(PID_TypeDef *pid);
float PID_Update(PID_TypeDef *pid, float measured);
void  PID_Reset(PID_TypeDef *pid);
void  PID_Tune(PID_TypeDef *pid, float kp, float ki, float kd);

#endif
