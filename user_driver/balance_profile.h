#ifndef BALANCE_PROFILE_H
#define BALANCE_PROFILE_H

#include <math.h>
#include <stdint.h>
#include "pid.h"

/* 改编自 LiterarySheng/2026TIcup_Hsubject_project 的 BallBalance_Update。
 * 单位 mm、s、倾角 deg。不是像素/脉冲。下列常量为本机构试调初值。
 *
 * 算法：把位置误差变成允许速度（梯形距离-速度：v_max、a 决定刹车距离），
 * 再 PD+有条件 Ki 去追这条速度参考。到位滞回锁死输出，防中心附近抖。
 * 倾角限速：保持 27°/s，刹车 70°/s，指令反号 150°/s。
 */
#define PROFILE_ACCEL_MM_S2       100.0f
#define PROFILE_MAX_SPEED_MM_S     40.0f
#define PROFILE_REF_ACCEL_MM_S2    80.0f
#define PROFILE_CENTER_MM           2.0f
#define PROFILE_EXIT_MM             4.0f
#define PROFILE_CENTER_SPEED        5.0f
#define PROFILE_EXIT_SPEED         12.0f
#define PROFILE_OUTPUT_GAIN         1.5f
#define PROFILE_SLEW_DEG_S         27.0f
#define PROFILE_BRAKE_SLEW_DEG_S   70.0f
#define PROFILE_REVERSE_SLEW_DEG_S 150.0f

/* 实测约 200 Hz ≈ 23.4 °/s。按角度误差比例量化步进频率，避免等 5° 才加速。
 * 常规 200~800 Hz；大偏差恢复可用 2200 Hz。
 */
static inline uint32_t Profile_AngleFrequency(float error_deg)
{
    float error = fabsf(error_deg);
    if (error > 30.0f) return 2200U;
    float hz = error * 160.0f;
    if (hz < 200.0f) hz = 200.0f;
    if (hz > 800.0f) hz = 800.0f;
    return (uint32_t)(hz / 50.0f + 0.5f) * 50U;
}

typedef struct {
    float position, previous_position, velocity, reference, stopping_distance;
    float integral, previous_error, command;
    uint32_t tick;
    uint8_t initialized, braking, settled;
} BalanceProfile;

static inline float Profile_Clamp(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

static inline void Profile_Reset(BalanceProfile *s)
{
    *s = (BalanceProfile){0};
}

/* gains->Kd 实为 Kv（deg/(mm/s)），不是离散误差微分增益。
 * 保留 PID_TypeDef 仅用于调参与遥测字段。
 * seed_command 为实测电机角偏置映射到控制器方向。
 * 仅在新且有效的视觉采样上调用；角度内环另行运行。
 */
static inline float Profile_Update(BalanceProfile *s, PID_TypeDef *gains,
                                  float measured, uint32_t tick,
                                  float seed_command)
{
    if (!s->initialized) {
        s->position = s->previous_position = measured;
        s->previous_error = gains->setpoint - measured;
        s->tick = tick;
        s->command = Profile_Clamp(seed_command, gains->output_min, gains->output_max);
        s->initialized = 1U;
        gains->last_error = s->previous_error;
        gains->raw_out = gains->out = s->command;
        return s->command;
    }
    float dt = (float)(uint32_t)(tick - s->tick) * 0.001f;
    s->tick = tick;
    if (dt < 0.010f || dt > 0.100f) dt = 0.020f;
    s->position += 0.45f * (measured - s->position);
    float raw_v = Profile_Clamp((s->position - s->previous_position) / dt,
                               -500.0f, 500.0f);
    s->previous_position = s->position;
    s->velocity += 0.25f * (raw_v - s->velocity);
    float error = gains->setpoint - s->position;
    float distance = fabsf(error);
    float direction = error > 0.0f ? 1.0f : (error < 0.0f ? -1.0f : 0.0f);

    if (!s->settled) {
        if (distance <= PROFILE_CENTER_MM && fabsf(s->velocity) <= PROFILE_CENTER_SPEED) {
            s->settled = 1U;
            s->integral = 0.0f;
        }
    } else if (distance >= PROFILE_EXIT_MM || fabsf(s->velocity) >= PROFILE_EXIT_SPEED) {
        s->settled = 0U;
    }
    float effective = fmaxf(distance - PROFILE_CENTER_MM, 0.0f);
    float allowed = fminf(PROFILE_MAX_SPEED_MM_S, sqrtf(2.0f * PROFILE_ACCEL_MM_S2 * effective));
    if (direction == 0.0f || s->reference * direction < 0.0f) {
        s->reference = 0.0f;
    } else if (fabsf(s->reference) < allowed) {
        s->reference += direction * fminf(PROFILE_REF_ACCEL_MM_S2 * dt,
                                          allowed - fabsf(s->reference));
    } else {
        s->reference = direction * allowed;
    }
    float toward = s->velocity * direction;
    s->stopping_distance = toward > 0.0f ? toward * toward / (2.0f * PROFILE_ACCEL_MM_S2) : 0.0f;
    if (toward <= 0.0f) s->braking = 0U;
    else if (!s->braking) s->braking = s->stopping_distance >= 0.85f * distance;
    else if (s->stopping_distance < 0.55f * distance) s->braking = 0U;

    if (error * s->previous_error < 0.0f) s->integral *= 0.25f;
    if (!s->settled && distance < 12.5f && fabsf(s->velocity) < 17.5f && !s->braking) {
        s->integral = Profile_Clamp(s->integral + gains->Ki * error * dt, -0.675f, 0.675f);
    } else {
        s->integral *= 0.92f;
    }
    gains->p_out = gains->Kp * error;
    gains->d_out = gains->Kd * (s->braking ? 1.6f : 1.0f) * (s->reference - s->velocity);
    gains->i_out = s->integral;
    float command = PROFILE_OUTPUT_GAIN * (gains->p_out + gains->d_out + gains->i_out);
    if (s->settled) {
        command = 0.0f;
        s->integral = s->reference = 0.0f;
        s->braking = 0U;
        gains->p_out = gains->d_out = gains->i_out = 0.0f;
    }
    gains->raw_out = command;
    command = Profile_Clamp(command, gains->output_min, gains->output_max);
    float change = command - s->command;
    /* 尽快去掉加速倾角/施加反向倾角（含远离终点且制动标志为 0 的情况）。
     * 加速与低速保持仍用较缓斜率限制。
     */
    int reversing_output = (fabsf(s->command) > 0.5f &&
                            command * s->command < 0.0f);
    float slew;
    if (reversing_output) {
        /* 所需倾角变号时尽快过零。 */
        slew = PROFILE_REVERSE_SLEW_DEG_S;
    } else {
        slew = (fabsf(s->velocity) > PROFILE_CENTER_SPEED &&
                change * s->velocity < 0.0f)
                ? PROFILE_BRAKE_SLEW_DEG_S : PROFILE_SLEW_DEG_S;
    }
    s->command += Profile_Clamp(change, -slew * dt, slew * dt);
    s->command = Profile_Clamp(s->command, gains->output_min, gains->output_max);
    s->previous_error = gains->last_error = error;
    gains->out = s->command;
    return s->command;
}
#endif
