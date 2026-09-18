#ifndef TASK3_H
#define TASK3_H
#include <stdint.h>
#include <math.h>
#include "pid.h"

#define TASK3_AMPLITUDE_MM 80.0f
#define TASK3_PERIOD_MS 4000U
#define TASK3_ERROR_LIMIT_MM 15.0f
#define TASK3_SLEW_DEG_S 70.0f
#define TASK3_VISION_AGE_MS 100U
#define TASK3_PHASE_LEAD_MS 110U /* 相位超前；95 ms 上板试调变差后恢复为 110 ms */
#define TASK3_CONTROL_OFFSET_MM 5.2f /* 内部位置补偿，配合机械中性角 39.2° */
#define TASK3_DEFAULT_KA 0.012f /* 试调初值，非实测对象逆模型 */
#define TASK3_MAX_KA 0.020f     /* 限幅后经 1.5 总增益，前馈峰值约 ≤5.93° */

enum { TASK3_RUNNING = 1, TASK3_BAD_START = 6, TASK3_VISION_LOST = 7 };
typedef struct { float position, velocity, acceleration; } Task3Reference;
typedef struct {
    uint32_t start, tick, elapsed_ms, samples, violations;
    uint8_t phase, initialized;
    float position, velocity, command, error, max_error, ff;
    Task3Reference reference;         /* 未超前参考，用于评分/遥测 */
    Task3Reference control_reference; /* 相位超前后的控制参考 */
} Task3;

static inline float Task3_Clamp(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

static inline float Task3_LimitKa(float ka)
{
    return isfinite(ka) ? Task3_Clamp(ka, 0.0f, TASK3_MAX_KA) : 0.0f;
}

/* 按 UART 收包时刻对齐参考轨迹；相机曝光/推理延迟未知，此处不补偿。 */
static inline Task3Reference Task3_Reference(uint32_t elapsed_ms)
{
    const float omega = 1.5707963267948966f; /* 2π / 4 s */
    float phase = omega * (float)(elapsed_ms % TASK3_PERIOD_MS) * 0.001f;
    Task3Reference r;
    r.position = TASK3_AMPLITUDE_MM * sinf(phase);
    r.velocity = TASK3_AMPLITUDE_MM * omega * cosf(phase);
    r.acceleration = -omega * omega * r.position;
    return r;
}

static inline void Task3_Start(Task3 *s, uint32_t now, int ready)
{
    *s = (Task3){0};
    s->start = now;
    s->reference = Task3_Reference(0U);
    s->control_reference = Task3_Reference(TASK3_PHASE_LEAD_MS);
    s->control_reference.position += TASK3_CONTROL_OFFSET_MM;
    s->phase = ready ? TASK3_RUNNING : TASK3_BAD_START;
}

static inline void Task3_Fault(Task3 *s)
{
    if (s->phase == TASK3_RUNNING) s->phase = TASK3_VISION_LOST;
}

/* 位置 + 参考速度跟踪，可选加速度前馈。Kd 实为 Kv；Ki 不用。
 * 无端点速度包络、无 settled 锁存。调用方仅喂入新鲜有效帧，并从实测电机角起种子。
 */
static inline float Task3_Update(Task3 *s, PID_TypeDef *g, float measured,
                                 uint32_t tick, float seed, float ka)
{
    if (s->phase != TASK3_RUNNING) return s->command;
    if (!isfinite(measured) || !isfinite(seed) || !isfinite(ka)) {
        Task3_Fault(s);
        return s->command;
    }
    /* 丢弃启动前或重复帧，不改变阶段/统计。 */
    if ((int32_t)(tick - s->start) < 0 ||
        (s->initialized && (int32_t)(tick - s->tick) <= 0)) return s->command;
    uint32_t interval = tick - s->tick;
    if (s->initialized && interval > TASK3_VISION_AGE_MS) {
        Task3_Fault(s);
        return s->command;
    }
    s->elapsed_ms = tick - s->start;
    s->reference = Task3_Reference(s->elapsed_ms);
    s->control_reference = Task3_Reference(s->elapsed_ms + TASK3_PHASE_LEAD_MS);
    /* 常值位置偏置不影响速度/加速度；评分与加速度前馈仍用原始正弦。 */
    s->control_reference.position += TASK3_CONTROL_OFFSET_MM;
    s->error = s->reference.position - measured;
    if (fabsf(s->error) > s->max_error) s->max_error = fabsf(s->error);
    s->samples++;
    if (fabsf(s->error) > TASK3_ERROR_LIMIT_MM) s->violations++;
    g->setpoint = s->reference.position;

    if (!s->initialized) {
        s->position = measured;
        s->tick = tick;
        s->command = Task3_Clamp(seed, g->output_min, g->output_max);
        s->initialized = 1U;
        g->last_error = s->error;
        g->raw_out = g->out = s->command;
        return s->command;
    }
    float dt = (float)interval * 0.001f;
    s->tick = tick;
    float previous = s->position;
    s->position += dt / (0.015f + dt) * (measured - s->position);
    float raw_v = Task3_Clamp((s->position - previous) / dt, -500.0f, 500.0f);
    s->velocity += dt / (0.025f + dt) * (raw_v - s->velocity);
    g->last_error = s->control_reference.position - s->position;
    g->p_out = g->Kp * g->last_error;
    g->d_out = g->Kd * (s->control_reference.velocity - s->velocity);
    g->i_out = 0.0f;
    s->ff = Task3_LimitKa(ka) * s->control_reference.acceleration;
    g->raw_out = 1.5f * (g->p_out + g->d_out + s->ff);
    float target = Task3_Clamp(g->raw_out, g->output_min, g->output_max);
    s->command += Task3_Clamp(target - s->command,
                              -TASK3_SLEW_DEG_S * dt, TASK3_SLEW_DEG_S * dt);
    g->out = s->command = Task3_Clamp(s->command, g->output_min, g->output_max);
    return s->command;
}
#endif
