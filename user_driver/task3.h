#ifndef TASK3_H
#define TASK3_H
#include <stdint.h>
#include <math.h>
#include "pid.h"

/* TASK3：评分 80*sin(ωt)、ω=π/2 rad/s。控制用超前参考 + 常值位置偏置 + PD + Ka。
 * u = 1.5*(Kp*e_ctrl + Kv*(v_ctrl − v_hat) + Ka*a_ctrl) + bias_deg，再 75°/s 限速。
 * e 评分 = x_ref − 实测；启动与超差均计入 violations。视觉时标对齐，不补偿未知曝光延迟。
 */
#define TASK3_AMPLITUDE_MM 80.0f
#define TASK3_PERIOD_MS 4000U
#define TASK3_ERROR_LIMIT_MM 15.0f
#define TASK3_SLEW_DEG_S 75.0f
#define TASK3_VISION_AGE_MS 100U
#define TASK3_PHASE_LEAD_MS 110U /* 兼容旧单一超前；实际用正/负半周 */
#define TASK3_PHASE_LEAD_POS_MS 118U /* 未超前 x_ref≥0：加大超前压回程滞后 */
#define TASK3_PHASE_LEAD_NEG_MS 102U
#define TASK3_CONTROL_OFFSET_MM 8.2f /* 只加在控制位置，补偿中性角/重力；不改评分正弦 */
#define TASK3_DEFAULT_KA 0.021f /* 正半周试调初值，不是辨识出的逆模型 */
#define TASK3_MAX_KA 1.0f
#define TASK3_NEGATIVE_KA 0.012f
#define TASK3_BIAS_GAIN 0.03f   /* 每满 4 s：Δbias = clamp(0.03*周期平均 e, ±0.3°) */
#define TASK3_BIAS_STEP_DEG 0.3f
#define TASK3_BIAS_LIMIT_DEG 2.0f
#define TASK3_BIAS_WARMUP_MS (2U * TASK3_PERIOD_MS)

enum { TASK3_RUNNING = 1, TASK3_BAD_START = 6, TASK3_VISION_LOST = 7 };
typedef struct { float position, velocity, acceleration; } Task3Reference;
typedef struct {
    uint32_t start, tick, elapsed_ms, samples, violations;
    uint32_t lead_pos_ms, lead_neg_ms;
    uint8_t phase, initialized;
    float position, velocity, command, error, max_error, ff, ka_used, negative_ka;
    float bias_deg, cycle_mean_error, cycle_error_area;
    uint32_t cycle_coverage_ms, bias_cycles;
    uint8_t output_limit_flags, cycle_limit_flags, bias_blocked;
    Task3Reference reference;         /* 未超前参考，用于评分/遥测 */
    Task3Reference control_reference; /* 相位超前后的控制参考 */
} Task3;

static inline uint32_t Task3_PhaseLeadMs(const Task3 *s, float position)
{
    /* 用评分正弦的位置符号选半周，不用超前后的位置。 */
    return position < 0.0f ? s->lead_neg_ms : s->lead_pos_ms;
}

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
    s->lead_pos_ms = TASK3_PHASE_LEAD_POS_MS;
    s->lead_neg_ms = TASK3_PHASE_LEAD_NEG_MS;
    s->start = now;
    s->reference = Task3_Reference(0U);
    s->control_reference = Task3_Reference(Task3_PhaseLeadMs(s, s->reference.position));
    s->control_reference.position += TASK3_CONTROL_OFFSET_MM;
    s->negative_ka = 0.0f;
    s->phase = ready ? TASK3_RUNNING : TASK3_BAD_START;
}

static inline void Task3_Fault(Task3 *s)
{
    if (s->phase == TASK3_RUNNING) s->phase = TASK3_VISION_LOST;
}

/* 有效新帧间按时间梯形积分；跨 4 s 边界时线性插值拆分。
 * 首帧晚于 t=0 时不补造缺失时间，首个不完整周期不参与更新。
 * output_limit_flags 描述上一拍在此采样间隔施加的输出是否限幅。
 * 一个周期内出现过同方向饱和，就禁止向该方向继续累积；反向卸载仍允许。
 */
static inline void Task3_AccumulateBias(Task3 *s, uint32_t previous_ms,
                                        float previous_error)
{
    uint32_t cursor = previous_ms;
    uint32_t interval = s->elapsed_ms - previous_ms;
    float begin_error = previous_error;
    while (cursor < s->elapsed_ms) {
        uint32_t remaining = TASK3_PERIOD_MS - cursor % TASK3_PERIOD_MS;
        uint32_t duration = s->elapsed_ms - cursor;
        if (duration > remaining) duration = remaining;
        uint32_t end = cursor + duration;
        float end_error = previous_error + (s->error - previous_error) *
            ((float)(end - previous_ms) / (float)interval);
        s->cycle_error_area += 0.5f * (begin_error + end_error) * (float)duration;
        s->cycle_coverage_ms += duration;
        s->cycle_limit_flags |= s->output_limit_flags;
        if (duration == remaining) {
            if (s->cycle_coverage_ms == TASK3_PERIOD_MS) {
                s->cycle_mean_error = s->cycle_error_area / (float)TASK3_PERIOD_MS;
                s->bias_cycles++;
                float step = Task3_Clamp(TASK3_BIAS_GAIN * s->cycle_mean_error,
                                        -TASK3_BIAS_STEP_DEG, TASK3_BIAS_STEP_DEG);
                s->bias_blocked = end <= TASK3_BIAS_WARMUP_MS ||
                    (step > 0.0f && (s->cycle_limit_flags & 1U)) ||
                    (step < 0.0f && (s->cycle_limit_flags & 2U));
                if (!s->bias_blocked) {
                    float wanted = s->bias_deg + step;
                    s->bias_deg = Task3_Clamp(wanted, -TASK3_BIAS_LIMIT_DEG,
                                             TASK3_BIAS_LIMIT_DEG);
                    s->bias_blocked = s->bias_deg != wanted;
                }
            }
            s->cycle_error_area = 0.0f;
            s->cycle_coverage_ms = 0U;
            s->cycle_limit_flags = 0U;
        }
        cursor = end;
        begin_error = end_error;
    }
}

/* 位置 + 参考速度跟踪，可选加速度前馈。Kd 实为 Kv；Ki 不用。
 * 独立周期偏置不进入 i_out，也不改变评分轨迹。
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
    uint32_t previous_ms = s->elapsed_ms;
    float previous_error = s->error;
    s->elapsed_ms = tick - s->start;
    s->reference = Task3_Reference(s->elapsed_ms);
    s->control_reference = Task3_Reference(
        s->elapsed_ms + Task3_PhaseLeadMs(s, s->reference.position));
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
    Task3_AccumulateBias(s, previous_ms, previous_error);
    float dt = (float)interval * 0.001f;
    s->tick = tick;
    float previous = s->position;
    s->position += dt / (0.015f + dt) * (measured - s->position);
    float raw_v = Task3_Clamp((s->position - previous) / dt, -500.0f, 500.0f);
    /* τ≈25 ms 速度滤波：过小则 Kv 把视觉噪声打成刹车尖峰。 */
    s->velocity += dt / (0.025f + dt) * (raw_v - s->velocity);
    g->last_error = s->control_reference.position - s->position;
    g->p_out = g->Kp * g->last_error;
    g->d_out = g->Kd * (s->control_reference.velocity - s->velocity);
    g->i_out = 0.0f;
    /* 半周 Ka：用未超前 x_ref 的符号，避免随相位超前提前切换半周。 */
    float ka_used = s->reference.position < 0.0f ? s->negative_ka : ka;
    s->ka_used = Task3_LimitKa(ka_used);
    s->ff = s->ka_used * s->control_reference.acceleration;
    g->raw_out = 1.5f * (g->p_out + g->d_out + s->ff) + s->bias_deg;
    s->output_limit_flags = (g->raw_out >= g->output_max ? 1U : 0U) |
                            (g->raw_out <= g->output_min ? 2U : 0U);
    float target = Task3_Clamp(g->raw_out, g->output_min, g->output_max);
    s->command += Task3_Clamp(target - s->command,
                              -TASK3_SLEW_DEG_S * dt, TASK3_SLEW_DEG_S * dt);
    g->out = s->command = Task3_Clamp(s->command, g->output_min, g->output_max);
    return s->command;
}
#endif
