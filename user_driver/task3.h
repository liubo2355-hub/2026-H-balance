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
#define TASK3_PHASE_LEAD_MS 120U /* Small increase after residual reversal lag at 100 ms. */
#define TASK3_POSITIVE_DIR_SCALE 1.20f /* Positive ball direction was low in amplitude. */
#define TASK3_NEGATIVE_DIR_SCALE 0.75f /* Negative ball direction was over-amplified. */
#define TASK3_DEFAULT_KA 0.012f /* Bounded trial value, not a measured plant inverse. */
#define TASK3_MAX_KA 0.020f     /* <=5.93 motor degrees after the 1.5 gain. */

enum { TASK3_RUNNING = 1, TASK3_BAD_START = 6, TASK3_VISION_LOST = 7 };
typedef struct { float position, velocity, acceleration; } Task3Reference;
typedef struct {
    uint32_t start, tick, elapsed_ms, samples, violations;
    uint8_t phase, initialized;
    float position, velocity, command, error, max_error, ff;
    Task3Reference reference;         /* unshifted reference for scoring/telemetry */
    Task3Reference control_reference; /* phase-led reference used by the controller */
} Task3;

static inline float Task3_Clamp(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

static inline float Task3_LimitKa(float ka)
{
    return isfinite(ka) ? Task3_Clamp(ka, 0.0f, TASK3_MAX_KA) : 0.0f;
}

static inline float Task3_DirectionalScale(float command)
{
    /* BALANCE_DIRECTION_SIGN maps negative controller command to positive
     * ball travel on this mechanism. */
    return command < 0.0f ? command * TASK3_POSITIVE_DIR_SCALE
                          : command * TASK3_NEGATIVE_DIR_SCALE;
}

/* Match each measurement against the reference at its UART receive time.
 * Camera exposure/inference delay is not known or compensated here. */
static inline Task3Reference Task3_Reference(uint32_t elapsed_ms)
{
    const float omega = 1.5707963267948966f; /* 2*pi / 4 seconds */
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
    s->phase = ready ? TASK3_RUNNING : TASK3_BAD_START;
}

static inline void Task3_Fault(Task3 *s)
{
    if (s->phase == TASK3_RUNNING) s->phase = TASK3_VISION_LOST;
}

/* Position + target-velocity tracking, with optional calibrated acceleration
 * feedforward. Kd is Kv; Ki is unused. No endpoint speed cap or settled latch.
 * Caller provides fresh valid samples only and seeds from measured motor angle.
 */
static inline float Task3_Update(Task3 *s, PID_TypeDef *g, float measured,
                                 uint32_t tick, float seed, float ka)
{
    if (s->phase != TASK3_RUNNING) return s->command;
    if (!isfinite(measured) || !isfinite(seed) || !isfinite(ka)) {
        Task3_Fault(s);
        return s->command;
    }
    /* Discard a pre-start or duplicate sample without changing phase/statistics. */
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
    g->raw_out = Task3_DirectionalScale(1.5f * (g->p_out + g->d_out + s->ff));
    float target = Task3_Clamp(g->raw_out, g->output_min, g->output_max);
    s->command += Task3_Clamp(target - s->command,
                              -TASK3_SLEW_DEG_S * dt, TASK3_SLEW_DEG_S * dt);
    g->out = s->command = Task3_Clamp(s->command, g->output_min, g->output_max);
    return s->command;
}
#endif
