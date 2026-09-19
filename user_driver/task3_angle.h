#ifndef TASK3_ANGLE_H
#define TASK3_ANGLE_H
#include "balance_profile.h"

/* Approximate existing mechanism conversion; verify on hardware. */
#define TASK3_ANGLE_DEFAULT_GAIN 0.2f
typedef struct {
    float target, rate, ff_deg;
    uint32_t tick;
    uint8_t initialized;
} Task3Angle;

static inline void Task3Angle_Reset(Task3Angle *s) { *s = (Task3Angle){0}; }
static inline float Task3Angle_LimitGain(float gain)
{
    return !isfinite(gain) || gain < 0 ? 0 : (gain > 0.5f ? 0.5f : gain);
}

/* Execution clock, not camera clock. Hold across normal missing frames;
 * a stale target clears the estimate. A stationary/reversed new target
 * clears obsolete momentum before filtering, avoiding old-direction drive. */
static inline float Task3Angle_Feedforward(Task3Angle *s, float target,
                                          uint32_t now, int fresh, float gain)
{
    gain = Task3Angle_LimitGain(gain);
    if (!isfinite(target)) { Task3Angle_Reset(s); return 0; }
    if (s->initialized && (uint32_t)(now - s->tick) > 100U)
        Task3Angle_Reset(s);
    if (!fresh) return s->ff_deg = gain * s->rate / (0.117f * 160.0f);
    if (!s->initialized) {
        s->initialized = 1; s->target = target; s->tick = now;
        return s->ff_deg = 0;
    }
    uint32_t elapsed = now - s->tick;
    if (!elapsed) return s->ff_deg = gain * s->rate / (0.117f * 160.0f);
    float dt = elapsed * 0.001f;
    float raw = (target - s->target) / dt;
    if (raw > 70) raw = 70;
    if (raw < -70) raw = -70;
    if (raw == 0 || raw * s->rate < 0) s->rate = 0;
    s->rate += dt / (0.040f + dt) * (raw - s->rate);
    s->target = target; s->tick = now;
    return s->ff_deg = gain * s->rate / (0.117f * 160.0f);
}

/* Signed frequency: apply direction and hysteresis to the same combined
 * request. Feedforward cannot trigger the large-error recovery branch. */
static inline int32_t Task3Angle_Frequency(float error, float ff, int running)
{
    if (!isfinite(error) || !isfinite(ff)) return 0;
    if (fabsf(error) > 30) return error > 0 ? 2200 : -2200;
    float drive = error + ff;
    if (fabsf(drive) <= (running ? 0.3f : 1.0f)) return 0;
    float hz = fabsf(drive) * 160;
    if (hz < 200) hz = 200;
    if (hz > 800) hz = 800;
    int32_t frequency = (int32_t)(hz / 50 + 0.5f) * 50;
    return drive > 0 ? frequency : -frequency;
}
#endif
