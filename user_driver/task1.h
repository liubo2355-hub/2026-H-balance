#ifndef TASK1_H
#define TASK1_H
#include <stdint.h>
#include <math.h>

typedef struct {
    uint32_t ramp_start, stable_start, last_sample, stable_ms;
    float ramp_from;
    uint8_t phase, timing; /* 1: +60, 2: -60, 3: complete, hold -60 */
} Task1;

static inline void Task1_Start(Task1 *s, uint32_t now)
{
    *s = (Task1){0};
    s->phase = 1U;
    s->ramp_start = now;
}

static inline float Task1_Target(const Task1 *s, uint32_t now, uint32_t duration)
{
    float end = s->phase == 1U ? 60.0f : -60.0f;
    uint32_t elapsed = now - s->ramp_start;
    if (!duration || elapsed >= duration || s->phase == 3U) return end;
    float t = (float)elapsed / (float)duration;
    /* Smooth start/finish, exact endpoints; no overtravel bias. */
    t = t * t * (3.0f - 2.0f * t);
    return s->ramp_from + (end - s->ramp_from) * t;
}

static inline void Task1_BreakStable(Task1 *s)
{
    s->timing = 0U;
    s->stable_ms = 0U;
}

static inline void Task1_Update(Task1 *s, uint32_t now, uint32_t sample_ms,
                               float pos, int fresh, int valid, uint32_t duration)
{
    if (!s->phase || s->phase == 3U) return;
    float end = s->phase == 1U ? 60.0f : -60.0f;
    if (!valid || (uint32_t)(now - sample_ms) > 100U ||
        (uint32_t)(now - s->ramp_start) < duration ||
        !isfinite(pos) || fabsf(pos - end) > 8.0f) {
        Task1_BreakStable(s);
        return;
    }
    if (!fresh) return;
    if ((uint32_t)(sample_ms - s->ramp_start) < duration) {
        Task1_BreakStable(s);
        return;
    }
    if (!s->timing || (uint32_t)(sample_ms - s->last_sample) > 100U) {
        s->timing = 1U;
        s->stable_start = sample_ms;
    }
    s->last_sample = sample_ms;
    s->stable_ms = sample_ms - s->stable_start;
    if (s->stable_ms >= 4000U) {
        if (s->phase == 1U) {
            s->phase = 2U;
            s->ramp_from = 60.0f;
            s->ramp_start = now;
            Task1_BreakStable(s);
        } else {
            s->phase = 3U;
            s->stable_ms = 4000U;
        }
    }
}
#endif
