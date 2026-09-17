#ifndef TASK2_H
#define TASK2_H
#include <stdint.h>
#include <math.h>

/* Phases: +60, -60, zero, done, timeout, invalid starting position, out of bounds. */
typedef struct {
    uint32_t start, ramp_start, stable_start, last_sample, stable_ms, elapsed_ms;
    float from;
    uint8_t phase, timing;
} Task2;

static inline void Task2_Start(Task2 *s, uint32_t now, int ready)
{
    *s = (Task2){0};
    s->start = s->ramp_start = now;
    s->phase = ready ? 1U : 6U;
}
static inline uint32_t Task2_RampMs(const Task2 *s)
{
    return s->phase == 2U ? 1400U : 800U;
}
static inline float Task2_End(const Task2 *s)
{
    return s->phase == 1U ? 60.0f : (s->phase == 2U ? -60.0f : 0.0f);
}
static inline float Task2_Target(const Task2 *s, uint32_t now)
{
    float end = Task2_End(s);
    uint32_t elapsed = now - s->ramp_start, duration = Task2_RampMs(s);
    if (s->phase >= 4U || elapsed >= duration) return end;
    float t = (float)elapsed / duration;
    return s->from + (end - s->from) * t * t * (3.0f - 2.0f * t);
}
static inline void Task2_Update(Task2 *s, uint32_t now, uint32_t sample,
                                float pos, float velocity, int fresh, int valid)
{
    if (!s->phase || s->phase >= 4U) return;
    s->elapsed_ms = now - s->start;
    if (valid && fresh && (uint32_t)(now - sample) <= 100U &&
        isfinite(pos) && fabsf(pos) > 70.0f) {
        s->phase = 7U; s->timing = 0U; s->stable_ms = 0U; return;
    }
    /* Turn at the first fresh endpoint crossing, even during the ramp.
     * Start the next trajectory at the measured position, not beyond it. */
    if (s->phase <= 2U) {
        s->timing = 0U; s->stable_ms = 0U;
        if (!valid || !fresh || (uint32_t)(now - sample) > 100U ||
            !isfinite(pos) || !isfinite(velocity)) return;
        if ((s->phase == 1U && pos >= 55.0f) ||
            (s->phase == 2U && pos <= -55.0f)) {
            s->from = pos;
            s->phase++;
            s->ramp_start = now;
        }
        return;
    }
    /* No overall deadline. Only the final zero hold requires settling. */
    if (!valid || (uint32_t)(now - sample) > 100U ||
        (uint32_t)(now - s->ramp_start) < Task2_RampMs(s) ||
        !isfinite(pos) || !isfinite(velocity) ||
        fabsf(pos - Task2_End(s)) > 10.0f || fabsf(velocity) > 10.0f) {
        s->timing = 0U; s->stable_ms = 0U; return;
    }
    if (!fresh) return;
    if ((uint32_t)(sample - s->ramp_start) < Task2_RampMs(s)) {
        s->timing = 0U; s->stable_ms = 0U; return;
    }
    if (!s->timing || (uint32_t)(sample - s->last_sample) > 100U) {
        s->timing = 1U; s->stable_start = sample;
    }
    s->last_sample = sample;
    s->stable_ms = sample - s->stable_start;
    if (s->stable_ms >= 500U) {
        s->from = Task2_End(s);
        s->phase++;
        s->ramp_start = now;
        s->timing = 0U;
        s->stable_ms = s->phase == 4U ? 500U : 0U;
    }
}
#endif
