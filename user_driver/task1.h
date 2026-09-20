#ifndef TASK1_H
#define TASK1_H
#include <stdint.h>
#include <math.h>

/* TASK1：smoothstep 斜到 +65 mm，连续稳定 4 s，再斜到 −60 mm 再稳 4 s。
 * 闭环用共用 Profile；端点静摩擦另加小倾角辅助，不进 TASK2/3。
 */
#define TASK1_POSITIVE_TARGET_MM 65.0f

#define TASK1_ENDPOINT_ASSIST_DEG 1.5f
#define TASK1_ENDPOINT_ASSIST_MAX_ERR_MM 15.0f
#define TASK1_ENDPOINT_ASSIST_MIN_ERR_MM 8.0f
#define TASK1_ENDPOINT_ASSIST_MAX_SPEED_MM_S 5.0f

typedef struct {
    uint32_t ramp_start, stable_start, last_sample, stable_ms;
    float ramp_from;
    uint8_t phase, timing; /* 阶段：1=+65，2=-60，3=完成并保持 -60 */
} Task1;

static inline void Task1_Start(Task1 *s, uint32_t now)
{
    *s = (Task1){0};
    s->phase = 1U;
    s->ramp_start = now;
}

static inline float Task1_Target(const Task1 *s, uint32_t now, uint32_t duration)
{
    float end = s->phase == 1U ? TASK1_POSITIVE_TARGET_MM : -60.0f;
    uint32_t elapsed = now - s->ramp_start;
    if (!duration || elapsed >= duration || s->phase == 3U) return end;
    float t = (float)elapsed / (float)duration;
    /* smoothstep 斜坡：起停平滑，精确落到端点，无过冲偏置。 */
    t = t * t * (3.0f - 2.0f * t);
    return s->ramp_from + (end - s->ramp_from) * t;
}

static inline int Task1_InStableRange(const Task1 *s, float pos)
{
    if (s->phase == 1U) return pos >= 52.0f && pos <= 68.0f;
    if (s->phase == 2U) return pos >= -68.0f && pos <= -52.0f;
    return 0;
}

/* 仅在 TASK 1 端点附近克服静摩擦；独立于共用 profile，不影响 TASK 2/3。
 * 返回控制器方向上的倾角辅助量（与位置误差同号）。
 */
static inline float Task1_EndAssist(const Task1 *s, float pos, float velocity)
{
    if (s->phase != 1U && s->phase != 2U) return 0.0f;
    float end = s->phase == 1U ? TASK1_POSITIVE_TARGET_MM : -60.0f;
    float error = end - pos;
    float distance = fabsf(error);
    if (distance < TASK1_ENDPOINT_ASSIST_MIN_ERR_MM ||
        distance > TASK1_ENDPOINT_ASSIST_MAX_ERR_MM ||
        !isfinite(velocity) || fabsf(velocity) > TASK1_ENDPOINT_ASSIST_MAX_SPEED_MM_S)
        return 0.0f;
    return error > 0.0f ? TASK1_ENDPOINT_ASSIST_DEG : -TASK1_ENDPOINT_ASSIST_DEG;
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
    float end = s->phase == 1U ? TASK1_POSITIVE_TARGET_MM : -60.0f;
    if (!valid || (uint32_t)(now - sample_ms) > 100U ||
        (uint32_t)(now - s->ramp_start) < duration ||
        !isfinite(pos) || !Task1_InStableRange(s, pos)) {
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
            /* 回程轨迹故意从名义 +60 mm 起斜坡（非实测位置）。 */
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
