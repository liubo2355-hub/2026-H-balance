#ifndef BALANCE_PROFILE_H
#define BALANCE_PROFILE_H

#include <math.h>
#include <stdint.h>
#include "pid.h"

/* Adapted from LiterarySheng/2026TIcup_Hsubject_project, commit
 * f036e9cf5845ac6ac34088845c38e538902b3f7f, BallBalance_Update.
 * Native units here are mm, seconds and motor degrees, NOT pixels/pulses.
 * These are starting values for this mechanism, not calibrated conversions.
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

/* 200 Hz measured about 23.4 deg/s in the supplied trace. Proportional,
 * quantized tracking avoids waiting for a 5-degree error before speeding up.
 * Keep the existing 200..800 Hz range (2200 Hz for large recovery errors).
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

/* gains->Kd is Kv (deg / (mm/s)), not a discrete error derivative gain.
 * PID_TypeDef is retained only for tuning and existing telemetry fields.
 * seed_command is the measured motor offset mapped into controller direction.
 * Call ONLY on a new, valid vision sample. The angle inner loop runs separately.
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
    /* Remove accelerating tilt / apply counter-tilt promptly, including
     * motion AWAY from the endpoint where the braking-distance flag is zero.
     * Preserve the gentle slew for acceleration and low-speed holding.
     */
    int reversing_output = (fabsf(s->command) > 0.5f &&
                            command * s->command < 0.0f);
    float slew;
    if (reversing_output) {
        /* Cross zero quickly when the required platform tilt changes sign. */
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
