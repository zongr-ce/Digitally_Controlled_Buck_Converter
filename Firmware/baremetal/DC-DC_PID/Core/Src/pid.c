/**
 * @file    pid.c
 * @brief   Discrete PID controller — position form with anti-windup and soft-start.
 *
 * Algorithm (position form, executed every PID_DT_S seconds)
 * ----------------------------------------------------------
 *   error     = setpoint - measurement
 *   P_out     = Kp * error
 *   integral += Ki * error * dt          (clamped each tick → anti-windup)
 *   D_out     = Kd * (error - prev_error) / dt
 *   output    = P_out + integral + D_out
 *   output    = clamp(output, out_min, out_max)
 *
 * Soft-start ramp
 * ---------------
 *   pid_softstart_tick() advances an internal shadow setpoint by STEP each call.
 *   The main ISR feeds this shadow value instead of the final setpoint until the
 *   ramp reaches the target, preventing integrator wind-up at startup.
 */

#include "pid.h"
#include "main.h"   /* CLAMP macro */
#include <stdbool.h>

/* ── Public API ────────────────────────────────────────────────────────────── */

void pid_init(PID_t *pid, float kp, float ki, float kd,
              float out_min, float out_max)
{
    pid->kp           = kp;
    pid->ki           = ki;
    pid->kd           = kd;
    pid->integral     = 0.0f;
    pid->prev_error   = 0.0f;
    pid->out_min      = out_min;
    pid->out_max      = out_max;
    pid->soft_setpoint = 0.0f;
    pid->softstart_done = false;
}

float pid_update(PID_t *pid, float setpoint, float measurement, float dt)
{
    float error = setpoint - measurement;

    /* Proportional */
    float p_out = pid->kp * error;

    /* Integral with anti-windup clamp */
    pid->integral += pid->ki * error * dt;
    pid->integral  = CLAMP(pid->integral, pid->out_min, pid->out_max);

    /* Derivative on error (not measurement) — causes a kick on fast setpoint
       changes, but acceptable here because soft-start ramps are slow and
       Kd is small.  Use measurement-based derivative if kick becomes an issue.*/
    float d_out = pid->kd * (error - pid->prev_error) / dt;
    pid->prev_error = error;

    /* Sum and clamp output */
    float output = p_out + pid->integral + d_out;
    return CLAMP(output, pid->out_min, pid->out_max);
}

float pid_softstart_tick(PID_t *pid, float target_v, float step_v)
{
    if (pid->softstart_done) {
        return target_v;
    }

    pid->soft_setpoint += step_v;

    if (pid->soft_setpoint >= target_v) {
        pid->soft_setpoint  = target_v;
        pid->softstart_done = true;
    }

    return pid->soft_setpoint;
}

void pid_reset(PID_t *pid)
{
    pid->integral       = 0.0f;
    pid->prev_error     = 0.0f;
    pid->soft_setpoint  = 0.0f;
    pid->softstart_done = false;
}

void pid_set_gains(PID_t *pid, float kp, float ki, float kd)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    /* Reset integrator when gains change to avoid output step */
    pid->integral = 0.0f;
}
