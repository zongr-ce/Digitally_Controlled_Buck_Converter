/**
 * @file    pid.h
 * @brief   Discrete PID controller with anti-windup and soft-start.
 *
 * Usage
 * -----
 *   PID_t  pid;
 *   pid_init(&pid, KP, KI, KD, DUTY_MIN_TICKS, DUTY_MAX_TICKS);
 *
 *   // In 100 µs TIM6 ISR:
 *   uint32_t duty = (uint32_t)pid_update(&pid, setpoint, measurement, DT);
 *   pwm_set_duty_ticks(duty);
 *
 * Anti-windup
 * -----------
 * The integral term is clamped to [out_min, out_max] every tick so it cannot
 * accumulate beyond the actuator limits.  This prevents overshoot when the
 * output is held below setpoint by a load or during soft-start.
 *
 * Soft-start
 * ----------
 * Call pid_softstart_tick() each PID tick instead of feeding the final
 * setpoint directly.  It ramps an internal shadow setpoint from 0 V to the
 * target at SOFTSTART_STEP_V per tick, then hands off seamlessly to normal
 * PID once the ramp completes.
 */

#ifndef PID_H
#define PID_H

#include <stdint.h>
#include <stdbool.h>

/* ── PID state structure ───────────────────────────────────────────────────── */
typedef struct {
    /* Tuning gains */
    float kp;
    float ki;
    float kd;

    /* Internal state */
    float integral;       /* accumulated I term                                */
    float prev_error;     /* error at previous tick (for D term)               */

    /* Output limits (in HRTIM ticks for this project)                         */
    float out_min;
    float out_max;

    /* Soft-start shadow setpoint */
    float soft_setpoint;  /* current ramped setpoint (V)                       */
    bool  softstart_done; /* true once ramp has reached target                 */
} PID_t;

/* ── API ───────────────────────────────────────────────────────────────────── */

/**
 * @brief Initialise the PID controller.
 * @param pid      Pointer to PID state struct.
 * @param kp       Proportional gain.
 * @param ki       Integral gain.
 * @param kd       Derivative gain.
 * @param out_min  Minimum output (HRTIM ticks), e.g. DUTY_MIN_TICKS.
 * @param out_max  Maximum output (HRTIM ticks), e.g. DUTY_MAX_TICKS.
 */
void  pid_init(PID_t *pid, float kp, float ki, float kd,
               float out_min, float out_max);

/**
 * @brief Compute one PID tick.
 * @param pid         Pointer to PID state.
 * @param setpoint    Target value (V).
 * @param measurement Measured value (V).
 * @param dt          Time step (s), typically PID_DT_S.
 * @return            Duty-cycle output in HRTIM ticks (clamped to [out_min, out_max]).
 */
float pid_update(PID_t *pid, float setpoint, float measurement, float dt);

/**
 * @brief Advance the soft-start ramp by one step.
 *        Call this each PID tick to get the current ramped setpoint.
 * @param pid        Pointer to PID state.
 * @param target_v   Final target voltage (V).
 * @param step_v     Ramp step per tick (V), e.g. SOFTSTART_STEP_V.
 * @return           Current soft-start setpoint to feed into pid_update().
 */
float pid_softstart_tick(PID_t *pid, float target_v, float step_v);

/**
 * @brief Reset integrator and soft-start state (call on fault recovery).
 * @param pid  Pointer to PID state.
 */
void  pid_reset(PID_t *pid);

/**
 * @brief Update gains at runtime (called from UART command handler).
 */
void  pid_set_gains(PID_t *pid, float kp, float ki, float kd);

#endif /* PID_H */
