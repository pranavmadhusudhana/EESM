#include "pid.h"

/* ============================================================
 * control/pid.c — Generic PI controller implementation
 * ============================================================ */

void pid_init(pid_t *p, float kp, float ki, float dt,
              float out_min, float out_max)
{
    p->kp          = kp;
    p->ki          = ki;
    p->dt          = dt;
    p->integrator  = 0.0f;
    p->out_min     = out_min;
    p->out_max     = out_max;
    /* Integrator limits match output limits by default.
     * Tighten int_min/int_max after init if desired.       */
    p->int_min     = out_min;
    p->int_max     = out_max;
}

void pid_set_gains(pid_t *p, float kp, float ki)
{
    p->kp = kp;
    p->ki = ki;
}

float pid_update(pid_t *p, float setpoint, float measured)
{
    float error  = setpoint - measured;

    /* Proportional term */
    float p_term = p->kp * error;

    /* Integral term — accumulate then clamp (clamping anti-windup).
     * Clamping prevents the integrator from winding up when the
     * output is saturated, which would cause overshoot on recovery. */
    p->integrator += p->ki * error * p->dt;
    if (p->integrator > p->int_max) p->integrator = p->int_max;
    if (p->integrator < p->int_min) p->integrator = p->int_min;

    /* Total output — clamp to output limits */
    float output = p_term + p->integrator;
    if (output > p->out_max) output = p->out_max;
    if (output < p->out_min) output = p->out_min;

    return output;
}

void pid_reset(pid_t *p)
{
    p->integrator = 0.0f;
}
