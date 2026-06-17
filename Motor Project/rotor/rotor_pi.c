#include "rotor_pi.h"

/* ============================================================
 * rotor_pi.c — PI controller implementation for rotor current
 * ============================================================ */

void rotor_pi_init(rotor_pi_t *pi)
{
    pi->kp          = KP_ROTOR_DEFAULT;
    pi->ki          = KI_ROTOR_DEFAULT;
    pi->integrator  = 0.0f;
    pi->prev_error  = 0.0f;
    pi->out_min     = 0.0f;
    pi->out_max     = 1.0f;
    pi->int_min     = 0.0f;
    pi->int_max     = 1.0f;
    pi->dt          = 1.0f / (float)ROTOR_LOOP_FREQ_HZ;
}

void rotor_pi_set_gains(rotor_pi_t *pi, float kp, float ki)
{
    pi->kp = kp;
    pi->ki = ki;
}

float rotor_pi_update(rotor_pi_t *pi, float setpoint, float measured)
{
    float error = setpoint - measured;

    /* Proportional term */
    float p_term = pi->kp * error;

    /* Integral term with clamping anti-windup */
    pi->integrator += pi->ki * error * pi->dt;
    if (pi->integrator > pi->int_max) pi->integrator = pi->int_max;
    if (pi->integrator < pi->int_min) pi->integrator = pi->int_min;

    /* Sum and clamp output to duty cycle range */
    float output = p_term + pi->integrator;
    if (output > pi->out_max) output = pi->out_max;
    if (output < pi->out_min) output = pi->out_min;

    pi->prev_error = error;
    return output;
}

void rotor_pi_reset(rotor_pi_t *pi)
{
    pi->integrator = 0.0f;
    pi->prev_error = 0.0f;
}
