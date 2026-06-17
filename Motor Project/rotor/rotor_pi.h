#ifndef ROTOR_PI_H
#define ROTOR_PI_H

/* ============================================================
 * rotor_pi.h — PI controller for rotor field current
 *
 * Separate from the generic control/pid.h so rotor-specific
 * anti-windup and clamping logic can be tuned independently.
 * ============================================================ */

#include <stdint.h>
#include "../config.h"

typedef struct {
    /* Gains */
    float kp;               /* Proportional gain                        */
    float ki;               /* Integral gain                            */

    /* State */
    float integrator;       /* Integrator accumulator                   */
    float prev_error;       /* Error from last tick (unused in PI,
                               kept for future PID extension)           */

    /* Output limits — map to [0.0, 1.0] duty cycle */
    float out_min;          /* Minimum output (0.0 = 0% duty)          */
    float out_max;          /* Maximum output (1.0 = 100% duty)        */

    /* Anti-windup: integrator clamped to these bounds */
    float int_min;
    float int_max;

    /* Sample period */
    float dt;               /* 1.0f / ROTOR_LOOP_FREQ_HZ (seconds)     */
} rotor_pi_t;

/* Initialise with gains from config.h defaults */
void rotor_pi_init(rotor_pi_t *pi);

/* Set gains at runtime (e.g. from MATLAB PKT_CMD_TUNE_GAINS) */
void rotor_pi_set_gains(rotor_pi_t *pi, float kp, float ki);

/* Run one control tick — returns duty cycle [0.0, 1.0] */
float rotor_pi_update(rotor_pi_t *pi, float setpoint, float measured);

/* Reset integrator (call on enable or fault clear) */
void rotor_pi_reset(rotor_pi_t *pi);

#endif /* ROTOR_PI_H */
