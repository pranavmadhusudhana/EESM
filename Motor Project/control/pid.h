#ifndef CONTROL_PID_H
#define CONTROL_PID_H

/* ============================================================
 * control/pid.h — Generic PI controller
 *
 * Used by:
 *   stator/current_ctrl.c  — Id and Iq current loops
 *   stator/foc.c           — outer speed loop
 *
 * Features:
 *   - Symmetric output clamping
 *   - Integrator clamping (anti-windup)
 *   - Runtime gain update (for MATLAB tuning via TCP)
 * ============================================================ */

#include <stdint.h>

typedef struct {
    /* Gains */
    float kp;           /* Proportional gain                        */
    float ki;           /* Integral gain                            */

    /* State */
    float integrator;   /* Running integral accumulator             */

    /* Limits */
    float out_min;      /* Lower clamp on output                    */
    float out_max;      /* Upper clamp on output                    */
    float int_min;      /* Lower clamp on integrator (anti-windup)  */
    float int_max;      /* Upper clamp on integrator (anti-windup)  */

    /* Sample period */
    float dt;           /* Seconds per tick                         */
} pid_t;

/* Initialise with explicit gains and limits */
void pid_init(pid_t *p, float kp, float ki, float dt,
              float out_min, float out_max);

/* Update gains at runtime (e.g. MATLAB PKT_CMD_TUNE_GAINS) */
void pid_set_gains(pid_t *p, float kp, float ki);

/* Run one tick: returns control output */
float pid_update(pid_t *p, float setpoint, float measured);

/* Zero the integrator (call on enable or fault clear) */
void pid_reset(pid_t *p);

#endif /* CONTROL_PID_H */
