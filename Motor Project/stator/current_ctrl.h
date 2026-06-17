#ifndef STATOR_CURRENT_CTRL_H
#define STATOR_CURRENT_CTRL_H

/* ============================================================
 * stator/current_ctrl.h — d/q axis current PI controllers
 *
 * Two independent PI loops run in the rotating dq reference
 * frame:
 *
 *   Id loop:  Id_ref → Vd   (controls rotor-aligned flux)
 *   Iq loop:  Iq_ref → Vq   (controls torque-producing current)
 *
 * For this EESM at base speed:
 *   Id_ref = 0       (flux is set entirely by the rotor field
 *                     current If — no stator d-axis contribution
 *                     needed in the non-salient case)
 *   Iq_ref = demand  (set by the outer speed loop or MATLAB)
 *
 * During field weakening (above base speed):
 *   Id_ref < 0       (negative d-axis current to counteract the
 *                     now-reduced rotor flux and keep Vout within
 *                     the inverter voltage limit)
 *
 * Output voltages Vd and Vq feed into inv_park() → inv_clarke()
 * → modulator for PWM generation.
 * ============================================================ */

#include "../control/pid.h"
#include "../config.h"

typedef struct {
    pid_t   id_pi;          /* d-axis current PI controller         */
    pid_t   iq_pi;          /* q-axis current PI controller         */

    /* Setpoints */
    float   id_ref_a;       /* d-axis current reference (A)         */
    float   iq_ref_a;       /* q-axis current reference (A)         */

    /* Measured values (populated by FOC before calling update) */
    float   id_meas_a;      /* d-axis current measured (A)          */
    float   iq_meas_a;      /* q-axis current measured (A)          */

    /* PI outputs */
    float   vd_out_v;       /* Vd voltage demand (V)                */
    float   vq_out_v;       /* Vq voltage demand (V)                */
} current_ctrl_t;

/* ---- Function prototypes --------------------------------- */

/* Initialise both PI controllers with gains from config.h   */
void current_ctrl_init(current_ctrl_t *cc);

/* Set new current references (called by FOC speed loop or MATLAB) */
void current_ctrl_set_ref(current_ctrl_t *cc, float id_ref, float iq_ref);

/* Update gains at runtime (called from MATLAB PKT_CMD_TUNE_GAINS) */
void current_ctrl_set_gains(current_ctrl_t *cc,
                             float kp_id, float ki_id,
                             float kp_iq, float ki_iq);

/* Run one tick — updates vd_out_v and vq_out_v */
void current_ctrl_update(current_ctrl_t *cc);

/* Reset both integrators (call on enable or fault clear)    */
void current_ctrl_reset(current_ctrl_t *cc);

#endif /* STATOR_CURRENT_CTRL_H */
