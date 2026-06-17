#include "current_ctrl.h"

/* ============================================================
 * stator/current_ctrl.c — d/q current PI controller
 * ============================================================ */

void current_ctrl_init(current_ctrl_t *cc)
{
    float dt      = 1.0f / (float)CONTROL_LOOP_FREQ_HZ;

    /* PI output limits are ± half the DC bus voltage.
     * The inverter cannot produce more than Vbus/2 phase voltage. */
    float v_limit = DC_BUS_VOLTAGE_V * 0.5f;

    pid_init(&cc->id_pi, KP_ID_DEFAULT, KI_ID_DEFAULT, dt, -v_limit, v_limit);
    pid_init(&cc->iq_pi, KP_IQ_DEFAULT, KI_IQ_DEFAULT, dt, -v_limit, v_limit);

    cc->id_ref_a  = 0.0f;
    cc->iq_ref_a  = 0.0f;
    cc->id_meas_a = 0.0f;
    cc->iq_meas_a = 0.0f;
    cc->vd_out_v  = 0.0f;
    cc->vq_out_v  = 0.0f;
}

void current_ctrl_set_ref(current_ctrl_t *cc, float id_ref, float iq_ref)
{
    /* Clamp references to rated peak current */
    if (id_ref >  STATOR_PEAK_CURRENT_A) id_ref =  STATOR_PEAK_CURRENT_A;
    if (id_ref < -STATOR_PEAK_CURRENT_A) id_ref = -STATOR_PEAK_CURRENT_A;
    if (iq_ref >  STATOR_PEAK_CURRENT_A) iq_ref =  STATOR_PEAK_CURRENT_A;
    if (iq_ref < -STATOR_PEAK_CURRENT_A) iq_ref = -STATOR_PEAK_CURRENT_A;

    cc->id_ref_a = id_ref;
    cc->iq_ref_a = iq_ref;
}

void current_ctrl_set_gains(current_ctrl_t *cc,
                             float kp_id, float ki_id,
                             float kp_iq, float ki_iq)
{
    pid_set_gains(&cc->id_pi, kp_id, ki_id);
    pid_set_gains(&cc->iq_pi, kp_iq, ki_iq);
}

void current_ctrl_update(current_ctrl_t *cc)
{
    /*
     * Run both PI controllers independently.
     * id_meas_a and iq_meas_a must be populated by the FOC
     * coordinator (foc.c) before calling this function.
     */
    cc->vd_out_v = pid_update(&cc->id_pi, cc->id_ref_a, cc->id_meas_a);
    cc->vq_out_v = pid_update(&cc->iq_pi, cc->iq_ref_a, cc->iq_meas_a);
}

void current_ctrl_reset(current_ctrl_t *cc)
{
    pid_reset(&cc->id_pi);
    pid_reset(&cc->iq_pi);
    cc->vd_out_v = 0.0f;
    cc->vq_out_v = 0.0f;
}
