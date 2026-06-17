#include "foc.h"

/* ============================================================
 * stator/foc.c — Field-Oriented Control coordinator
 *
 * Call foc_update() from your main timer ISR at 10 kHz.
 * All sub-module calls follow the sequence documented in foc.h.
 * ============================================================ */

/* Speed PI output limits — Iq demand cannot exceed peak stator current */
#define SPEED_PI_OUT_MIN    (-STATOR_PEAK_CURRENT_A)
#define SPEED_PI_OUT_MAX    ( STATOR_PEAK_CURRENT_A)

/* Speed PI sample period matches the speed loop rate */
#define SPEED_LOOP_DT       (1.0f / ((float)CONTROL_LOOP_FREQ_HZ \
                                     / (float)FOC_SPEED_LOOP_DIVIDER))

void foc_init(foc_t *f)
{
    /* Initialise all sub-modules */
    current_ctrl_init(&f->cc);
    resolver_init(&f->resolver);
    modulator_init();
    adc_init();

    /* Outer speed PI:
     *   Kp / Ki — placeholder; tune empirically or from MATLAB.
     *   A conservative starting point is a bandwidth of ~50 Hz
     *   (much slower than the 1 kHz current loop).              */
    pid_init(&f->speed_pi,
             1.0f,                  /* Kp — RPM error → A        */
             0.5f,                  /* Ki                        */
             SPEED_LOOP_DT,
             SPEED_PI_OUT_MIN,
             SPEED_PI_OUT_MAX);

    /* Default setpoints */
    f->speed_ref_rpm  = 0.0f;
    f->iq_ref_ext_a   = 0.0f;
    f->id_ref_a       = 0.0f;
    f->use_speed_loop = 1;          /* Default: speed loop mode  */

    /* Intermediate signals */
    f->id_a            = 0.0f;
    f->iq_a            = 0.0f;
    f->theta_elec_rad  = 0.0f;
    f->speed_rpm       = 0.0f;
    f->vbus_v          = DC_BUS_VOLTAGE_V;

    /* State */
    f->enabled     = 0;
    f->fault_flags = 0;
    f->tick_count  = 0;
}

void foc_enable(foc_t *f)
{
    if (f->fault_flags != 0) return;    /* Must clear faults first */
    current_ctrl_reset(&f->cc);
    pid_reset(&f->speed_pi);
    f->enabled = 1;
}

void foc_disable(foc_t *f)
{
    f->enabled = 0;
    modulator_disable();
}

void foc_set_speed_ref(foc_t *f, float speed_rpm)
{
    f->speed_ref_rpm  = speed_rpm;
    f->use_speed_loop = 1;
}

void foc_set_torque_ref(foc_t *f, float iq_ref_a)
{
    f->iq_ref_ext_a   = iq_ref_a;
    f->use_speed_loop = 0;
}

void foc_set_id_ref(foc_t *f, float id_ref_a)
{
    /* d-axis ref: 0 in base speed range, negative for field weakening */
    f->id_ref_a = id_ref_a;
}

void foc_set_vbus(foc_t *f, float vbus_v)
{
    f->vbus_v = vbus_v;
}

void foc_set_speed_gains(foc_t *f, float kp, float ki)
{
    pid_set_gains(&f->speed_pi, kp, ki);
}

void foc_clear_faults(foc_t *f)
{
    stator_protection_clear();
    f->fault_flags = 0;
}

/* ============================================================
 * Main FOC tick
 * ============================================================ */
void foc_update(foc_t *f)
{
    f->tick_count++;

    /* ---- Step 1: Read all ADC channels -------------------- */
    adc_read_all(&f->adc);

    /* ---- Step 2: Run protection checks -------------------- */
    /*
     * Protection runs unconditionally every tick — even when
     * the controller is disabled — so faults are latched
     * immediately if the hardware is in a dangerous state.
     */
    f->fault_flags = stator_protection_check(&f->adc, f->vbus_v);
    if (stator_protection_any_fault()) {
        /* Trip: zero all gate outputs and stop              */
        modulator_disable();
        f->enabled = 0;
        return;
    }

    /* ---- Step 3: Update resolver (position + speed) ------- */
    resolver_update(&f->resolver);
    f->theta_elec_rad = f->resolver.theta_elec_rad;
    f->speed_rpm      = f->resolver.speed_rpm;

    /* ---- If disabled, keep outputs zero and exit ----------- */
    if (!f->enabled) {
        modulator_disable();
        return;
    }

    /* ---- Step 4: Outer speed loop (decimated) ------------- */
    /*
     * Runs every FOC_SPEED_LOOP_DIVIDER ticks (1 kHz).
     * Generates Iq_ref from speed error.
     * In torque-control mode (use_speed_loop = 0), Iq_ref is
     * set directly from the external reference.
     */
    if (f->use_speed_loop &&
        (f->tick_count % FOC_SPEED_LOOP_DIVIDER == 0))
    {
        float iq_demand = pid_update(&f->speed_pi,
                                     f->speed_ref_rpm,
                                     f->speed_rpm);
        current_ctrl_set_ref(&f->cc, f->id_ref_a, iq_demand);
    }
    else if (!f->use_speed_loop)
    {
        current_ctrl_set_ref(&f->cc, f->id_ref_a, f->iq_ref_ext_a);
    }

    /* ---- Step 5: Clarke transform ------------------------- */
    /*
     *  (Ia, Ib, Ic) → (Iα, Iβ) stationary frame
     *  Ic is already reconstructed in adc_read_all() as -Ia-Ib.
     */
    vec3_t abc = { f->adc.ia_a, f->adc.ib_a, f->adc.ic_a };
    vec2_t alpha_beta = clarke(abc);

    /* ---- Step 6: Park transform --------------------------- */
    /*
     *  (Iα, Iβ, θ_elec) → (Id, Iq) rotating dq frame
     */
    vec2_t dq = park(alpha_beta, f->theta_elec_rad);
    f->id_a = dq.alpha;  /* d-axis: flux-producing component    */
    f->iq_a = dq.beta;   /* q-axis: torque-producing component  */

    /* ---- Step 7: Current PI controllers ------------------- */
    /*
     * Feed measured d/q currents into the PI controllers.
     * Vd and Vq outputs are the demanded stator voltages in
     * the rotating reference frame.
     */
    f->cc.id_meas_a = f->id_a;
    f->cc.iq_meas_a = f->iq_a;
    current_ctrl_update(&f->cc);

    /* ---- Step 8: Inverse Park transform ------------------- */
    /*
     *  (Vd, Vq, θ_elec) → (Vα, Vβ) stationary frame
     */
    vec2_t vdq = { f->cc.vd_out_v, f->cc.vq_out_v };
    vec2_t v_alpha_beta = inv_park(vdq, f->theta_elec_rad);

    /* ---- Step 9: SVPWM modulator -------------------------- */
    /*
     *  (Vα, Vβ) → 6 gate PWM duty cycles → output to pins
     *  14–19 (UH/UL/VH/VL/WH/WL).
     */
    modulator_update(v_alpha_beta, f->vbus_v, &f->duties);
}
