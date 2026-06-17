#ifndef CONTROL_TRANSFORMS_H
#define CONTROL_TRANSFORMS_H

/* ============================================================
 * control/transforms.h — Clarke and Park transforms
 *
 * The complete signal chain from 3-phase measurement to
 * rotating reference frame and back:
 *
 *  Measurement          Clarke              Park
 *  (Ia, Ib, Ic)  --->  (Iα, Iβ)  --->  (Id, Iq)
 *                                          |
 *                                       PI control
 *                                          |
 *  PWM outputs        Inv. Clarke     Inv. Park
 *  (Da, Db, Dc)  <---  (Vα, Vβ)  <---  (Vd, Vq)
 *
 * Convention:
 *   - Amplitude-invariant Clarke transform (peak value preserved)
 *   - Electrical angle θ used for Park (from resolver)
 *   - All angles in radians
 * ============================================================ */

#include "../config.h"

/* ---- 2-axis vector (α/β stationary or d/q rotating) ------ */
typedef struct {
    float alpha;    /* α-axis (stationary) or d-axis (rotating) */
    float beta;     /* β-axis (stationary) or q-axis (rotating) */
} vec2_t;

/* ---- 3-phase vector -------------------------------------- */
typedef struct {
    float a;        /* Phase A */
    float b;        /* Phase B */
    float c;        /* Phase C */
} vec3_t;

/* ============================================================
 * Forward transforms (measurement → dq frame)
 * ============================================================ */

/*
 * Clarke transform (3-phase → αβ stationary frame)
 *
 *   Iα =  Ia
 *   Iβ = (Ia + 2·Ib) / √3
 *
 * Uses the amplitude-invariant form. With balanced 3-phase
 * currents (Ia + Ib + Ic = 0) only two measurements are
 * needed; Ic is reconstructed automatically.
 */
vec2_t clarke(vec3_t abc);

/*
 * Park transform (αβ stationary → dq rotating frame)
 *
 *   Id =  Iα·cos(θ) + Iβ·sin(θ)
 *   Iq = -Iα·sin(θ) + Iβ·cos(θ)
 *
 * θ is the electrical rotor angle from the resolver.
 * Id aligns with the rotor field axis (controls flux).
 * Iq is 90° ahead (controls torque).
 */
vec2_t park(vec2_t alpha_beta, float theta_elec_rad);

/* ============================================================
 * Inverse transforms (dq frame → modulation signals)
 * ============================================================ */

/*
 * Inverse Park transform (dq rotating → αβ stationary)
 *
 *   Vα = Vd·cos(θ) - Vq·sin(θ)
 *   Vβ = Vd·sin(θ) + Vq·cos(θ)
 */
vec2_t inv_park(vec2_t dq, float theta_elec_rad);

/*
 * Inverse Clarke transform (αβ → 3-phase)
 *
 *   Va =  Vα
 *   Vb = (-Vα + √3·Vβ) / 2
 *   Vc = (-Vα - √3·Vβ) / 2
 *
 * Output is normalised to [-1, +1] (duty cycle fraction).
 * The modulator (modulator.h) scales these to PWM counts.
 */
vec3_t inv_clarke(vec2_t alpha_beta);

#endif /* CONTROL_TRANSFORMS_H */
