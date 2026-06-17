#include "transforms.h"
#include <math.h>

/* ============================================================
 * control/transforms.c — Clarke and Park implementations
 * ============================================================ */

/* ---- Clarke transform ------------------------------------ */
vec2_t clarke(vec3_t abc)
{
    vec2_t out;

    /*
     * Amplitude-invariant Clarke:
     *   Iα = Ia
     *   Iβ = (Ia + 2·Ib) / √3
     *
     * This preserves peak amplitude so that the PI controller
     * setpoints directly correspond to physical peak currents.
     * Ic = -Ia - Ib is implicit (Kirchhoff) — not needed here.
     */
    out.alpha = abc.a;
    out.beta  = (abc.a + 2.0f * abc.b) * (1.0f / SQRT3_F);

    return out;
}

/* ---- Park transform -------------------------------------- */
vec2_t park(vec2_t ab, float theta)
{
    vec2_t out;
    float  cos_t = cosf(theta);
    float  sin_t = sinf(theta);

    /*
     *   Id =  Iα·cos(θ) + Iβ·sin(θ)
     *   Iq = -Iα·sin(θ) + Iβ·cos(θ)
     *
     * Id (d-axis): aligned with rotor field — controls flux.
     *             For an EESM with a separate rotor exciter,
     *             Id_ref is typically 0 in the base speed range
     *             (flux is set by the rotor field current If).
     *
     * Iq (q-axis): 90° ahead of rotor field — controls torque.
     *             Torque ≈ (3/2)·p·If·Lm·Iq
     */
    out.alpha = ( ab.alpha * cos_t) + (ab.beta * sin_t);  /* Id */
    out.beta  = (-ab.alpha * sin_t) + (ab.beta * cos_t);  /* Iq */

    return out;
}

/* ---- Inverse Park transform ------------------------------ */
vec2_t inv_park(vec2_t dq, float theta)
{
    vec2_t out;
    float  cos_t = cosf(theta);
    float  sin_t = sinf(theta);

    /*
     *   Vα = Vd·cos(θ) - Vq·sin(θ)
     *   Vβ = Vd·sin(θ) + Vq·cos(θ)
     */
    out.alpha = (dq.alpha * cos_t) - (dq.beta * sin_t);   /* Vα */
    out.beta  = (dq.alpha * sin_t) + (dq.beta * cos_t);   /* Vβ */

    return out;
}

/* ---- Inverse Clarke transform ---------------------------- */
vec3_t inv_clarke(vec2_t ab)
{
    vec3_t out;

    /*
     *   Va =  Vα
     *   Vb = (-Vα + √3·Vβ) / 2
     *   Vc = (-Vα - √3·Vβ) / 2
     *
     * Output range is proportional to input magnitude.
     * The modulator normalises these against Vbus/2 to produce
     * duty cycles in [-1, +1] before converting to PWM counts.
     */
    out.a =  ab.alpha;
    out.b = (-ab.alpha + SQRT3_F * ab.beta) * 0.5f;
    out.c = (-ab.alpha - SQRT3_F * ab.beta) * 0.5f;

    return out;
}
