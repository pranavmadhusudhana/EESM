#include "protection.h"
#include <math.h>

/* ============================================================
 * stator/protection.c — Stator protection checks
 * ============================================================ */

/* Latched fault register — persists until explicitly cleared */
static uint32_t s_fault_flags = 0;

uint32_t stator_protection_check(const adc_measurements_t *m, float vbus_v)
{
    /* ---- 1. Phase overcurrent ------------------------------ */
    /*
     * Check absolute value of each phase current against the
     * peak current limit. Current can be negative (reverse
     * half-cycle) so we use fabsf().
     */
    if (fabsf(m->ia_a) > STATOR_PEAK_CURRENT_A)
        s_fault_flags |= STATOR_FAULT_OC_A;

    if (fabsf(m->ib_a) > STATOR_PEAK_CURRENT_A)
        s_fault_flags |= STATOR_FAULT_OC_B;

    if (fabsf(m->ic_a) > STATOR_PEAK_CURRENT_A)
        s_fault_flags |= STATOR_FAULT_OC_C;

    /* ---- 2. Back-EMF overvoltage --------------------------- */
    /*
     * The back-EMF sensors measure instantaneous phase voltages
     * (relative to the negative DC bus rail or neutral).
     * If the peak exceeds BEMF_OVERVOLT_THRESHOLD_V the motor
     * is operating beyond its voltage envelope — likely caused
     * by overspeed or an insufficient field weakening response.
     * Tripping here prevents shoot-through and winding damage.
     */
    if (fabsf(m->va_v) > BEMF_OVERVOLT_THRESHOLD_V)
        s_fault_flags |= STATOR_FAULT_BEMF_A;

    if (fabsf(m->vb_v) > BEMF_OVERVOLT_THRESHOLD_V)
        s_fault_flags |= STATOR_FAULT_BEMF_B;

    if (fabsf(m->vc_v) > BEMF_OVERVOLT_THRESHOLD_V)
        s_fault_flags |= STATOR_FAULT_BEMF_C;

    /* ---- 3. DC bus voltage window -------------------------- */
    if (vbus_v > DC_BUS_OVERVOLT_V)
        s_fault_flags |= STATOR_FAULT_OV_BUS;

    if (vbus_v < DC_BUS_UNDERVOLT_V)
        s_fault_flags |= STATOR_FAULT_UV_BUS;

    return s_fault_flags;
}

uint32_t stator_protection_get_faults(void)
{
    return s_fault_flags;
}

void stator_protection_clear(void)
{
    s_fault_flags = 0;
}

uint8_t stator_protection_any_fault(void)
{
    return (s_fault_flags != 0) ? 1 : 0;
}
