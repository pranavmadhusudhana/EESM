#include "rotor_protection.h"

/* ============================================================
 * rotor_protection.c — Rotor exciter protection checks
 * ============================================================ */

uint8_t rotor_protection_check(float if_meas_a)
{
    /* Overcurrent: measured rotor current exceeds peak limit */
    if (if_meas_a > ROTOR_PEAK_CURRENT_A)
        return 1;

    /* Negative current (hardware fault / wiring issue) */
    if (if_meas_a < -0.5f)
        return 1;

    return 0;
}
