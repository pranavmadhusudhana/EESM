#ifndef ROTOR_PROTECTION_H
#define ROTOR_PROTECTION_H

/* ============================================================
 * rotor_protection.h — Rotor exciter protection checks
 * ============================================================ */

#include <stdint.h>
#include "../config.h"

/* Returns 1 if a fault condition is detected, 0 if clear */
uint8_t rotor_protection_check(float if_meas_a);

#endif /* ROTOR_PROTECTION_H */
