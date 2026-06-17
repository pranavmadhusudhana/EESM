#ifndef STATOR_PROTECTION_H
#define STATOR_PROTECTION_H

/* ============================================================
 * stator/protection.h — Stator inverter protection
 *
 * Monitors:
 *   1. Phase overcurrent  — any phase current > STATOR_PEAK_CURRENT_A
 *   2. Back-EMF overvoltage — any phase back-EMF > threshold
 *      This indicates the motor is being driven beyond its
 *      voltage rating (e.g. overspeed, load dump, or flux
 *      weakening not keeping up). The threshold is derived
 *      from the DC bus voltage with a safety margin.
 *   3. DC bus overvoltage / undervoltage
 *
 * All faults latch — call stator_protection_clear() to reset
 * (after the underlying condition has been resolved).
 *
 * The fault bitmask uses the FAULT_FLAG_* defines in protocol.h
 * so that the same word can be sent directly in a
 * PKT_TELEM_FAULT packet to MATLAB.
 * ============================================================ */

#include <stdint.h>
#include "../config.h"
#include "../hal/adc.h"

/* ---- Back-EMF protection threshold ----------------------- */
/* Maximum permissible peak phase back-EMF voltage.
 * Set to 90% of the peak phase voltage the inverter can
 * produce: Vpeak = Vbus / √3  → leave 10% margin.           */
#define BEMF_OVERVOLT_THRESHOLD_V   (DC_BUS_VOLTAGE_V / SQRT3_F * 0.9f)

/* ---- Fault flag bitmask ---------------------------------- */
/* Mirrors FAULT_FLAG_* in comms/protocol.h                  */
#define STATOR_FAULT_OC_A       (1u << 0)   /* Phase A overcurrent       */
#define STATOR_FAULT_OC_B       (1u << 1)   /* Phase B overcurrent       */
#define STATOR_FAULT_OC_C       (1u << 2)   /* Phase C overcurrent       */
#define STATOR_FAULT_BEMF_A     (1u << 3)   /* Phase A back-EMF overvolt */
#define STATOR_FAULT_BEMF_B     (1u << 4)   /* Phase B back-EMF overvolt */
#define STATOR_FAULT_BEMF_C     (1u << 5)   /* Phase C back-EMF overvolt */
#define STATOR_FAULT_OV_BUS     (1u << 6)   /* DC bus overvoltage        */
#define STATOR_FAULT_UV_BUS     (1u << 7)   /* DC bus undervoltage       */

/* ---- Function prototypes --------------------------------- */

/*
 * Run all protection checks against the latest ADC measurements.
 * Returns updated fault bitmask (also stored internally).
 * Call once per FOC tick BEFORE running control loops.
 */
uint32_t stator_protection_check(const adc_measurements_t *m,
                                  float vbus_v);

/* Returns the current latched fault bitmask (0 = no fault)  */
uint32_t stator_protection_get_faults(void);

/* Clear all latched faults (only call when safe to do so)   */
void stator_protection_clear(void);

/* Returns 1 if any fault is active */
uint8_t stator_protection_any_fault(void);

#endif /* STATOR_PROTECTION_H */
