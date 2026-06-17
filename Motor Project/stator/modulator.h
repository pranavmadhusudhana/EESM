#ifndef STATOR_MODULATOR_H
#define STATOR_MODULATOR_H

/* ============================================================
 * stator/modulator.h — Space Vector PWM (SVPWM) modulator
 *
 * Takes the αβ voltage demands from the inverse Park transform
 * and produces 6 gate drive PWM duty cycles for the 3-phase
 * inverter (one high-side and one low-side per phase leg).
 *
 * ---- Gate drive PWM output pins --------------------------
 *   PIN_PWM_UH = 14   Phase U high-side  (complementary pair)
 *   PIN_PWM_UL = 15   Phase U low-side
 *   PIN_PWM_VH = 16   Phase V high-side
 *   PIN_PWM_VL = 17   Phase V low-side
 *   PIN_PWM_WH = 18   Phase W high-side
 *   PIN_PWM_WL = 19   Phase W low-side
 *
 * ---- SVPWM overview --------------------------------------
 * The αβ voltage vector is mapped to one of 6 active sectors.
 * Within each sector the vector is synthesised from the two
 * adjacent active voltage vectors and zero vectors (V0/V7).
 * This gives ~15% more DC bus utilisation than sinusoidal PWM
 * and produces lower harmonic distortion.
 *
 * PWM resolution: 10-bit (0–1023 counts) at CONTROL_LOOP_FREQ_HZ.
 * ============================================================ */

#include <stdint.h>
#include "../config.h"
#include "../control/transforms.h"

/* ---- Gate drive PWM pins --------------------------------- */
#define PIN_PWM_UH      14      /* Phase U — high side gate drive   */
#define PIN_PWM_UL      15      /* Phase U — low side gate drive    */
#define PIN_PWM_VH      16      /* Phase V — high side gate drive   */
#define PIN_PWM_VL      17      /* Phase V — low side gate drive    */
#define PIN_PWM_WH      18      /* Phase W — high side gate drive   */
#define PIN_PWM_WL      19      /* Phase W — low side gate drive    */

/* ---- PWM resolution -------------------------------------- */
#define SVPWM_COUNTS    1023U   /* 10-bit PWM counter period        */

/* ---- Duty cycle struct (one per phase, high + low) ------- */
typedef struct {
    uint16_t uh; uint16_t ul;   /* Phase U high/low duty counts     */
    uint16_t vh; uint16_t vl;   /* Phase V high/low duty counts     */
    uint16_t wh; uint16_t wl;   /* Phase W high/low duty counts     */
} svpwm_duties_t;

/* ---- Function prototypes --------------------------------- */

/* Initialise PWM pins as outputs */
void modulator_init(void);

/*
 * Run SVPWM:
 *   alpha_beta — Vα/Vβ voltage demands from inv_park() (V)
 *   vbus_v     — measured DC bus voltage (V), used for normalisation
 *
 * Populates duties and writes them to the PWM pins.
 */
void modulator_update(vec2_t alpha_beta, float vbus_v,
                      svpwm_duties_t *duties);

/* Force all gate outputs to zero (safe state) */
void modulator_disable(void);

#endif /* STATOR_MODULATOR_H */
