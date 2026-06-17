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
 *   One signal per phase. The gate driver IC (e.g. DRV8302,
 *   IR2110 family) generates the complementary HS/LS pair
 *   with hardware deadtime — more reliable than software.
 *
 *   PIN_PWM_U = D9  (PB0) — TCA0 WO0  Phase U gate drive
 *   PIN_PWM_V = D10 (PB1) — TCA0 WO1  Phase V gate drive
 *   PIN_PWM_W = D5  (PB2) — TCA0 WO2  Phase W gate drive
 *
 * ---- SVPWM overview --------------------------------------
 * The αβ voltage vector is mapped to one of 6 active sectors.
 * Within each sector the vector is synthesised from the two
 * adjacent active voltage vectors and zero vectors (V0/V7).
 * This gives ~15% more DC bus utilisation than sinusoidal PWM
 * and produces lower harmonic distortion.
 *
 * PWM resolution: matches TCA0_PWM_MAX (1999 counts) at 10 kHz.
 * ============================================================ */

#include <stdint.h>
#include "../config.h"
#include "../control/transforms.h"
#include "../hal/pwm.h"

/* ---- Gate drive PWM pins --------------------------------- */
#define PIN_PWM_U       9       /* PB0 — TCA0 WO0 — Phase U         */
#define PIN_PWM_V       10      /* PB1 — TCA0 WO1 — Phase V         */
#define PIN_PWM_W       5       /* PB2 — TCA0 WO2 — Phase W         */

/* ---- PWM resolution (matches TCA0_PWM_MAX in hal/pwm.h) -- */
#define SVPWM_COUNTS    TCA0_PWM_MAX    /* 1999 counts = 10 kHz      */

/* ---- Duty cycle struct (one count value per phase) ------- */
typedef struct {
    uint16_t u;     /* Phase U PWM counts [0, SVPWM_COUNTS]         */
    uint16_t v;     /* Phase V PWM counts [0, SVPWM_COUNTS]         */
    uint16_t w;     /* Phase W PWM counts [0, SVPWM_COUNTS]         */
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
