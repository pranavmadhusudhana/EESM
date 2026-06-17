#include "modulator.h"
#include <math.h>

/* ============================================================
 * stator/modulator.c — Space Vector PWM implementation
 *
 * Algorithm:
 *   1. Normalise Vα, Vβ by (Vbus / √3) to get per-unit vector
 *   2. Determine sector (1–6) from αβ angle
 *   3. Compute on-times T1, T2 for adjacent active vectors
 *   4. Compute T0 (zero vector time) = Ts - T1 - T2
 *   5. Map T1, T2, T0 to switching sequences for each phase
 *   6. Convert to PWM counts and write to pins
 * ============================================================ */

/* ---- HAL stubs (override per platform) ------------------- */

__attribute__((weak))
void hal_pwm_pin_output(uint8_t pin)
{
    /* Arduino: pinMode(pin, OUTPUT);                          */
    (void)pin;
}

__attribute__((weak))
void hal_pwm_write(uint8_t pin, uint16_t counts)
{
    /* Arduino (10-bit):  analogWrite requires 8-bit; use     */
    /*   timer registers directly for 10-bit resolution.      */
    /* RPi:               write to PWM peripheral register.   */
    (void)pin; (void)counts;
}

/* ---- Clamp helper ---------------------------------------- */
static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* ============================================================
 * SVPWM core
 * ============================================================ */

/*
 * Sector determination:
 *   The αβ plane is divided into 6 sectors of 60° each.
 *   We use the three reference voltages Vref1, Vref2, Vref3
 *   to determine the sector without calling atan2f.
 *
 *   Vref1 = Vβ
 *   Vref2 = (√3·Vα - Vβ) / 2
 *   Vref3 = (-√3·Vα - Vβ) / 2
 *
 *   Sector is computed from the signs of Vref1..3 (classic
 *   look-up used in TI motor control reference designs).
 */
static uint8_t svpwm_sector(float va, float vb)
{
    float vref1 =  vb;
    float vref2 = ( SQRT3_F * va - vb) * 0.5f;
    float vref3 = (-SQRT3_F * va - vb) * 0.5f;

    uint8_t sec = 0;
    if (vref1 > 0.0f) sec |= 1;
    if (vref2 > 0.0f) sec |= 2;
    if (vref3 > 0.0f) sec |= 4;

    /* Map bitmask to sector 1–6 */
    const uint8_t lut[8] = {0, 1, 6, 2, 5, 4, 3, 0};
    return lut[sec & 0x07];
}

void modulator_init(void)
{
    uint8_t pins[] = {
        PIN_PWM_UH, PIN_PWM_UL,
        PIN_PWM_VH, PIN_PWM_VL,
        PIN_PWM_WH, PIN_PWM_WL
    };
    for (int i = 0; i < 6; i++) {
        hal_pwm_pin_output(pins[i]);
        hal_pwm_write(pins[i], 0);
    }
}

void modulator_update(vec2_t ab, float vbus_v, svpwm_duties_t *duties)
{
    /*
     * Normalise Vα, Vβ to per-unit with respect to the
     * maximum achievable phase voltage in SVPWM:
     *   Vmax_svpwm = Vbus / √3
     * Result is clamped to [-1, +1] to prevent overmodulation.
     */
    float vmax = vbus_v / SQRT3_F;
    if (vmax < 1.0f) vmax = 1.0f;   /* Guard against zero bus */

    float va_pu = clampf(ab.alpha / vmax, -1.0f, 1.0f);
    float vb_pu = clampf(ab.beta  / vmax, -1.0f, 1.0f);

    /* Determine sector */
    uint8_t sector = svpwm_sector(va_pu, vb_pu);

    /*
     * Compute active vector on-times T1, T2 (normalised to [0,1])
     * using the standard SVPWM equations per sector.
     * T0 = remaining time for zero vectors.
     */
    float t1, t2, t0;

    switch (sector) {
        case 1:
            t1 =  SQRT3_F * vb_pu - va_pu;
            t2 =  va_pu * SQRT3_F;
            break;
        case 2:
            t1 =  va_pu + vb_pu * SQRT3_F;
            t2 = -va_pu + vb_pu * SQRT3_F;
            break;
        case 3:
            t1 =  va_pu * SQRT3_F;
            t2 = -SQRT3_F * vb_pu + va_pu;   /* corrected sign */
            break;
        case 4:
            t1 = -SQRT3_F * vb_pu + va_pu;
            t2 = -va_pu * SQRT3_F;
            break;
        case 5:
            t1 = -va_pu - vb_pu * SQRT3_F;
            t2 =  va_pu - vb_pu * SQRT3_F;
            break;
        case 6:
            t1 = -va_pu * SQRT3_F;
            t2 =  SQRT3_F * vb_pu - va_pu;
            break;
        default:
            t1 = 0.0f; t2 = 0.0f;
            break;
    }

    /* Clamp to [0,1] and compute zero time */
    t1 = clampf(t1, 0.0f, 1.0f);
    t2 = clampf(t2, 0.0f, 1.0f);
    if (t1 + t2 > 1.0f) {
        /* Over-modulation: scale down proportionally */
        float scale = 1.0f / (t1 + t2);
        t1 *= scale;
        t2 *= scale;
    }
    t0 = (1.0f - t1 - t2) * 0.5f;  /* Split zero time symmetrically */

    /*
     * Map T1, T2, T0 to per-phase duty cycles (Ta, Tb, Tc)
     * using the standard sector switching table.
     * Each entry is [Ta, Tb, Tc] for that sector.
     */
    float ta, tb, tc;

    switch (sector) {
        case 1: ta = t1 + t2 + t0; tb = t2 + t0; tc = t0;          break;
        case 2: ta = t1 + t0;      tb = t1 + t2 + t0; tc = t0;     break;
        case 3: ta = t0;           tb = t1 + t2 + t0; tc = t2 + t0; break;
        case 4: ta = t0;           tb = t1 + t0; tc = t1 + t2 + t0; break;
        case 5: ta = t2 + t0;      tb = t0; tc = t1 + t2 + t0;     break;
        case 6: ta = t1 + t2 + t0; tb = t0; tc = t1 + t0;          break;
        default: ta = 0.5f; tb = 0.5f; tc = 0.5f; break;
    }

    /* Clamp duty cycles to [0, 1] */
    ta = clampf(ta, 0.0f, 1.0f);
    tb = clampf(tb, 0.0f, 1.0f);
    tc = clampf(tc, 0.0f, 1.0f);

    /*
     * Convert to PWM counts.
     * High-side duty = duty fraction × SVPWM_COUNTS
     * Low-side  duty = complementary (with deadtime managed by
     * gate driver hardware — not inserted in software here).
     */
    duties->uh = (uint16_t)(ta * SVPWM_COUNTS);
    duties->ul = (uint16_t)((1.0f - ta) * SVPWM_COUNTS);
    duties->vh = (uint16_t)(tb * SVPWM_COUNTS);
    duties->vl = (uint16_t)((1.0f - tb) * SVPWM_COUNTS);
    duties->wh = (uint16_t)(tc * SVPWM_COUNTS);
    duties->wl = (uint16_t)((1.0f - tc) * SVPWM_COUNTS);

    /* Write to PWM pins */
    hal_pwm_write(PIN_PWM_UH, duties->uh);
    hal_pwm_write(PIN_PWM_UL, duties->ul);
    hal_pwm_write(PIN_PWM_VH, duties->vh);
    hal_pwm_write(PIN_PWM_VL, duties->vl);
    hal_pwm_write(PIN_PWM_WH, duties->wh);
    hal_pwm_write(PIN_PWM_WL, duties->wl);
}

void modulator_disable(void)
{
    hal_pwm_write(PIN_PWM_UH, 0); hal_pwm_write(PIN_PWM_UL, 0);
    hal_pwm_write(PIN_PWM_VH, 0); hal_pwm_write(PIN_PWM_VL, 0);
    hal_pwm_write(PIN_PWM_WH, 0); hal_pwm_write(PIN_PWM_WL, 0);
}
