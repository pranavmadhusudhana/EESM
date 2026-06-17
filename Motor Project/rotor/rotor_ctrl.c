#include "rotor_ctrl.h"
#include "rotor_protection.h"
#include "../hal/pwm.h"
#include "../hal/spi.h"
#include "../hal/gpio.h"
#include <stddef.h>

/* ============================================================
 * rotor_ctrl.c — Buck-boost SMPS rotor exciter control loop
 *
 * PWM outputs:
 *   Q_BUCK  — D3 / PA3 / TCB1 WO  (buck switch)
 *   Q_BOOST — D6 / PF4 / TCB0 WO  (boost switch)
 *
 * Current sense ADC:
 *   SPI CS on A3/D17 (PD0). Shares SPI0 bus with stator sensors.
 *   Called from main loop at 1 kHz — NOT inside the 10 kHz ISR.
 * ============================================================ */

/* ---- Internal helpers ------------------------------------- */

/* Convert raw ADC counts to rotor current (A) */
static float adc_to_current(uint16_t counts)
{
    float voltage = ((float)counts / (float)((1 << ADC_RESOLUTION_BITS) - 1))
                    * ADC_VREF_V;
    return voltage / CURRENT_SENSE_GAIN;
}

/* Convert duty cycle [0.0, 1.0] to PWM counts */
static uint8_t duty_to_counts(float duty)
{
    if (duty < 0.0f) duty = 0.0f;
    if (duty > 1.0f) duty = 1.0f;
    return (uint8_t)(duty * (float)ROTOR_PWM_COUNTS);
}

/* ---- Buck-boost PWM output -------------------------------- */
/*
 * Non-inverting buck-boost switching logic:
 *
 *  BUCK  mode: Q_BUCK switches at 'duty', Q_BOOST held LOW
 *              → Vout = Vin × duty  (steps voltage down)
 *
 *  BOOST mode: Q_BUCK held HIGH, Q_BOOST switches at (1-duty)
 *              → Vout = Vin / (1 - duty)  (steps voltage up)
 *
 * Mode is selected based on whether the PI duty output is
 * below or above BUCK_BOOST_BOUNDARY.
 */
static void apply_pwm(rotor_ctrl_t *rc)
{
    if (!rc->enabled || rc->fault) {
        /* Safe state — both switches off, rotor de-energised */
        pwm_rotor_disable();
        rc->conv_mode = ROTOR_MODE_DISABLED;
        return;
    }

    if (rc->duty < BUCK_BOOST_BOUNDARY) {
        /* ---- Buck mode ------------------------------------ */
        rc->conv_mode = ROTOR_MODE_BUCK;
        pwm_rotor_write(duty_to_counts(rc->duty), 0);
    } else {
        /* ---- Boost mode ----------------------------------- */
        /* Remap: boost duty starts from 0 at the boundary    */
        float boost_duty = (rc->duty - BUCK_BOOST_BOUNDARY)
                           / (1.0f - BUCK_BOOST_BOUNDARY);
        rc->conv_mode = ROTOR_MODE_BOOST;
        /* Q_BUCK held fully on (255), Q_BOOST switches       */
        pwm_rotor_write(ROTOR_PWM_COUNTS, duty_to_counts(boost_duty));
    }
}

/* ============================================================
 * Public API
 * ============================================================ */

void rotor_ctrl_init(rotor_ctrl_t *rc)
{
    rotor_pi_init(&rc->pi);

    rc->conv_mode  = ROTOR_MODE_DISABLED;
    rc->if_ref_a   = 0.0f;
    rc->if_meas_a  = 0.0f;
    rc->duty       = 0.0f;
    rc->speed_rpm  = 0.0f;
    rc->enabled    = 0;
    rc->fault      = 0;

    /* PWM pins configured by pwm_tcb0_init() / pwm_tcb1_init()
     * called from main(). CS pin configured by gpio_init_cs_pins(). */
    pwm_rotor_disable();
}

void rotor_ctrl_set_ref(rotor_ctrl_t *rc, float if_ref_a)
{
    /* Clamp to rated peak */
    if (if_ref_a > ROTOR_PEAK_CURRENT_A) if_ref_a = ROTOR_PEAK_CURRENT_A;
    if (if_ref_a < 0.0f)                 if_ref_a = 0.0f;
    rc->if_ref_a = if_ref_a;
}

void rotor_ctrl_set_speed(rotor_ctrl_t *rc, float speed_rpm)
{
    rc->speed_rpm = speed_rpm;
}

float rotor_ctrl_fw_ref(const rotor_ctrl_t *rc, float if_rated_a)
{
    /* Below base speed: full rated field current             */
    if (rc->speed_rpm <= ROTOR_BASE_SPEED_RPM)
        return if_rated_a;

    /* Above base speed: scale field current down inversely   */
    /* with speed to maintain constant air-gap flux           */
    /* If_ref = If_rated × (ω_base / ω)                      */
    float fw_ref = if_rated_a * (ROTOR_BASE_SPEED_RPM / rc->speed_rpm);

    /* Enforce minimum field — too little current risks       */
    /* loss of synchronism                                    */
    float if_min = if_rated_a * ROTOR_MIN_FIELD_RATIO;
    if (fw_ref < if_min) fw_ref = if_min;

    return fw_ref;
}

void rotor_ctrl_update(rotor_ctrl_t *rc)
{
    if (!rc->enabled) {
        apply_pwm(rc);  /* Keeps outputs at safe zero state   */
        return;
    }

    /* 1. Read rotor current from SPI ADC (CS on GPIO_PIN_CS_ROTOR) */
    const gpio_pin_t *cs = gpio_pin(GPIO_PIN_CS_ROTOR);
    gpio_low(cs);
    uint8_t b1 = spi_transfer(0x01);    /* Start bit               */
    uint8_t b2 = spi_transfer(0x80);    /* Ch0 single-ended        */
    uint8_t b3 = spi_transfer(0x00);    /* Clock out result        */
    gpio_high(cs);
    (void)b1;
    uint16_t adc_raw  = (uint16_t)(((b2 & 0x0F) << 8) | b3);
    rc->if_meas_a     = adc_to_current(adc_raw);

    /* 2. Protection check — faults latch until cleared */
    if (rotor_protection_check(rc->if_meas_a)) {
        rc->fault = 1;
        apply_pwm(rc);
        return;
    }

    /* 3. Apply field weakening to the external setpoint */
    float fw_ref = rotor_ctrl_fw_ref(rc, rc->if_ref_a);

    /* 4. Run PI controller → duty cycle [0.0, 1.0] */
    rc->duty = rotor_pi_update(&rc->pi, fw_ref, rc->if_meas_a);

    /* 5. Output to buck-boost switches */
    apply_pwm(rc);
}

void rotor_ctrl_enable(rotor_ctrl_t *rc)
{
    if (rc->fault) return;  /* Must clear fault before enabling */
    rotor_pi_reset(&rc->pi);
    rc->enabled = 1;
}

void rotor_ctrl_disable(rotor_ctrl_t *rc)
{
    rc->enabled = 0;
    rc->duty    = 0.0f;
    apply_pwm(rc);
}
