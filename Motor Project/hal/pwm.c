#include "pwm.h"

/* ============================================================
 * hal/pwm.c — ATmega4809 TCA0 / TCB0 / TCB1 PWM setup
 *
 * Register reference (ATmega4809 datasheet):
 *   TCA0.SINGLE.CTRLA   — clock source + enable
 *   TCA0.SINGLE.CTRLB   — waveform mode + WO output enables
 *   TCA0.SINGLE.PER     — period (TOP value)
 *   TCA0.SINGLE.CMP0/1/2 — compare values (duty cycle)
 *   TCA0.SINGLE.INTCTRL — interrupt enable (OVF)
 *   TCA0.SINGLE.INTFLAGS — interrupt flags
 *
 *   TCBn.CTRLA          — clock source + enable
 *   TCBn.CTRLB          — mode select + WO output enable
 *   TCBn.CCMPL          — low byte = period (8-bit PWM mode)
 *   TCBn.CCMPH          — high byte = compare (duty cycle)
 * ============================================================ */

/* ============================================================
 * TCA0 — stator gate drive, 10 kHz, 3 channels
 * ============================================================ */
void pwm_tca0_init(void)
{
    /* Configure WO0 (PB0=D9), WO1 (PB1=D10), WO2 (PB2=D5) as outputs */
    PORTB.DIR |= PIN0_bm | PIN1_bm | PIN2_bm;

    /* Single-slope PWM, enable compare outputs WO0, WO1, WO2 */
    TCA0.SINGLE.CTRLB = TCA_SINGLE_WGMODE_SINGLESLOPE_gc
                      | TCA_SINGLE_CMP0EN_bm
                      | TCA_SINGLE_CMP1EN_bm
                      | TCA_SINGLE_CMP2EN_bm;

    /* Set period: F_CPU / 10000 - 1 = 1999 → 10 kHz */
    TCA0.SINGLE.PER = TCA0_PERIOD;

    /* Start all compare values at 0 (outputs low) */
    TCA0.SINGLE.CMP0 = 0;
    TCA0.SINGLE.CMP1 = 0;
    TCA0.SINGLE.CMP2 = 0;

    /* Enable overflow interrupt — fires at 10 kHz as FOC tick */
    TCA0.SINGLE.INTCTRL = TCA_SINGLE_OVF_bm;

    /* Start timer: no prescaler (DIV1), enable */
    TCA0.SINGLE.CTRLA = TCA_SINGLE_CLKSEL_DIV1_gc
                      | TCA_SINGLE_ENABLE_bm;
}

void pwm_stator_write(uint16_t u_counts, uint16_t v_counts, uint16_t w_counts)
{
    /* Clamp to period to prevent TCA0 glitch on CMP > PER */
    if (u_counts > TCA0_PWM_MAX) u_counts = TCA0_PWM_MAX;
    if (v_counts > TCA0_PWM_MAX) v_counts = TCA0_PWM_MAX;
    if (w_counts > TCA0_PWM_MAX) w_counts = TCA0_PWM_MAX;

    TCA0.SINGLE.CMP0BUF = u_counts;    /* Buffered write — updates at next
    TCA0.SINGLE.CMP1BUF = v_counts;       period boundary, preventing
    TCA0.SINGLE.CMP2BUF = w_counts;       partial-cycle glitches          */
}

void pwm_stator_disable(void)
{
    TCA0.SINGLE.CMP0BUF = 0;
    TCA0.SINGLE.CMP1BUF = 0;
    TCA0.SINGLE.CMP2BUF = 0;
}

/* ============================================================
 * TCB1 — rotor buck switch (Q_BUCK), 20 kHz, D3 = PA3
 * ============================================================ */
void pwm_tcb1_init(void)
{
    /* PA3 (D3) as output for TCB1 WO */
    PORTA.DIR |= PIN3_bm;

    /*
     * 8-bit PWM mode: CCMPL = period (0–999 at 20 kHz),
     *                 CCMPH = compare (duty).
     * In this mode: period = CCMPL, duty = CCMPH.
     * Actual period counts = F_CPU / 20000 = 1000,
     * so CCMPL = 999.
     * We scale the [0,255] duty input to [0,999] in the write fn.
     */
    TCB1.CTRLB = TCB_CNTMODE_PWM8_gc   /* 8-bit PWM mode    */
               | TCB_CCMPEN_bm;         /* Enable WO output  */

    TCB1.CCMPL = (uint8_t)(TCB_PERIOD & 0xFF);  /* Period low byte  */
    TCB1.CCMPH = 0;                              /* Duty = 0 (off)   */

    /* Clock from CLK_PER (20 MHz), no prescale, enable */
    TCB1.CTRLA = TCB_CLKSEL_CLKDIV1_gc
               | TCB_ENABLE_bm;
}

/* ============================================================
 * TCB0 — rotor boost switch (Q_BOOST), 20 kHz, D6 = PF4
 * ============================================================ */
void pwm_tcb0_init(void)
{
    /* Route TCB0 WO to alternate pin PF4 (D6) via PORTMUX.
     * Default TCB0 WO is PA2 (D2) — we reroute to free D2
     * for use as CS_IA.                                         */
    PORTMUX.TCBROUTEA |= PORTMUX_TCB0_bm;

    /* PF4 (D6) as output */
    PORTF.DIR |= PIN4_bm;

    TCB0.CTRLB = TCB_CNTMODE_PWM8_gc
               | TCB_CCMPEN_bm;

    TCB0.CCMPL = (uint8_t)(TCB_PERIOD & 0xFF);
    TCB0.CCMPH = 0;

    TCB0.CTRLA = TCB_CLKSEL_CLKDIV1_gc
               | TCB_ENABLE_bm;
}

/* ============================================================
 * Rotor PWM write helpers
 * ============================================================ */
void pwm_rotor_write(uint8_t buck_duty, uint8_t boost_duty)
{
    /*
     * Scale 8-bit duty [0,255] → period counts [0, TCB_PERIOD].
     * Integer multiply then shift avoids floating point.
     * (duty * 1000) >> 8 ≈ duty * (1000/256)
     */
    TCB1.CCMPH = (uint8_t)(((uint16_t)buck_duty  * TCB_PERIOD) >> 8);
    TCB0.CCMPH = (uint8_t)(((uint16_t)boost_duty * TCB_PERIOD) >> 8);
}

void pwm_rotor_disable(void)
{
    TCB1.CCMPH = 0;
    TCB0.CCMPH = 0;
}
