#ifndef HAL_PWM_H
#define HAL_PWM_H

/* ============================================================
 * hal/pwm.h — PWM peripheral configuration for Nano Every
 *             (ATmega4809 @ 20 MHz)
 *
 * ---- Stator gate drive PWM (TCA0, single-slope) ----------
 *   One PWM signal per phase. The gate driver IC (e.g.
 *   DRV8302 or IR2110 family) generates the complementary
 *   HS/LS pair with hardware deadtime — safer and more
 *   precise than software-inserted deadtime.
 *
 *   D9  = PB0 = TCA0 WO0  → Phase U gate drive
 *   D10 = PB1 = TCA0 WO1  → Phase V gate drive
 *   D5  = PB2 = TCA0 WO2  → Phase W gate drive
 *
 *   Frequency: 10 kHz
 *     PER = F_CPU / PWM_FREQ - 1 = 20000000 / 10000 - 1 = 1999
 *   Resolution: 11-bit effective (counts 0–1999)
 *   The TCA0 overflow ISR is used as the 10 kHz FOC tick.
 *
 * ---- Rotor buck-boost PWM (TCB0, TCB1, 8-bit PWM mode) ---
 *   D3  = PA3 = TCB1 WO   → Rotor Buck  switch (Q_BUCK)
 *   D6  = PF4 = TCB0 WO   → Rotor Boost switch (Q_BOOST)
 *               (TCB0 routed to PF4 via PORTMUX.TCBROUTEA)
 *
 *   Frequency: 20 kHz (period count = F_CPU / 20000 = 1000)
 *   Resolution: 8-bit duty (0–255 mapped to 0–period counts)
 * ============================================================ */

#include <avr/io.h>
#include <stdint.h>

/* ---- TCA0 PWM counts for 10 kHz at 20 MHz ---------------- */
#define TCA0_PERIOD     1999U       /* PER register value       */
#define TCA0_PWM_MAX    1999U       /* Maximum compare value    */

/* ---- TCB period for 20 kHz at 20 MHz --------------------- */
#define TCB_PERIOD      999U        /* CCMPL register value     */
#define TCB_DUTY_MAX    255U        /* 8-bit duty scale         */

/* ---- Initialisation -------------------------------------- */

/* Configure TCA0 for 3-channel 10 kHz PWM on D9, D10, D5.
   Enables the TCA0 overflow interrupt (used as FOC ISR).     */
void pwm_tca0_init(void);

/* Configure TCB1 for 20 kHz PWM on D3 (rotor buck)          */
void pwm_tcb1_init(void);

/* Configure TCB0 for 20 kHz PWM on D6 (rotor boost),
   routed via PORTMUX.TCBROUTEA to PF4.                       */
void pwm_tcb0_init(void);

/* ---- Stator gate drive write ----------------------------- */
/*
 * Set duty cycles for all three phases simultaneously.
 * counts range: [0, TCA0_PWM_MAX]
 * Called from within the TCA0 ISR (10 kHz).
 */
void pwm_stator_write(uint16_t u_counts,
                      uint16_t v_counts,
                      uint16_t w_counts);

/* Zero all stator PWM outputs (safe state) */
void pwm_stator_disable(void);

/* ---- Rotor PWM write ------------------------------------- */
/*
 * Set rotor buck and boost duty cycles independently.
 * duty range: [0, TCB_DUTY_MAX] = [0, 255]
 */
void pwm_rotor_write(uint8_t buck_duty, uint8_t boost_duty);

/* Zero both rotor PWM outputs */
void pwm_rotor_disable(void);

#endif /* HAL_PWM_H */
