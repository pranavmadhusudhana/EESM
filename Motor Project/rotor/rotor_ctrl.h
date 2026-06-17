#ifndef ROTOR_CTRL_H
#define ROTOR_CTRL_H

/* ============================================================
 * rotor_ctrl.h — Buck-boost rotor exciter control
 *
 * Topology: non-inverting 4-switch buck-boost
 *
 *   Vin ──[Q_BUCK]──┬──[L]──┬── Vout (rotor winding)
 *                   │       │
 *               [Q_BOOST]  [C]
 *                   │       │
 *                  GND     GND
 *
 * Buck  mode (Vout < Vin): Q_BUCK switches, Q_BOOST = LOW
 * Boost mode (Vout > Vin): Q_BUCK = HIGH,  Q_BOOST switches
 *
 * PWM pin assignments (reassign in rotor_ctrl.c when hardware
 * is confirmed — currently mapped to Arduino digital pins):
 *   PIN_BUCK_PWM   = 1   (Q_BUCK gate drive)
 *   PIN_BOOST_PWM  = 2   (Q_BOOST gate drive)
 *   PIN_ROTOR_CS   = 3   (current sense ADC input, analogue)
 *
 * ============================================================ */

#include <stdint.h>
#include "../config.h"
#include "rotor_pi.h"

/* ---- Pin assignments (Arduino Nano Every) ----------------- */
#define PIN_BUCK_PWM        3       /* PA3 — TCB1 WO — Q_BUCK gate drive    */
#define PIN_BOOST_PWM       6       /* PF4 — TCB0 WO — Q_BOOST gate drive   */
#define PIN_ROTOR_CS        17      /* PD0 / A3 — Rotor current sense CS    */

/* ---- Buck-boost PWM resolution ---------------------------- */
#define ROTOR_PWM_FREQ_HZ   20000   /* Switching frequency for SMPS (Hz)    */
#define ROTOR_PWM_COUNTS    255     /* Timer counts = 8-bit resolution       */

/* ---- Mode thresholds -------------------------------------- */
/* Duty below BUCK_BOOST_BOUNDARY stays in buck, above transitions to boost */
#define BUCK_BOOST_BOUNDARY 0.95f   /* Duty cycle crossover point [0–1]     */

/* ---- Field weakening -------------------------------------- */
/* Above base speed, If_ref is scaled down to keep back-EMF   */
/* within inverter voltage limit: If_ref = If_rated × (ω_base/ω) */
#define ROTOR_BASE_SPEED_RPM    1755.0f   /* Speed at which FW begins (RPM) */
#define ROTOR_MIN_FIELD_RATIO   0.2f      /* Minimum If as fraction of rated */

/* ---- Converter operating mode ----------------------------- */
typedef enum {
    ROTOR_MODE_DISABLED = 0,
    ROTOR_MODE_BUCK,
    ROTOR_MODE_BOOST,
} rotor_conv_mode_t;

/* ---- Main rotor controller state -------------------------- */
typedef struct {
    rotor_pi_t          pi;             /* Current PI controller            */
    rotor_conv_mode_t   conv_mode;      /* Buck or boost                    */
    float               if_ref_a;       /* Field current setpoint (A)       */
    float               if_meas_a;      /* Measured field current (A)       */
    float               duty;           /* PI output duty cycle [0–1]       */
    float               speed_rpm;      /* Mechanical speed input (RPM)     */
    uint8_t             enabled;        /* 1 = running, 0 = outputs off     */
    uint8_t             fault;          /* 1 = latched fault                */
} rotor_ctrl_t;

/* ---- Function prototypes ---------------------------------- */

/* Initialise state and PI, set PWM pins as outputs */
void rotor_ctrl_init(rotor_ctrl_t *rc);

/* Set field current reference directly (A) */
void rotor_ctrl_set_ref(rotor_ctrl_t *rc, float if_ref_a);

/* Update speed for field weakening calculation */
void rotor_ctrl_set_speed(rotor_ctrl_t *rc, float speed_rpm);

/* Run one control tick — call at ROTOR_LOOP_FREQ_HZ          */
/* Reads current sense, runs PI, writes PWM outputs           */
void rotor_ctrl_update(rotor_ctrl_t *rc);

/* Enable / disable converter (zeros PWM outputs when off)    */
void rotor_ctrl_enable(rotor_ctrl_t *rc);
void rotor_ctrl_disable(rotor_ctrl_t *rc);

/* Compute field-weakened current reference */
float rotor_ctrl_fw_ref(const rotor_ctrl_t *rc, float if_rated_a);

#endif /* ROTOR_CTRL_H */
