#ifndef STATOR_FOC_H
#define STATOR_FOC_H

/* ============================================================
 * stator/foc.h — Field-Oriented Control coordinator
 *
 * This is the top-level stator control module. It owns the
 * complete FOC signal chain and the outer speed PI loop.
 *
 * ---- Control loop structure ------------------------------
 *
 *  Outer loop (speed):           1 kHz (every 10 inner ticks)
 *  Inner loop (current/FOC):    10 kHz (every tick)
 *
 *  OUTER SPEED LOOP:
 *    speed_ref (RPM)
 *         |
 *    [ Speed PI ] --> Iq_ref (A)   (torque-producing current demand)
 *         |
 *    Id_ref = 0 (base speed) or negative (field weakening, set
 *              externally by MATLAB or the rotor FW logic)
 *
 *  INNER CURRENT LOOP (runs every tick):
 *
 *    ADC read: Ia, Ib  → Ic = -Ia-Ib
 *         |
 *    [Clarke]  → Iα, Iβ
 *         |
 *    [Park(θ)] → Id, Iq           θ from resolver
 *         |
 *    [Id PI]   → Vd
 *    [Iq PI]   → Vq
 *         |
 *    [Inv Park(θ)] → Vα, Vβ
 *         |
 *    [SVPWM]   → UH/UL/VH/VL/WH/WL PWM counts → gate driver pins
 *
 * ============================================================ */

#include <stdint.h>
#include "current_ctrl.h"
#include "modulator.h"
#include "protection.h"
#include "../hal/adc.h"
#include "../hal/encoder.h"
#include "../control/transforms.h"
#include "../control/pid.h"
#include "../config.h"

/* ---- Speed loop decimation ------------------------------- */
/* Run outer speed loop every N inner ticks                   */
#define FOC_SPEED_LOOP_DIVIDER   10     /* 10 kHz / 10 = 1 kHz speed loop */

typedef struct {
    /* Sub-modules */
    current_ctrl_t  cc;         /* d/q current PI controllers           */
    resolver_t      resolver;   /* Resolver position and speed          */
    pid_t           speed_pi;   /* Outer speed loop PI                  */
    adc_measurements_t adc;     /* Latest ADC measurement snapshot      */
    svpwm_duties_t  duties;     /* Latest PWM duty cycles               */

    /* Setpoints (written by MATLAB or CAN supervisor) */
    float   speed_ref_rpm;      /* Speed reference (RPM)                */
    float   iq_ref_ext_a;       /* External Iq override (0 = use speed loop) */
    float   id_ref_a;           /* d-axis ref: 0 normal, <0 field weaken*/
    uint8_t use_speed_loop;     /* 1 = speed loop active, 0 = direct Iq */

    /* Intermediate signals (exposed for MATLAB telemetry)   */
    float   id_a;               /* Measured d-axis current (A)          */
    float   iq_a;               /* Measured q-axis current (A)          */
    float   theta_elec_rad;     /* Electrical angle from resolver (rad) */
    float   speed_rpm;          /* Measured speed (RPM)                 */
    float   vbus_v;             /* DC bus voltage (V)                   */

    /* State */
    uint8_t  enabled;           /* 1 = FOC running, 0 = outputs off     */
    uint32_t fault_flags;       /* Current fault bitmask                */
    uint32_t tick_count;        /* Running tick counter                  */
} foc_t;

/* ---- Function prototypes --------------------------------- */

/* Initialise all sub-modules */
void foc_init(foc_t *f);

/* Enable / disable — resets integrators before enabling     */
void foc_enable(foc_t *f);
void foc_disable(foc_t *f);

/* Set speed reference (RPM) — activates speed loop         */
void foc_set_speed_ref(foc_t *f, float speed_rpm);

/* Set torque reference directly as Iq (A) — bypasses speed
   loop. Use for torque-control mode from MATLAB.            */
void foc_set_torque_ref(foc_t *f, float iq_ref_a);

/* Set d-axis reference (A) — normally 0, negative for FW   */
void foc_set_id_ref(foc_t *f, float id_ref_a);

/* Update DC bus voltage reading (call before foc_update)    */
void foc_set_vbus(foc_t *f, float vbus_v);

/* Update speed PI gains at runtime (MATLAB tuning)         */
void foc_set_speed_gains(foc_t *f, float kp, float ki);

/*
 * Main FOC tick — call at CONTROL_LOOP_FREQ_HZ (10 kHz).
 * Internally manages speed loop decimation.
 * Writes PWM outputs directly to gate driver pins.
 */
void foc_update(foc_t *f);

/* Clear latched faults (only when safe) */
void foc_clear_faults(foc_t *f);

#endif /* STATOR_FOC_H */
