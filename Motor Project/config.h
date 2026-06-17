#ifndef CONFIG_H
#define CONFIG_H

/* ============================================================
 * config.h — System-wide constants for EESM motor controller
 * ============================================================ */

/* --- Timing & Scheduling ----------------------------------- */
#define PWM_FREQUENCY_HZ        10000       /* Stator inverter switching freq (Hz) */
#define CONTROL_LOOP_FREQ_HZ    10000       /* Stator current loop rate = PWM freq  */
#define ROTOR_LOOP_FREQ_HZ       1000       /* Rotor DC current loop rate (Hz)      */
#define DEADTIME_NS               500       /* Gate driver deadtime (nanoseconds)   */

/* --- DC Bus ------------------------------------------------ */
#define DC_BUS_VOLTAGE_V        325.0f      /* Nominal DC link voltage (V) — rectified 230V (230×√2) */
#define DC_BUS_OVERVOLT_V       380.0f      /* OV protection threshold (V)          */
#define DC_BUS_UNDERVOLT_V      250.0f      /* UV protection threshold (V)          */

/* --- Stator Ratings --------------------------------------- */
/* Source: Marathon 5HP 184T 3-phase, 230/460V, NEMA B      */
#define STATOR_RATED_CURRENT_A   12.6f      /* Rated phase current RMS @ 230V (A)   */
#define STATOR_PEAK_CURRENT_A    19.0f      /* Peak current limit — 1.5× rated (A)  */
#define STATOR_RESISTANCE_OHM     0.8f      /* Stator winding resistance (Ω) — MEASURE TO CONFIRM */
#define STATOR_INDUCTANCE_D_H   0.008f      /* d-axis inductance (H)  — MEASURE TO CONFIRM        */
#define STATOR_INDUCTANCE_Q_H   0.008f      /* q-axis inductance (H)  — MEASURE TO CONFIRM        */
#define RATED_SPEED_RPM          1755       /* Nameplate speed (RPM)                */
#define RATED_POWER_W          3728.0f      /* Rated power — 5 HP × 746 (W)         */
#define RATED_TORQUE_NM          20.3f      /* Rated torque — P/ω (Nm)              */
#define POLE_PAIRS                  2       /* Number of pole pairs (4-pole motor)  */

/* --- Rotor Ratings ---------------------------------------- */
#define ROTOR_RATED_CURRENT_A    5.0f       /* Rated rotor field current (A)        */
#define ROTOR_PEAK_CURRENT_A     7.0f       /* Peak rotor current limit (A)         */
#define ROTOR_RESISTANCE_OHM     8.0f       /* Rotor winding resistance (Ω)         */
#define ROTOR_INDUCTANCE_H       0.25f      /* Rotor winding inductance (H)         */
#define ROTOR_SUPPLY_VOLTAGE_V   48.0f      /* Rotor exciter supply voltage (V)     */

/* --- ADC Scaling ------------------------------------------ */
#define ADC_RESOLUTION_BITS       12        /* ADC bit depth                        */
#define ADC_VREF_V               3.3f       /* ADC reference voltage (V)            */
#define CURRENT_SENSE_GAIN      0.066f      /* Current sensor V/A (e.g. ACS712)    */
#define VOLTAGE_SENSE_DIVIDER   0.00825f    /* Resistor divider ratio for bus sense */

/* --- Encoder ---------------------------------------------- */
#define ENCODER_PPR              2048       /* Encoder pulses per revolution        */
#define ENCODER_CPR (ENCODER_PPR * 4)       /* Counts per rev (quadrature x4)       */

/* --- Control Loop Defaults -------------------------------- */
/* PI gains derived from bandwidth method: ωc = 2π×1kHz, τ = 1ms          */
/* Kp = Ld/τ = 0.008/0.001 = 8.0  |  Ki = Rs/τ = 0.8/0.001 = 800         */
/* Retune after measuring actual Rs, Ld, Lq on the physical motor           */
#define KP_ID_DEFAULT            8.0f       /* d-axis current PI: proportional gain */
#define KI_ID_DEFAULT          800.0f       /* d-axis current PI: integral gain     */
#define KP_IQ_DEFAULT            8.0f       /* q-axis current PI: proportional gain */
#define KI_IQ_DEFAULT          800.0f       /* q-axis current PI: integral gain     */
#define KP_ROTOR_DEFAULT         1.5f       /* Rotor current PI: proportional gain  */
#define KI_ROTOR_DEFAULT        50.0f       /* Rotor current PI: integral gain      */

/* --- Comms ------------------------------------------------ */
#define MATLAB_TCP_PORT         5005        /* TCP port for MATLAB interface        */
#define TELEMETRY_RATE_HZ        500        /* Telemetry packet send rate to MATLAB */
#define UART_BAUD_RATE         115200       /* Debug UART baud rate                 */
#define CAN_BITRATE            500000       /* CAN bus bitrate (500 kbps)           */

/* --- Misc ------------------------------------------------- */
#define PI_F                    3.14159265f
#define TWO_PI_F                6.28318530f
#define SQRT3_F                 1.73205080f
#define SQRT3_OVER_2_F          0.86602540f

#endif /* CONFIG_H */
