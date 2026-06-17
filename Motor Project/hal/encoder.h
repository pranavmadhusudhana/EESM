#ifndef HAL_ENCODER_H
#define HAL_ENCODER_H

/* ============================================================
 * hal/encoder.h — SPI resolver interface
 *
 * The resolver is read via a Resolver-to-Digital Converter
 * (RDC) such as the AD2S1210 or iC-MU, which presents a
 * 16-bit absolute position word over SPI.
 *
 * ---- Resolver SPI chip-select -----------------------------
 *   PIN_CS_RESOLVER = 13   (shares SCK/MISO/MOSI on pins 4-6)
 *
 * ---- Output quantities ------------------------------------
 *   theta_elec_rad   Electrical angle [0, 2π)
 *   theta_mech_rad   Mechanical angle [0, 2π)
 *   speed_rpm        Mechanical speed (RPM), derived from dθ/dt
 *   speed_rad_s      Mechanical speed (rad/s)
 * ============================================================ */

#include <stdint.h>
#include "../config.h"

/* ---- Resolver chip-select pin ---------------------------- */
#define PIN_CS_RESOLVER     16      /* PD1 / A2 — Resolver RDC CS       */

/* ---- RDC resolution -------------------------------------- */
/* AD2S1210 outputs a 16-bit position word: 0x0000–0xFFFF    */
/* maps to 0–360 mechanical degrees.                         */
#define RESOLVER_COUNTS_PER_REV   65536U    /* 2^16            */

/* ---- Speed estimation ------------------------------------ */
/* Derivative window: number of ticks over which dθ/dt is    */
/* averaged to reduce noise.                                  */
#define RESOLVER_SPEED_WINDOW     8

typedef struct {
    float    theta_mech_rad;    /* Mechanical angle [0, 2π)         */
    float    theta_elec_rad;    /* Electrical angle [0, 2π)         */
    float    speed_rpm;         /* Mechanical speed (RPM)           */
    float    speed_rad_s;       /* Mechanical speed (rad/s)         */

    /* Internal state for speed estimation */
    uint16_t prev_counts;
    float    delta_buf[RESOLVER_SPEED_WINDOW]; /* Ring buffer       */
    uint8_t  delta_idx;
} resolver_t;

/* ---- Function prototypes --------------------------------- */

/* Initialise resolver struct and CS pin */
void resolver_init(resolver_t *r);

/* Read raw 16-bit position from RDC over SPI */
uint16_t resolver_spi_read(void);

/* Update resolver state: position, electrical angle, speed.
   Call once per CONTROL_LOOP_FREQ_HZ tick.                  */
void resolver_update(resolver_t *r);

/* Wrap an angle in radians to [0, 2π) */
float resolver_wrap_angle(float angle_rad);

#endif /* HAL_ENCODER_H */
