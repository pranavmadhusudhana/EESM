#include "encoder.h"
#include "spi.h"
#include "gpio.h"
#include <string.h>

/* ============================================================
 * hal/encoder.c — SPI resolver / RDC interface (AD2S1210)
 *
 * SPI framing: assert CS, transfer 2 bytes MSB-first to
 * receive the 16-bit absolute position word, deassert CS.
 * CS pin is GPIO_PIN_CS_RESOLVER (A2/D16/PD1).
 *
 * Speed is estimated by differentiating angular position over
 * a sliding window of RESOLVER_SPEED_WINDOW samples.
 * ============================================================ */

/* ---- Internal helpers ------------------------------------ */

/* Compute the signed angular delta between two 16-bit counts,
 * correctly handling wraparound (e.g. 65535 → 0 = +1 count). */
static int32_t angle_delta(uint16_t new_counts, uint16_t old_counts)
{
    int32_t delta = (int32_t)new_counts - (int32_t)old_counts;
    /* Wrap into [-32768, +32767] */
    if (delta >  32767) delta -= 65536;
    if (delta < -32768) delta += 65536;
    return delta;
}

/* ---- Public API ------------------------------------------ */

void resolver_init(resolver_t *r)
{
    memset(r, 0, sizeof(*r));
    /* CS pin configured by gpio_init_cs_pins() in main() — idle HIGH */
}

uint16_t resolver_spi_read(void)
{
    const gpio_pin_t *cs = gpio_pin(GPIO_PIN_CS_RESOLVER);
    gpio_low(cs);
    uint16_t result = spi_transfer16(0x00, 0x00);  /* Clock out 16 bits */
    gpio_high(cs);
    return result;
}

void resolver_update(resolver_t *r)
{
    /* 1. Read raw position from RDC */
    uint16_t counts = resolver_spi_read();

    /* 2. Mechanical angle [0, 2π) */
    r->theta_mech_rad = ((float)counts / (float)RESOLVER_COUNTS_PER_REV)
                        * TWO_PI_F;

    /* 3. Electrical angle: scale by pole pairs and wrap to [0, 2π) */
    r->theta_elec_rad = resolver_wrap_angle(
        r->theta_mech_rad * (float)POLE_PAIRS);

    /* 4. Speed estimation via windowed differentiation
     *
     *    delta_counts = signed change in position this tick
     *    Convert to rad/s: delta_rad = delta_counts * 2π / CPR
     *    Multiply by loop rate to get rad/s
     *    Average over RESOLVER_SPEED_WINDOW ticks for smoothing
     */
    int32_t delta_counts = angle_delta(counts, r->prev_counts);
    float   delta_rad    = ((float)delta_counts / (float)RESOLVER_COUNTS_PER_REV)
                           * TWO_PI_F;

    /* Store in ring buffer */
    r->delta_buf[r->delta_idx] = delta_rad;
    r->delta_idx = (r->delta_idx + 1) % RESOLVER_SPEED_WINDOW;

    /* Average window */
    float sum = 0.0f;
    for (int i = 0; i < RESOLVER_SPEED_WINDOW; i++)
        sum += r->delta_buf[i];
    float avg_delta_rad = sum / (float)RESOLVER_SPEED_WINDOW;

    /* Scale by loop rate to get mechanical rad/s */
    r->speed_rad_s = avg_delta_rad * (float)CONTROL_LOOP_FREQ_HZ;
    r->speed_rpm   = r->speed_rad_s * (60.0f / TWO_PI_F);

    r->prev_counts = counts;
}

float resolver_wrap_angle(float angle_rad)
{
    /* Wrap to [0, 2π) using subtraction loop — avoids fmodf  */
    while (angle_rad >= TWO_PI_F) angle_rad -= TWO_PI_F;
    while (angle_rad <  0.0f)    angle_rad += TWO_PI_F;
    return angle_rad;
}
