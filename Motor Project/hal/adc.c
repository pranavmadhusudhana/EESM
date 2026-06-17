#include "adc.h"
#include "spi.h"
#include "gpio.h"

/* ============================================================
 * hal/adc.c — SPI ADC reads for phase currents and back-EMF
 *
 * Uses hardware SPI0 via hal/spi.h and chip-select pins via
 * hal/gpio.h. CS pin IDs map to gpio_pin_id_t enum:
 *   GPIO_PIN_CS_IA → Phase A current
 *   GPIO_PIN_CS_IB → Phase B current
 *   GPIO_PIN_CS_IC → Phase C current
 *   GPIO_PIN_CS_VA → Phase A back-EMF
 *   GPIO_PIN_CS_VB → Phase B back-EMF
 *   GPIO_PIN_CS_VC → Phase C back-EMF
 *
 * SPI frame: generic 12-bit ADC (MCP3201 / ADS7042 style)
 *   TX: 0x01, 0x80, 0x00
 *   RX: [ignored], [high nibble], [low byte]
 * ============================================================ */

/* ---- Internal: one SPI frame on a gpio CS pin ------------ */
static uint16_t spi_read_12bit(gpio_pin_id_t cs_id)
{
    const gpio_pin_t *cs = gpio_pin(cs_id);
    gpio_low(cs);                           /* Assert CS            */
    spi_transfer(0x01);                     /* Start bit            */
    uint8_t b1 = spi_transfer(0x80);        /* Ch0, read high nibble*/
    uint8_t b2 = spi_transfer(0x00);        /* Clock out low byte   */
    gpio_high(cs);                          /* Deassert CS          */
    return (uint16_t)(((b1 & 0x0F) << 8) | b2);
}

/* ---- Public API ------------------------------------------ */

void adc_init(void)
{
    /* SPI0 and CS pins are initialised in main() via
     * spi_init() and gpio_init_cs_pins(). Nothing to do here. */
}

uint16_t adc_spi_read(uint8_t cs_pin)
{
    /* Legacy interface — maps Arduino pin number to gpio_pin_id_t.
     * Prefer calling adc_read_all() directly.                    */
    gpio_pin_id_t id;
    switch (cs_pin) {
        case PIN_CS_IA: id = GPIO_PIN_CS_IA; break;
        case PIN_CS_IB: id = GPIO_PIN_CS_IB; break;
        case PIN_CS_IC: id = GPIO_PIN_CS_IC; break;
        case PIN_CS_VA: id = GPIO_PIN_CS_VA; break;
        case PIN_CS_VB: id = GPIO_PIN_CS_VB; break;
        case PIN_CS_VC: id = GPIO_PIN_CS_VC; break;
        default:        return 0;
    }
    return spi_read_12bit(id);
}

float adc_counts_to_current(uint16_t counts)
{
    /* Convert counts → voltage → current
     *   V = counts / (2^BITS - 1) * Vref
     *   I = (V - Vref/2) / gain     ← bipolar: zero current = Vref/2
     */
    float v = ((float)counts / (float)((1 << ADC_RESOLUTION_BITS) - 1))
              * ADC_VREF_V;
    return (v - ADC_VREF_V * 0.5f) / CURRENT_SENSE_GAIN;
}

float adc_counts_to_voltage(uint16_t counts)
{
    /* Convert counts → voltage → bus-scaled voltage
     *   Vadc = counts / (2^BITS - 1) * Vref
     *   Vphase = Vadc / VOLTAGE_SENSE_DIVIDER
     */
    float vadc = ((float)counts / (float)((1 << ADC_RESOLUTION_BITS) - 1))
                 * ADC_VREF_V;
    return vadc / VOLTAGE_SENSE_DIVIDER;
}

void adc_read_all(adc_measurements_t *m)
{
    /* Phase currents — read A and B, reconstruct C via Kirchhoff */
    m->ia_a = adc_counts_to_current(spi_read_12bit(GPIO_PIN_CS_IA));
    m->ib_a = adc_counts_to_current(spi_read_12bit(GPIO_PIN_CS_IB));
    m->ic_a = -m->ia_a - m->ib_a;      /* Ia + Ib + Ic = 0      */

    /* Back-EMF voltages */
    m->va_v = adc_counts_to_voltage(spi_read_12bit(GPIO_PIN_CS_VA));
    m->vb_v = adc_counts_to_voltage(spi_read_12bit(GPIO_PIN_CS_VB));
    m->vc_v = adc_counts_to_voltage(spi_read_12bit(GPIO_PIN_CS_VC));
}
