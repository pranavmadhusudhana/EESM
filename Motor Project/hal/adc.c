#include "adc.h"

/* ============================================================
 * hal/adc.c — SPI ADC reads for phase currents and voltages
 *
 * SPI framing assumes a generic 12-bit ADC with the following
 * transaction format (e.g. ADS7042, MCP3201 or similar):
 *   - Assert CS low
 *   - Send 1 start byte (0x01 = start bit)
 *   - Send channel select byte (0x80 = single-ended ch0)
 *   - Read 2 bytes: [0x00 padding, result]
 *   - Deassert CS high
 * Adjust spi_transfer_frame() if your ADC uses a different
 * protocol (e.g. ADS8688 uses 32-bit frames).
 *
 * HAL stubs below are declared __attribute__((weak)) so you
 * can override them in a platform-specific file without
 * editing this file.
 * ============================================================ */

/* ---- HAL stubs ------------------------------------------- */

__attribute__((weak))
void hal_spi_init(uint32_t clock_hz, uint8_t mode)
{
    /* Arduino:  SPI.begin(); SPI.beginTransaction(...);       */
    /* RPi:      open("/dev/spidev0.0"), ioctl SPI_IOC_WR_*   */
    (void)clock_hz; (void)mode;
}

__attribute__((weak))
void hal_pin_output(uint8_t pin)
{
    /* Arduino:  pinMode(pin, OUTPUT);                         */
    (void)pin;
}

__attribute__((weak))
void hal_pin_write(uint8_t pin, uint8_t val)
{
    /* Arduino:  digitalWrite(pin, val);                       */
    (void)pin; (void)val;
}

__attribute__((weak))
uint8_t hal_spi_transfer(uint8_t tx)
{
    /* Arduino:  return SPI.transfer(tx);                      */
    /* RPi:      ioctl SPI_IOC_MESSAGE(1) with tx/rx buffer    */
    (void)tx;
    return 0;
}

/* ---- Internal: one SPI frame ----------------------------- */
/*
 * Generic 12-bit ADC read sequence:
 *   Byte 0 tx: 0x01  (start bit)
 *   Byte 1 tx: 0x80  (single-ended, channel 0)
 *   Byte 2 tx: 0x00  (padding to clock out result)
 *   Result = ((byte1_rx & 0x0F) << 8) | byte2_rx
 */
static uint16_t spi_transfer_frame(uint8_t cs_pin)
{
    uint8_t b1, b2;

    hal_pin_write(cs_pin, 0);           /* Assert CS (active low)           */

    hal_spi_transfer(0x01);             /* Start bit                        */
    b1 = hal_spi_transfer(0x80);        /* Single-ended ch0, get high nibble*/
    b2 = hal_spi_transfer(0x00);        /* Clock out low byte               */

    hal_pin_write(cs_pin, 1);           /* Deassert CS                      */

    return (uint16_t)(((b1 & 0x0F) << 8) | b2);
}

/* ---- Public API ------------------------------------------ */

void adc_init(void)
{
    /* Configure SPI bus at 1 MHz, SPI mode 0 */
    hal_spi_init(1000000, 0);

    /* All chip-selects as outputs, default high (deasserted) */
    uint8_t cs_pins[] = {
        PIN_CS_IA, PIN_CS_IB, PIN_CS_IC,
        PIN_CS_VA, PIN_CS_VB, PIN_CS_VC
    };
    for (int i = 0; i < 6; i++) {
        hal_pin_output(cs_pins[i]);
        hal_pin_write(cs_pins[i], 1);
    }
}

uint16_t adc_spi_read(uint8_t cs_pin)
{
    return spi_transfer_frame(cs_pin);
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
    /* Phase currents */
    m->ia_a = adc_counts_to_current(adc_spi_read(PIN_CS_IA));
    m->ib_a = adc_counts_to_current(adc_spi_read(PIN_CS_IB));
    /* Reconstruct Ic from Kirchhoff: Ia + Ib + Ic = 0       */
    m->ic_a = -m->ia_a - m->ib_a;

    /* Back-EMF voltages */
    m->va_v = adc_counts_to_voltage(adc_spi_read(PIN_CS_VA));
    m->vb_v = adc_counts_to_voltage(adc_spi_read(PIN_CS_VB));
    m->vc_v = adc_counts_to_voltage(adc_spi_read(PIN_CS_VC));
}
