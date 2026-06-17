#include "spi.h"

/* ============================================================
 * hal/spi.c — ATmega4809 SPI0 implementation
 *
 * Register reference (ATmega4809 datasheet, section 23):
 *   SPI0.CTRLA  — master enable, clock divider, bit order
 *   SPI0.CTRLB  — SPI mode (CPOL/CPHA), buffer mode, SS disable
 *   SPI0.DATA   — transmit/receive data register
 *   SPI0.INTFLAGS — IF bit set when transfer complete
 * ============================================================ */

void spi_init(void)
{
    /* Configure SPI pins:
     *   MOSI (PE0) and SCK (PE2) → output
     *   MISO (PE1)               → input (default, no action needed)  */
    PORTE.DIR |= PIN0_bm | PIN2_bm;    /* MOSI, SCK outputs */
    PORTE.DIR &= ~PIN1_bm;             /* MISO input        */

    /* SPI0 control:
     *   SPI_MASTER_bm   — master mode
     *   SPI_PRESC_DIV4  — clock = F_CPU / 4 = 5 MHz @ 20 MHz
     *   SPI_ENABLE_bm   — enable the peripheral                      */
    SPI0.CTRLA = SPI_MASTER_bm
               | SPI_PRESC_DIV4_gc
               | SPI_ENABLE_bm;

    /* SPI mode 0: CPOL=0 (idle low), CPHA=0 (sample on rising edge)
     * SPI_SSD_bm disables the hardware SS pin so we can manage CS
     * manually via gpio.h — required when CS and SS are separate.    */
    SPI0.CTRLB = SPI_MODE_0_gc
               | SPI_SSD_bm;
}

uint8_t spi_transfer(uint8_t tx)
{
    SPI0.DATA = tx;
    /* Poll IF flag — set when shift register has finished.
     * At 5 MHz, one byte takes 1.6 µs — acceptable in an ISR
     * for a 10 kHz (100 µs period) control loop.                     */
    while (!(SPI0.INTFLAGS & SPI_IF_bm));
    return SPI0.DATA;
}

uint16_t spi_transfer16(uint8_t tx0, uint8_t tx1)
{
    uint8_t msb = spi_transfer(tx0);
    uint8_t lsb = spi_transfer(tx1);
    return (uint16_t)((msb << 8) | lsb);
}
