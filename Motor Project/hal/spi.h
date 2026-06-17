#ifndef HAL_SPI_H
#define HAL_SPI_H

/* ============================================================
 * hal/spi.h — SPI0 peripheral driver for ATmega4809
 *
 * Hardware SPI0 pins on the Nano Every (fixed by silicon):
 *   D11 = PE0 = MOSI
 *   D12 = PE1 = MISO
 *   D13 = PE2 = SCK
 *
 * All chip-select lines are managed separately via gpio.h.
 * The SPI bus is shared among all sensors:
 *   — Phase A/B/C current ADCs  (CS on D2, D4, D7)
 *   — Phase A/B/C back-EMF ADCs (CS on D8, A0, A1)
 *   — Resolver RDC              (CS on A2)
 *
 * SPI mode 0 (CPOL=0, CPHA=0) is used for all devices.
 * Clock: F_CPU / 4 = 5 MHz — within spec for most SPI ADCs
 *        and resolver ICs (AD2S1210 max SPI: 10 MHz).
 * ============================================================ */

#include <avr/io.h>
#include <stdint.h>

/* Initialise SPI0 as master, mode 0, F_CPU/4 (~5 MHz) */
void spi_init(void);

/*
 * Transfer one byte — simultaneously sends tx and returns rx.
 * Caller must assert/deassert the correct CS pin via gpio.h
 * around a sequence of spi_transfer() calls.
 */
uint8_t spi_transfer(uint8_t tx);

/*
 * Transfer two bytes and return the 16-bit result MSB-first.
 * Convenience wrapper for the resolver and 16-bit ADC reads.
 */
uint16_t spi_transfer16(uint8_t tx0, uint8_t tx1);

#endif /* HAL_SPI_H */
