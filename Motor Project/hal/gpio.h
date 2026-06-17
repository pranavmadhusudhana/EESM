#ifndef HAL_GPIO_H
#define HAL_GPIO_H

/* ============================================================
 * hal/gpio.h — GPIO abstraction for Arduino Nano Every
 *              (ATmega4809 @ 20 MHz)
 *
 * Provides pin direction and output write using direct
 * ATmega4809 PORT register access, which is ~50× faster than
 * Arduino's digitalWrite() — critical inside a 10 kHz ISR.
 *
 * ---- ATmega4809 PORT registers --------------------------
 *   PORTx.DIR    bit = 1 → output, 0 → input
 *   PORTx.OUT    write output level
 *   PORTx.OUTSET set bit (pin HIGH) without read-modify-write
 *   PORTx.OUTCLR clear bit (pin LOW) without read-modify-write
 *
 * ---- Nano Every pin → port/bit mapping used in this project
 *   D2  = PA2 (bm 0x04)   CS_IA
 *   D3  = PA3 (bm 0x08)   Rotor Buck PWM  (TCB1 WO)
 *   D4  = PC6 (bm 0x40)   CS_IB
 *   D5  = PB2 (bm 0x04)   Phase W gate drive (TCA0 WO2)
 *   D6  = PF4 (bm 0x10)   Rotor Boost PWM (TCB0 WO via PORTMUX)
 *   D7  = PA4 (bm 0x10)   CS_IC
 *   D8  = PE3 (bm 0x08)   CS_VA
 *   D9  = PB0 (bm 0x01)   Phase U gate drive (TCA0 WO0)
 *   D10 = PB1 (bm 0x02)   Phase V gate drive (TCA0 WO1)
 *   D11 = PE0 (bm 0x01)   SPI MOSI (driven by SPI0 peripheral)
 *   D12 = PE1 (bm 0x02)   SPI MISO (driven by SPI0 peripheral)
 *   D13 = PE2 (bm 0x04)   SPI SCK  (driven by SPI0 peripheral)
 *   A0/D14 = PD3 (bm 0x08) CS_VB
 *   A1/D15 = PD2 (bm 0x04) CS_VC
 *   A2/D16 = PD1 (bm 0x02) CS_RESOLVER
 *   A3/D17 = PD0 (bm 0x01) CS_ROTOR (rotor current sense)
 * ============================================================ */

#include <avr/io.h>
#include <stdint.h>

/* ---- Port/bit descriptors for each logical pin ----------- */
typedef struct {
    PORT_t  *port;      /* Pointer to the ATmega4809 PORT struct    */
    uint8_t  bm;        /* Bit mask within the port (e.g. 0x04)     */
} gpio_pin_t;

/* ---- Pin descriptors for every pin used in this project -- */
/* Access via gpio_pin(GPIO_PIN_xxx) defined below           */
typedef enum {
    GPIO_PIN_CS_IA = 0,     /* D2  — PA2 */
    GPIO_PIN_CS_IB,         /* D4  — PC6 */
    GPIO_PIN_CS_IC,         /* D7  — PA4 */
    GPIO_PIN_CS_VA,         /* D8  — PE3 */
    GPIO_PIN_CS_VB,         /* A0  — PD3 */
    GPIO_PIN_CS_VC,         /* A1  — PD2 */
    GPIO_PIN_CS_RESOLVER,   /* A2  — PD1 */
    GPIO_PIN_CS_ROTOR,      /* A3  — PD0 */
    GPIO_PIN_COUNT
} gpio_pin_id_t;

/* Retrieve port/bitmask descriptor for a logical pin ID */
const gpio_pin_t *gpio_pin(gpio_pin_id_t id);

/* ---- Inline fast GPIO operations ------------------------- */

static inline void gpio_set_output(const gpio_pin_t *p)
{
    p->port->DIR |= p->bm;
}

static inline void gpio_high(const gpio_pin_t *p)
{
    p->port->OUTSET = p->bm;    /* Atomic set — no RMW needed */
}

static inline void gpio_low(const gpio_pin_t *p)
{
    p->port->OUTCLR = p->bm;    /* Atomic clear               */
}

/* ---- Initialise all CS pins as outputs, default HIGH ----- */
void gpio_init_cs_pins(void);

#endif /* HAL_GPIO_H */
