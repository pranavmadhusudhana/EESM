#include "gpio.h"

/* ============================================================
 * hal/gpio.c — ATmega4809 port/pin lookup table and init
 * ============================================================ */

/* Lookup table: maps gpio_pin_id_t → {PORT, bitmask}
 * Order must match gpio_pin_id_t enum in gpio.h              */
static const gpio_pin_t pin_map[GPIO_PIN_COUNT] = {
    [GPIO_PIN_CS_IA]       = { &PORTA, PIN2_bm },   /* D2  = PA2 */
    [GPIO_PIN_CS_IB]       = { &PORTC, PIN6_bm },   /* D4  = PC6 */
    [GPIO_PIN_CS_IC]       = { &PORTA, PIN4_bm },   /* D7  = PA4 */
    [GPIO_PIN_CS_VA]       = { &PORTE, PIN3_bm },   /* D8  = PE3 */
    [GPIO_PIN_CS_VB]       = { &PORTD, PIN3_bm },   /* A0  = PD3 */
    [GPIO_PIN_CS_VC]       = { &PORTD, PIN2_bm },   /* A1  = PD2 */
    [GPIO_PIN_CS_RESOLVER] = { &PORTD, PIN1_bm },   /* A2  = PD1 */
    [GPIO_PIN_CS_ROTOR]    = { &PORTD, PIN0_bm },   /* A3  = PD0 */
};

const gpio_pin_t *gpio_pin(gpio_pin_id_t id)
{
    return &pin_map[id];
}

void gpio_init_cs_pins(void)
{
    for (uint8_t i = 0; i < GPIO_PIN_COUNT; i++) {
        gpio_set_output(&pin_map[i]);
        gpio_high(&pin_map[i]);     /* CS idle = HIGH (deasserted) */
    }
}
