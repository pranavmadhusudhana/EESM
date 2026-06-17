#ifndef HAL_ADC_H
#define HAL_ADC_H

/* ============================================================
 * hal/adc.h — SPI ADC interface for phase currents and
 *             back-EMF phase voltages
 *
 * All sensors share one SPI bus. Each channel has its own
 * chip-select pin. SPI bus pins are fixed by the hardware:
 *
 * ---- SPI Bus (shared) -------------------------------------
 *   PIN_SPI_SCK   = 4    Clock
 *   PIN_SPI_MISO  = 5    Master in / slave out
 *   PIN_SPI_MOSI  = 6    Master out / slave in
 *
 * ---- Phase Current ADCs (e.g. ADS8688 or similar) ---------
 *   PIN_CS_IA     = 7    Chip-select: Phase A current sense
 *   PIN_CS_IB     = 8    Chip-select: Phase B current sense
 *   PIN_CS_IC     = 9    Chip-select: Phase C current sense
 *
 * ---- Back-EMF Voltage ADCs ---------------------------------
 *   PIN_CS_VA     = 10   Chip-select: Phase A back-EMF sense
 *   PIN_CS_VB     = 11   Chip-select: Phase B back-EMF sense
 *   PIN_CS_VC     = 12   Chip-select: Phase C back-EMF sense
 *
 * Pins 1-3 are reserved for rotor buck-boost PWM (rotor_ctrl.h)
 * Pin 13 is reserved for the resolver SPI CS (encoder.h)
 * ============================================================ */

#include <stdint.h>
#include "../config.h"

/* ---- SPI bus pins (hardware SPI0, Nano Every fixed pins) - */
#define PIN_SPI_MOSI        11      /* PE0 — driven by SPI0 peripheral  */
#define PIN_SPI_MISO        12      /* PE1 — driven by SPI0 peripheral  */
#define PIN_SPI_SCK         13      /* PE2 — driven by SPI0 peripheral  */

/* ---- Phase current sensor chip-selects ------------------- */
#define PIN_CS_IA           2       /* PA2 — Phase A current ADC        */
#define PIN_CS_IB           4       /* PC6 — Phase B current ADC        */
#define PIN_CS_IC           7       /* PA4 — Phase C current ADC        */

/* ---- Back-EMF voltage sensor chip-selects ---------------- */
#define PIN_CS_VA           8       /* PE3 — Phase A back-EMF ADC       */
#define PIN_CS_VB           14      /* PD3 / A0 — Phase B back-EMF ADC  */
#define PIN_CS_VC           15      /* PD2 / A1 — Phase C back-EMF ADC  */

/* ---- Measurement result struct --------------------------- */
typedef struct {
    float ia_a;     /* Phase A current (A)              */
    float ib_a;     /* Phase B current (A)              */
    float ic_a;     /* Phase C current (A, reconstructed as -Ia-Ib if only 2 sensors) */
    float va_v;     /* Phase A back-EMF voltage (V)     */
    float vb_v;     /* Phase B back-EMF voltage (V)     */
    float vc_v;     /* Phase C back-EMF voltage (V)     */
} adc_measurements_t;

/* ---- Function prototypes --------------------------------- */

/* Initialise SPI bus and all chip-select pins */
void adc_init(void);

/* Read a single 12-bit sample from the ADC on the given CS pin.
   Returns raw counts [0, 4095]. */
uint16_t adc_spi_read(uint8_t cs_pin);

/* Convert raw ADC counts to current (A) using config scaling */
float adc_counts_to_current(uint16_t counts);

/* Convert raw ADC counts to voltage (V) using config scaling */
float adc_counts_to_voltage(uint16_t counts);

/* Read all six channels and populate the measurement struct  */
void adc_read_all(adc_measurements_t *m);

#endif /* HAL_ADC_H */
