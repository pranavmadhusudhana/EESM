#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdint.h>

#include "config.h"
#include "hal/gpio.h"
#include "hal/spi.h"
#include "hal/pwm.h"
#include "hal/adc.h"
#include "hal/encoder.h"
#include "stator/foc.h"
#include "rotor/rotor_ctrl.h"
#include "comms/socket_server.h"
#include "comms/protocol.h"

/* ============================================================
 * main.c — Top-level initialisation and scheduler
 *
 * ---- Execution model -------------------------------------
 *
 *   TCA0 overflow ISR  @ 10 kHz   — stator FOC inner loop
 *                                    (current control, SVPWM)
 *
 *   Main loop          @ ~1 kHz   — rotor current loop,
 *                                    speed loop tick,
 *                                    MATLAB comms processing
 *
 *   The ISR is time-critical. Keep it lean: only the inner
 *   FOC current loop runs there. The outer speed loop runs
 *   every FOC_SPEED_LOOP_DIVIDER ticks (inside foc_update).
 *   Rotor control and comms run in the main loop.
 *
 * ---- Interrupt priority ----------------------------------
 *   ATmega4809 has three interrupt levels: LOW, NORMAL, HIGH.
 *   TCA0 overflow is set to HIGH priority so the FOC ISR
 *   cannot be preempted by lower-priority peripherals.
 *
 * ============================================================ */

/* ---- Global control objects ------------------------------ */
static foc_t        g_foc;          /* Stator FOC state         */
static rotor_ctrl_t g_rotor;        /* Rotor exciter state      */

/* ---- Timing flags (set in ISR, consumed in main loop) ---- */
static volatile uint8_t  g_rotor_tick;      /* Set every 10 ISR ticks (1 kHz)  */
static volatile uint16_t g_isr_count;       /* Total ISR calls since reset      */

/* ============================================================
 * TCA0 overflow ISR — 10 kHz FOC tick
 * ============================================================ */
ISR(TCA0_OVF_vect)
{
    /* Clear the overflow flag — mandatory or ISR fires again  */
    TCA0.SINGLE.INTFLAGS = TCA_SINGLE_OVF_bm;

    g_isr_count++;

    /* ---- Inner stator FOC loop (every tick @ 10 kHz) ------ */
    foc_update(&g_foc);

    /* ---- Rotor tick flag (every 10 ticks → 1 kHz) --------- */
    if (g_isr_count % 10 == 0)
        g_rotor_tick = 1;
}

/* ============================================================
 * Initialisation
 * ============================================================ */
static void system_init(void)
{
    /* ---- 1. GPIO chip-select pins (all output, default HIGH) */
    gpio_init_cs_pins();

    /* ---- 2. SPI0 bus @ 5 MHz, mode 0 ---------------------- */
    spi_init();

    /* ---- 3. PWM peripherals -------------------------------- */
    /* TCA0: 10 kHz, 3-channel stator gate drive (D9, D10, D5) */
    pwm_tca0_init();
    /* TCB1: 20 kHz rotor buck  PWM (D3)                       */
    pwm_tcb1_init();
    /* TCB0: 20 kHz rotor boost PWM (D6, routed to PF4)        */
    pwm_tcb0_init();

    /* ---- 4. Stator FOC ------------------------------------- */
    foc_init(&g_foc);

    /* ---- 5. Rotor controller ------------------------------- */
    rotor_ctrl_init(&g_rotor);

    /* ---- 6. Comms (MATLAB TCP — Raspberry Pi only) --------- */
    /* socket_server_init(MATLAB_TCP_PORT);                     */
    /* On the Nano Every this is a no-op — comms are handled   */
    /* via the Raspberry Pi. Comment in if porting to RPi.     */

    /* ---- 7. Enable global interrupts ----------------------- */
    /* Set TCA0 ISR to HIGH priority so it is never blocked    */
    CPUINT.LVL1VEC = TCA0_OVF_vect_num;
    sei();
}

/* ============================================================
 * MATLAB command handler — processes one incoming packet
 * ============================================================ */
static void handle_matlab_packet(proto_pkt_type_t type,
                                  const uint8_t *payload)
{
    switch (type) {

        case PKT_CMD_SETPOINT: {
            const payload_cmd_setpoint_t *sp =
                (const payload_cmd_setpoint_t *)payload;
            /* Iq and Id go to stator current controller       */
            foc_set_torque_ref(&g_foc, sp->iq_ref_a);
            foc_set_id_ref(&g_foc,     sp->id_ref_a);
            /* Field current goes to rotor exciter             */
            rotor_ctrl_set_ref(&g_rotor, sp->if_ref_a);
            break;
        }

        case PKT_CMD_ENABLE: {
            const payload_cmd_enable_t *en =
                (const payload_cmd_enable_t *)payload;
            if (en->stator_enable) foc_enable(&g_foc);
            else                   foc_disable(&g_foc);
            if (en->rotor_enable)  rotor_ctrl_enable(&g_rotor);
            else                   rotor_ctrl_disable(&g_rotor);
            break;
        }

        case PKT_CMD_TUNE_GAINS: {
            const payload_cmd_tune_gains_t *g =
                (const payload_cmd_tune_gains_t *)payload;
            current_ctrl_set_gains(&g_foc.cc,
                                   g->kp_id, g->ki_id,
                                   g->kp_iq, g->ki_iq);
            rotor_pi_set_gains(&g_rotor.pi,
                               g->kp_rotor, g->ki_rotor);
            break;
        }

        case PKT_CMD_FAULT_RESET:
            foc_clear_faults(&g_foc);
            g_rotor.fault = 0;
            break;

        default:
            break;
    }
}

/* ============================================================
 * Telemetry sender — pushes data to MATLAB over TCP
 * Runs at TELEMETRY_RATE_HZ (500 Hz) in main loop.
 * ============================================================ */
static void send_telemetry(int sockfd)
{
    /* Stator telemetry */
    payload_telem_stator_t ts = {
        .ia_a           = g_foc.adc.ia_a,
        .ib_a           = g_foc.adc.ib_a,
        .ic_a           = g_foc.adc.ic_a,
        .id_a           = g_foc.id_a,
        .iq_a           = g_foc.iq_a,
        .speed_rpm      = g_foc.speed_rpm,
        .theta_elec_rad = g_foc.theta_elec_rad,
    };
    proto_tcp_send(sockfd, PKT_TELEM_STATOR, &ts, sizeof(ts));

    /* Rotor telemetry */
    payload_telem_rotor_t tr = {
        .if_a       = g_rotor.if_meas_a,
        .if_ref_a   = g_rotor.if_ref_a,
        .duty_cycle = g_rotor.duty,
        .vf_v       = 0.0f,    /* Populate when voltage sense is wired */
    };
    proto_tcp_send(sockfd, PKT_TELEM_ROTOR, &tr, sizeof(tr));

    /* Fault status */
    if (g_foc.fault_flags) {
        payload_telem_fault_t tf = {
            .fault_flags = g_foc.fault_flags,
            .fault_value = 0.0f,
        };
        proto_tcp_send(sockfd, PKT_TELEM_FAULT, &tf, sizeof(tf));
    }
}

/* ============================================================
 * Main loop
 * ============================================================ */
int main(void)
{
    system_init();

    /* Telemetry rate divider:
     * Main loop runs at ~1 kHz (driven by g_rotor_tick).
     * Send telemetry every (1000 / TELEMETRY_RATE_HZ) ticks.  */
    const uint16_t telem_divider = 1000U / TELEMETRY_RATE_HZ;
    uint16_t telem_count = 0;
    int      sockfd      = -1;   /* MATLAB TCP socket fd (-1 = not connected) */

    for (;;) {

        /* ---- Wait for 1 kHz rotor tick flag --------------- */
        /* The flag is set inside the TCA0 ISR every 10 ticks. */
        if (!g_rotor_tick) continue;
        g_rotor_tick = 0;

        /* ---- Rotor current control loop (1 kHz) ----------- */
        /* Feed current speed to rotor for field weakening      */
        rotor_ctrl_set_speed(&g_rotor, g_foc.speed_rpm);
        rotor_ctrl_update(&g_rotor);

        /* ---- MATLAB comms --------------------------------- */
        /* Receive and handle any incoming command packets.    */
        /* In a full implementation, socket_server_accept()   */
        /* is called once and sockfd is kept across iterations.*/
        if (sockfd >= 0) {
            uint8_t            payload[64];
            proto_pkt_type_t   pkt_type;
            uint8_t            pkt_len;

            if (proto_tcp_recv(sockfd, &pkt_type,
                               payload, &pkt_len) == 0) {
                handle_matlab_packet(pkt_type, payload);
            }

            /* Send telemetry at TELEMETRY_RATE_HZ */
            telem_count++;
            if (telem_count >= telem_divider) {
                telem_count = 0;
                send_telemetry(sockfd);
            }
        }
    }

    return 0;   /* Never reached */
}
