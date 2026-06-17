#ifndef PROTOCOL_H
#define PROTOCOL_H

/* ============================================================
 * protocol.h — Packet definitions for all communication buses
 *
 * Interfaces:
 *   - TCP/IP  : MATLAB setpoint/telemetry interface
 *   - UART    : Debug console
 *   - CAN     : External supervisory / torque demand
 *   - SPI     : Gate driver configuration & fault readback
 * ============================================================ */

#include <stdint.h>
#include <stddef.h>

/* Linux kernel headers for hardware interfaces */
#include <termios.h>                /* UART / serial port (POSIX)      */
#include <linux/spi/spidev.h>       /* SPI (spidev userspace driver)   */
#include <linux/can.h>              /* CAN socket (SocketCAN)          */
#include <linux/can/raw.h>          /* CAN raw socket options          */
#include <sys/socket.h>             /* TCP socket primitives           */
#include <netinet/in.h>             /* sockaddr_in, htons, etc.        */
#include <arpa/inet.h>              /* inet_pton / inet_ntop           */

/* ---- Packet framing -------------------------------------- */
#define PROTO_MAGIC_0           0xAA
#define PROTO_MAGIC_1           0x55
#define PROTO_HEADER_SIZE       6       /* magic(2) + type(1) + len(1) + crc(2) */

/* ---- Packet type IDs ------------------------------------- */
typedef enum {
    /* MATLAB → Pi (commands) */
    PKT_CMD_SETPOINT        = 0x01,  /* Torque & field current demand      */
    PKT_CMD_ENABLE          = 0x02,  /* Enable / disable inverter + rotor  */
    PKT_CMD_TUNE_GAINS      = 0x03,  /* Update PI gains at runtime         */
    PKT_CMD_FAULT_RESET     = 0x04,  /* Clear latched faults               */

    /* Pi → MATLAB (telemetry) */
    PKT_TELEM_STATOR        = 0x10,  /* Phase currents, d/q currents, speed */
    PKT_TELEM_ROTOR         = 0x11,  /* Rotor current, exciter duty cycle  */
    PKT_TELEM_BUS           = 0x12,  /* DC bus voltage, temperature        */
    PKT_TELEM_FAULT         = 0x13,  /* Active fault flags                 */

    /* CAN message types (supervisor → Pi) */
    PKT_CAN_TORQUE_REF      = 0x20,  /* External torque reference          */
    PKT_CAN_SPEED_REF       = 0x21,  /* External speed reference           */
    PKT_CAN_STATUS_REQ      = 0x22,  /* Status poll from CAN master        */

    /* SPI gate driver messages */
    PKT_SPI_GD_CONFIG       = 0x30,  /* Write gate driver config register  */
    PKT_SPI_GD_FAULT_READ   = 0x31,  /* Read gate driver fault register    */
} proto_pkt_type_t;

/* ---- Common packet header -------------------------------- */
typedef struct __attribute__((packed)) {
    uint8_t  magic[2];       /* Always {PROTO_MAGIC_0, PROTO_MAGIC_1}    */
    uint8_t  type;           /* proto_pkt_type_t                         */
    uint8_t  length;         /* Byte length of payload (excl. header)    */
    uint16_t crc;            /* CRC-16 over header+payload               */
} proto_header_t;

/* ===========================================================
 * MATLAB TCP/IP Packet Payloads
 * =========================================================== */

/* PKT_CMD_SETPOINT — MATLAB → Pi */
typedef struct __attribute__((packed)) {
    float    iq_ref_a;       /* q-axis (torque) current setpoint (A)     */
    float    id_ref_a;       /* d-axis (flux) current setpoint (A)       */
    float    if_ref_a;       /* Rotor field current setpoint (A)         */
} payload_cmd_setpoint_t;

/* PKT_CMD_ENABLE — MATLAB → Pi */
typedef struct __attribute__((packed)) {
    uint8_t  stator_enable;  /* 1 = enable stator inverter, 0 = disable  */
    uint8_t  rotor_enable;   /* 1 = enable rotor exciter,  0 = disable   */
} payload_cmd_enable_t;

/* PKT_CMD_TUNE_GAINS — MATLAB → Pi */
typedef struct __attribute__((packed)) {
    float    kp_id;          /* d-axis current loop proportional gain    */
    float    ki_id;          /* d-axis current loop integral gain        */
    float    kp_iq;          /* q-axis current loop proportional gain    */
    float    ki_iq;          /* q-axis current loop integral gain        */
    float    kp_rotor;       /* Rotor current loop proportional gain     */
    float    ki_rotor;       /* Rotor current loop integral gain         */
} payload_cmd_tune_gains_t;

/* PKT_TELEM_STATOR — Pi → MATLAB */
typedef struct __attribute__((packed)) {
    float    ia_a;           /* Phase A current (A)                      */
    float    ib_a;           /* Phase B current (A)                      */
    float    ic_a;           /* Phase C current (A)                      */
    float    id_a;           /* d-axis current (A)                       */
    float    iq_a;           /* q-axis current (A)                       */
    float    speed_rpm;      /* Mechanical speed (RPM)                   */
    float    theta_elec_rad; /* Electrical rotor angle (rad)             */
} payload_telem_stator_t;

/* PKT_TELEM_ROTOR — Pi → MATLAB */
typedef struct __attribute__((packed)) {
    float    if_a;           /* Rotor field current measured (A)         */
    float    if_ref_a;       /* Rotor field current setpoint (A)         */
    float    duty_cycle;     /* Exciter PWM duty cycle [0.0 – 1.0]       */
    float    vf_v;           /* Rotor terminal voltage (V)               */
} payload_telem_rotor_t;

/* PKT_TELEM_BUS — Pi → MATLAB */
typedef struct __attribute__((packed)) {
    float    vbus_v;         /* DC bus voltage (V)                       */
    float    temp_inverter_c;/* Inverter heatsink temperature (°C)       */
    float    temp_motor_c;   /* Motor winding temperature (°C)           */
    uint32_t uptime_ms;      /* Controller uptime (ms)                   */
} payload_telem_bus_t;

/* PKT_TELEM_FAULT — Pi → MATLAB */
typedef struct __attribute__((packed)) {
    uint32_t fault_flags;    /* Bitmask — see FAULT_FLAG_* defines below */
    float    fault_value;    /* Value that triggered the fault           */
} payload_telem_fault_t;

/* Fault flag bitmask definitions */
#define FAULT_FLAG_OC_PHASE_A    (1u << 0)   /* Phase A overcurrent      */
#define FAULT_FLAG_OC_PHASE_B    (1u << 1)   /* Phase B overcurrent      */
#define FAULT_FLAG_OC_PHASE_C    (1u << 2)   /* Phase C overcurrent      */
#define FAULT_FLAG_OC_ROTOR      (1u << 3)   /* Rotor overcurrent        */
#define FAULT_FLAG_OV_BUS        (1u << 4)   /* DC bus overvoltage       */
#define FAULT_FLAG_UV_BUS        (1u << 5)   /* DC bus undervoltage      */
#define FAULT_FLAG_GD_FAULT      (1u << 6)   /* Gate driver fault (SPI)  */
#define FAULT_FLAG_OVERTEMP      (1u << 7)   /* Overtemperature          */
#define FAULT_FLAG_ENCODER       (1u << 8)   /* Encoder signal lost      */

/* ===========================================================
 * CAN Packet Payloads (SocketCAN — struct can_frame)
 * =========================================================== */

/* CAN IDs */
#define CAN_ID_TORQUE_REF       0x101
#define CAN_ID_SPEED_REF        0x102
#define CAN_ID_STATUS_REQ       0x103
#define CAN_ID_STATUS_RESP      0x104

/* Torque ref payload packed into can_frame.data (8 bytes max) */
typedef struct __attribute__((packed)) {
    float    torque_ref_nm;  /* Torque reference (Nm), IEEE 754          */
    uint8_t  mode;           /* 0 = torque ctrl, 1 = speed ctrl          */
    uint8_t  reserved[3];
} can_payload_torque_ref_t;

/* ===========================================================
 * SPI Gate Driver Payloads
 * =========================================================== */

/* Generic SPI register transaction */
typedef struct __attribute__((packed)) {
    uint8_t  reg_addr;       /* Gate driver register address             */
    uint16_t reg_data;       /* Data to write (or readback value)        */
    uint8_t  rw;             /* 0 = write, 1 = read                      */
} spi_gd_transaction_t;

/* ===========================================================
 * Function Prototypes
 * =========================================================== */

/* CRC */
uint16_t proto_crc16(const uint8_t *data, size_t len);

/* Packet build / parse */
int  proto_build_packet(uint8_t *buf, size_t buf_size,
                        proto_pkt_type_t type,
                        const void *payload, uint8_t payload_len);
int  proto_parse_packet(const uint8_t *buf, size_t buf_size,
                        proto_pkt_type_t *type_out,
                        void *payload_out, uint8_t *payload_len_out);

/* TCP helpers (MATLAB interface) */
int  proto_tcp_send(int sockfd, proto_pkt_type_t type,
                    const void *payload, uint8_t payload_len);
int  proto_tcp_recv(int sockfd, proto_pkt_type_t *type_out,
                    void *payload_out, uint8_t *payload_len_out);

/* CAN helpers */
int  proto_can_send(int sockfd, uint32_t can_id,
                    const void *payload, uint8_t payload_len);
int  proto_can_recv(int sockfd, uint32_t *can_id_out,
                    void *payload_out, uint8_t *payload_len_out);

/* SPI gate driver helpers */
int  proto_spi_transaction(int spi_fd, spi_gd_transaction_t *txn);

#endif /* PROTOCOL_H */
