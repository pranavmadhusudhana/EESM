#include "protocol.h"
#include <string.h>
#include <unistd.h>
#include <sys/ioctl.h>

/* ============================================================
 * protocol.c — Packet encode/decode and bus send/recv helpers
 * ============================================================ */

/* ---- CRC-16/CCITT (poly 0x1021, init 0xFFFF) ------------- */
uint16_t proto_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int j = 0; j < 8; j++)
            crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
    }
    return crc;
}

/* ---- Build a framed packet into buf ---------------------- */
/* Returns total bytes written, or -1 on error              */
int proto_build_packet(uint8_t *buf, size_t buf_size,
                       proto_pkt_type_t type,
                       const void *payload, uint8_t payload_len)
{
    size_t total = PROTO_HEADER_SIZE + payload_len;
    if (buf_size < total) return -1;

    proto_header_t hdr;
    hdr.magic[0] = PROTO_MAGIC_0;
    hdr.magic[1] = PROTO_MAGIC_1;
    hdr.type     = (uint8_t)type;
    hdr.length   = payload_len;

    /* CRC over header fields (excl. crc itself) + payload */
    uint8_t tmp[3];
    tmp[0] = hdr.magic[0];
    tmp[1] = hdr.magic[1];
    tmp[2] = hdr.type;
    uint16_t crc = proto_crc16(tmp, 3);
    if (payload && payload_len > 0)
        crc ^= proto_crc16((const uint8_t *)payload, payload_len);
    hdr.crc = crc;

    memcpy(buf, &hdr, sizeof(hdr));
    if (payload && payload_len > 0)
        memcpy(buf + sizeof(hdr), payload, payload_len);

    return (int)total;
}

/* ---- Parse a received buffer ----------------------------- */
/* Returns 0 on success, -1 on bad magic, -2 on bad CRC     */
int proto_parse_packet(const uint8_t *buf, size_t buf_size,
                       proto_pkt_type_t *type_out,
                       void *payload_out, uint8_t *payload_len_out)
{
    if (buf_size < PROTO_HEADER_SIZE) return -1;

    const proto_header_t *hdr = (const proto_header_t *)buf;
    if (hdr->magic[0] != PROTO_MAGIC_0 || hdr->magic[1] != PROTO_MAGIC_1)
        return -1;

    /* Verify CRC */
    uint8_t tmp[3] = { hdr->magic[0], hdr->magic[1], hdr->type };
    uint16_t crc = proto_crc16(tmp, 3);
    if (hdr->length > 0)
        crc ^= proto_crc16(buf + PROTO_HEADER_SIZE, hdr->length);
    if (crc != hdr->crc)
        return -2;

    *type_out        = (proto_pkt_type_t)hdr->type;
    *payload_len_out = hdr->length;
    if (payload_out && hdr->length > 0)
        memcpy(payload_out, buf + PROTO_HEADER_SIZE, hdr->length);

    return 0;
}

/* ===========================================================
 * TCP helpers — MATLAB interface
 * =========================================================== */

int proto_tcp_send(int sockfd, proto_pkt_type_t type,
                   const void *payload, uint8_t payload_len)
{
    uint8_t buf[PROTO_HEADER_SIZE + 256];
    int len = proto_build_packet(buf, sizeof(buf), type, payload, payload_len);
    if (len < 0) return -1;
    return (write(sockfd, buf, (size_t)len) == len) ? 0 : -1;
}

int proto_tcp_recv(int sockfd, proto_pkt_type_t *type_out,
                   void *payload_out, uint8_t *payload_len_out)
{
    uint8_t buf[PROTO_HEADER_SIZE + 256];

    /* Read header first to know payload length */
    ssize_t n = read(sockfd, buf, PROTO_HEADER_SIZE);
    if (n != PROTO_HEADER_SIZE) return -1;

    uint8_t plen = buf[3]; /* length field */
    if (plen > 0) {
        n = read(sockfd, buf + PROTO_HEADER_SIZE, plen);
        if (n != plen) return -1;
    }

    return proto_parse_packet(buf, PROTO_HEADER_SIZE + plen,
                              type_out, payload_out, payload_len_out);
}

/* ===========================================================
 * CAN helpers — SocketCAN
 * =========================================================== */

int proto_can_send(int sockfd, uint32_t can_id,
                   const void *payload, uint8_t payload_len)
{
    if (payload_len > 8) return -1; /* CAN frame max 8 bytes */

    struct can_frame frame;
    memset(&frame, 0, sizeof(frame));
    frame.can_id  = can_id & CAN_SFF_MASK;
    frame.can_dlc = payload_len;
    if (payload && payload_len > 0)
        memcpy(frame.data, payload, payload_len);

    return (write(sockfd, &frame, sizeof(frame)) == sizeof(frame)) ? 0 : -1;
}

int proto_can_recv(int sockfd, uint32_t *can_id_out,
                   void *payload_out, uint8_t *payload_len_out)
{
    struct can_frame frame;
    ssize_t n = read(sockfd, &frame, sizeof(frame));
    if (n != sizeof(frame)) return -1;

    *can_id_out      = frame.can_id & CAN_SFF_MASK;
    *payload_len_out = frame.can_dlc;
    if (payload_out && frame.can_dlc > 0)
        memcpy(payload_out, frame.data, frame.can_dlc);

    return 0;
}

/* ===========================================================
 * SPI helpers — gate driver register transactions
 * =========================================================== */

int proto_spi_transaction(int spi_fd, spi_gd_transaction_t *txn)
{
    uint8_t tx[3], rx[3];

    /* Pack: [rw(1) | addr(7)] [data_hi] [data_lo] */
    tx[0] = (txn->rw ? 0x80 : 0x00) | (txn->reg_addr & 0x7F);
    tx[1] = (uint8_t)(txn->reg_data >> 8);
    tx[2] = (uint8_t)(txn->reg_data & 0xFF);

    struct spi_ioc_transfer xfer = {
        .tx_buf        = (unsigned long)tx,
        .rx_buf        = (unsigned long)rx,
        .len           = 3,
        .speed_hz      = 1000000,   /* 1 MHz — adjust per gate driver spec */
        .bits_per_word = 8,
        .delay_usecs   = 0,
    };

    if (ioctl(spi_fd, SPI_IOC_MESSAGE(1), &xfer) < 0)
        return -1;

    /* Unpack readback data */
    if (txn->rw)
        txn->reg_data = ((uint16_t)rx[1] << 8) | rx[2];

    return 0;
}
