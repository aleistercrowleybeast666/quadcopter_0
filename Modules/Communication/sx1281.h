#ifndef __SX1281_H
#define __SX1281_H

#include "protocol.h"

typedef enum
{
    SX1281_OK, SX1281_ARGUMENT, SX1281_IO, SX1281_TIMEOUT, SX1281_STATE,
    SX1281_WINDOW, SX1281_EMPTY, SX1281_BAD_PACKET
} Sx1281Result;

typedef struct
{
    void *context;
    Sx1281Result (*reset)(void *context);
    Sx1281Result (*wait_ready)(void *context, uint32_t timeout_us);
    /* One CS interval: write the complete prefix, then transfer the data phase. */
    Sx1281Result (*transfer)(void *context, const uint8_t *prefix, size_t prefix_size,
                            const uint8_t *tx, uint8_t *rx, size_t length);
} Sx1281Bus;

typedef struct
{
    uint32_t frequency_hz, sync_word, busy_timeout_us;
    uint16_t rx_timeout_ms, tx_timeout_ms;
    int8_t power_dbm;
} Sx1281Config;

typedef enum { SX1281_OFF, SX1281_RX, SX1281_TX } Sx1281State;
typedef struct
{
    Sx1281Bus bus;
    Sx1281Config config;
    Sx1281State state;
    uint32_t crc_errors, bad_packets, timeouts, rx_packets, tx_packets;
} Sx1281;

typedef struct
{
    uint8_t data[PROTOCOL_FRAME_MAX];
    uint8_t length;
    int16_t rssi_half_dbm;
} Sx1281Packet;

/* All calls are serialized by the radio worker. The DIO1 ISR only notifies this worker. */
Sx1281Result Sx1281_StartFlrc(Sx1281 *radio, const Sx1281Bus *bus, const Sx1281Config *config);
Sx1281Result Sx1281_ServiceIrq(Sx1281 *radio, Sx1281Packet *packet);
Sx1281Result Sx1281_SendReply(Sx1281 *radio, ProtocolReplySlot *slot, uint32_t now_us,
                             uint32_t worst_case_tx_us, const uint8_t *data, size_t length);

#endif
