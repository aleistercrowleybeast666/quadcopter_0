#ifndef __PROTOCOL_H
#define __PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PROTOCOL_VERSION 1U
#define PROTOCOL_PAYLOAD_MAX 40U
#define PROTOCOL_FRAME_OVERHEAD 20U
#define PROTOCOL_FRAME_MAX (PROTOCOL_FRAME_OVERHEAD + PROTOCOL_PAYLOAD_MAX)
#define PROTOCOL_TTL_MAX_MS 1000U

typedef enum
{
    PROTOCOL_RC = 1, PROTOCOL_ARM, PROTOCOL_DISARM, PROTOCOL_ESTOP,
    PROTOCOL_MODE, PROTOCOL_CALIBRATE, PROTOCOL_STATUS, PROTOCOL_VERSION_QUERY,
    PROTOCOL_PARAM_GET, PROTOCOL_PARAM_SET, PROTOCOL_PARAM_SAVE,
    PROTOCOL_LOG_READ, PROTOCOL_TELEMETRY, PROTOCOL_REPLY
} ProtocolType;

typedef enum
{
    PROTOCOL_OK, PROTOCOL_ARGUMENT, PROTOCOL_FORMAT, PROTOCOL_CRC,
    PROTOCOL_SESSION, PROTOCOL_EXPIRED, PROTOCOL_SEQUENCE, PROTOCOL_WINDOW
} ProtocolResult;

typedef struct
{
    ProtocolType type;
    uint16_t sequence;
    uint32_t session;
    uint32_t sent_ms;
    uint16_t ttl_ms;
    uint8_t length;
    uint8_t payload[PROTOCOL_PAYLOAD_MAX];
} ProtocolFrame;

typedef struct
{
    float roll, pitch, yaw; /* normalized [-1,1] */
    float throttle;         /* normalized [0,1] */
} ProtocolRc;

typedef struct
{
    uint32_t session, peer_to_local_ms;
    uint32_t rc_sent_local_ms;
    uint16_t rc_ttl_ms;
    uint16_t last_sequence[2];
    bool seen[2];
    bool has_rc;
    uint32_t accepted, crc_errors, stale, wrong_session, malformed, duplicates;
    uint32_t sequence_gaps; /* per-stream combined */
} ProtocolLink;

/* One owner per link. Only a trusted binding handler establishes/switches a session. */
void Protocol_Open(ProtocolLink *link, uint32_t session, uint32_t peer_to_local_ms);
ProtocolResult Protocol_Encode(const ProtocolFrame *frame, uint8_t *data, size_t capacity,
                               size_t *length);
ProtocolResult Protocol_Receive(ProtocolLink *link, const uint8_t *data, size_t length,
                                uint32_t now_ms, ProtocolFrame *frame);
ProtocolResult Protocol_GetRc(const ProtocolFrame *frame, ProtocolRc *rc);
bool Protocol_IsRcFresh(const ProtocolLink *link, uint32_t now_ms, uint16_t link_timeout_ms);

typedef struct
{
    uint8_t bytes[PROTOCOL_FRAME_MAX];
    size_t used;
} ProtocolStream;

typedef void (*ProtocolDispatch)(void *context, const ProtocolFrame *frame);
/* Zero-initialize the stream. The callback borrows the frame only during this call. */
void Protocol_FeedStream(ProtocolStream *stream, ProtocolLink *link, const uint8_t *bytes,
                         size_t count, uint32_t now_ms, ProtocolDispatch dispatch, void *context);

/* Radio worker opens one reply slot after accepting RC. TX completion must return radio to RX. */
typedef struct
{
    uint32_t origin_us, turnaround_us, rx_period_us, guard_us;
    bool available;
} ProtocolReplySlot;

ProtocolResult Protocol_OpenReplySlot(ProtocolReplySlot *slot, uint32_t rx_us,
                                      uint32_t turnaround_us, uint32_t rx_period_us,
                                      uint32_t guard_us);
ProtocolResult Protocol_ClaimReplySlot(ProtocolReplySlot *slot, uint32_t now_us,
                                       uint32_t worst_case_airtime_us);

#endif
