#include "protocol.h"
#include "wire.h"
#include <string.h>

#define PROTOCOL_SYNC_0 0x4eU
#define PROTOCOL_SYNC_1 0x56U
#define PROTOCOL_HEADER_SIZE 16U
#define PROTOCOL_STICK_SCALE 1000

static int32_t Protocol_ReadStick(const uint8_t *src)
{
    uint32_t raw = Wire_ReadU16(src);
    return (raw >= 0x8000U) ? (int32_t)raw - 65536 : (int32_t)raw;
}

ProtocolResult Protocol_GetRc(const ProtocolFrame *frame, ProtocolRc *rc)
{
    if (!frame || !rc || frame->type != PROTOCOL_RC || frame->length != 8U)
        return PROTOCOL_ARGUMENT;
    int32_t sticks[3];
    for (size_t i = 0; i < 3; ++i)
    {
        sticks[i] = Protocol_ReadStick(frame->payload + 2U * i);
        if (sticks[i] < -PROTOCOL_STICK_SCALE || sticks[i] > PROTOCOL_STICK_SCALE)
            return PROTOCOL_FORMAT;
    }
    uint16_t throttle = Wire_ReadU16(frame->payload + 6);
    if (throttle > PROTOCOL_STICK_SCALE)
        return PROTOCOL_FORMAT;
    *rc = (ProtocolRc){(float)sticks[0] / PROTOCOL_STICK_SCALE,
                       (float)sticks[1] / PROTOCOL_STICK_SCALE,
                       (float)sticks[2] / PROTOCOL_STICK_SCALE,
                       (float)throttle / PROTOCOL_STICK_SCALE};
    return PROTOCOL_OK;
}

static bool Protocol_CheckPayload(const ProtocolFrame *frame)
{
    ProtocolRc rc;
    switch (frame->type)
    {
    case PROTOCOL_RC: return Protocol_GetRc(frame, &rc) == PROTOCOL_OK;
    case PROTOCOL_MODE:
    case PROTOCOL_CALIBRATE: return frame->length == 1U;
    case PROTOCOL_PARAM_GET: return frame->length == 2U;
    case PROTOCOL_PARAM_SET: return frame->length == 6U;
    case PROTOCOL_LOG_READ: return frame->length == 5U && frame->payload[4] > 0U &&
                                   frame->payload[4] <= PROTOCOL_PAYLOAD_MAX - 2U;
    case PROTOCOL_ARM:
    case PROTOCOL_DISARM:
    case PROTOCOL_ESTOP:
    case PROTOCOL_PARAM_SAVE:
    case PROTOCOL_STATUS:
    case PROTOCOL_VERSION_QUERY: return frame->length == 0U;
    case PROTOCOL_TELEMETRY:
    case PROTOCOL_REPLY: return frame->length >= 1U && frame->length <= PROTOCOL_PAYLOAD_MAX;
    default: return false;
    }
}

void Protocol_Open(ProtocolLink *link, uint32_t session, uint32_t peer_to_local_ms)
{
    if (link)
        *link = (ProtocolLink){.session = session, .peer_to_local_ms = peer_to_local_ms};
}

ProtocolResult Protocol_Encode(const ProtocolFrame *frame, uint8_t *data, size_t capacity,
                               size_t *length)
{
    if (length) *length = 0;
    if (!frame || !data || !length)
        return PROTOCOL_ARGUMENT;
    if (!frame->session || !frame->ttl_ms || frame->ttl_ms > PROTOCOL_TTL_MAX_MS ||
        !Protocol_CheckPayload(frame) || frame->length + PROTOCOL_FRAME_OVERHEAD > capacity)
        return PROTOCOL_FORMAT;
    data[0] = PROTOCOL_SYNC_0;
    data[1] = PROTOCOL_SYNC_1;
    data[2] = PROTOCOL_VERSION;
    data[3] = (uint8_t)frame->type;
    data[4] = frame->length;
    data[5] = 0; /* reserved */
    Wire_WriteU16(data + 6, frame->sequence);
    Wire_WriteU32(data + 8, frame->session);
    Wire_WriteU32(data + 12, frame->sent_ms);
    Wire_WriteU16(data + PROTOCOL_HEADER_SIZE, frame->ttl_ms);
    memcpy(data + PROTOCOL_HEADER_SIZE + 2U, frame->payload, frame->length);
    *length = (size_t)PROTOCOL_HEADER_SIZE + 2U + frame->length + 2U;
    Wire_WriteU16(data + *length - 2U, Wire_Crc16(data, *length - 2U));
    return PROTOCOL_OK;
}

ProtocolResult Protocol_Receive(ProtocolLink *link, const uint8_t *data, size_t length,
                                uint32_t now_ms, ProtocolFrame *frame)
{
    if (frame) *frame = (ProtocolFrame){0};
    if (!link || !data || !frame)
        return PROTOCOL_ARGUMENT;
    if (length < PROTOCOL_FRAME_OVERHEAD || length > PROTOCOL_FRAME_MAX ||
        length != PROTOCOL_FRAME_OVERHEAD + data[4] || data[0] != PROTOCOL_SYNC_0 ||
        data[1] != PROTOCOL_SYNC_1 || data[2] != PROTOCOL_VERSION || data[5] != 0)
    {
        ++link->malformed;
        return PROTOCOL_FORMAT;
    }
    if (Wire_ReadU16(data + length - 2U) != Wire_Crc16(data, length - 2U))
    {
        ++link->crc_errors;
        return PROTOCOL_CRC;
    }
    ProtocolFrame received = {.type = (ProtocolType)data[3], .length = data[4],
                              .sequence = Wire_ReadU16(data + 6), .session = Wire_ReadU32(data + 8),
                              .sent_ms = Wire_ReadU32(data + 12), .ttl_ms = Wire_ReadU16(data + 16)};
    memcpy(received.payload, data + PROTOCOL_HEADER_SIZE + 2U, received.length);
    if (!Protocol_CheckPayload(&received) || !received.ttl_ms || received.ttl_ms > PROTOCOL_TTL_MAX_MS)
    {
        ++link->malformed;
        return PROTOCOL_FORMAT;
    }
    if (!link->session || received.session != link->session)
    {
        ++link->wrong_session;
        return PROTOCOL_SESSION;
    }
    uint32_t local_sent_ms = received.sent_ms + link->peer_to_local_ms;
    if (now_ms - local_sent_ms >= received.ttl_ms)
    {
        ++link->stale;
        return PROTOCOL_EXPIRED;
    }
    /* A single command sequence orders mode/arming/sticks. Background traffic is independent. */
    unsigned stream = received.type <= PROTOCOL_MODE ? 0U : 1U;
    uint16_t distance = (uint16_t)(received.sequence - link->last_sequence[stream]);
    bool advances = !link->seen[stream] || (distance > 0U && distance < 0x8000U);
    if (!advances && received.type != PROTOCOL_ESTOP)
    {
        ++link->duplicates;
        return PROTOCOL_SEQUENCE;
    }
    /* Re-deliver fresh, idempotent emergency stops even after an intervening stick frame. */
    if (advances)
    {
        if (link->seen[stream]) link->sequence_gaps += distance - 1U;
        link->last_sequence[stream] = received.sequence;
        link->seen[stream] = true;
    }
    if (received.type == PROTOCOL_RC)
    {
        link->rc_sent_local_ms = local_sent_ms;
        link->rc_ttl_ms = received.ttl_ms;
        link->has_rc = true;
    }
    *frame = received;
    ++link->accepted;
    return PROTOCOL_OK;
}

bool Protocol_IsRcFresh(const ProtocolLink *link, uint32_t now_ms, uint16_t link_timeout_ms)
{
    if (!link || !link->has_rc) return false;
    uint32_t age = now_ms - link->rc_sent_local_ms;
    return age < link_timeout_ms && age < link->rc_ttl_ms;
}

void Protocol_FeedStream(ProtocolStream *stream, ProtocolLink *link, const uint8_t *bytes,
                         size_t count, uint32_t now_ms, ProtocolDispatch dispatch, void *context)
{
    if (!stream || !link || !bytes || !dispatch) return;
    for (size_t i = 0; i < count; ++i)
    {
        stream->bytes[stream->used++] = bytes[i];
        while (stream->used > 0U)
        {
            uint8_t *p = stream->bytes;
            bool prefix_ok = p[0] == PROTOCOL_SYNC_0 &&
                             (stream->used < 2U || p[1] == PROTOCOL_SYNC_1) &&
                             (stream->used < 3U || p[2] == PROTOCOL_VERSION) &&
                             (stream->used < 5U || p[4] <= PROTOCOL_PAYLOAD_MAX);
            size_t discard = 1U;
            if (prefix_ok)
            {
                if (stream->used < 5U) break;
                size_t size = PROTOCOL_FRAME_OVERHEAD + p[4];
                if (stream->used < size) break;
                ProtocolFrame frame;
                ProtocolResult result = Protocol_Receive(link, p, size, now_ms, &frame);
                if (result == PROTOCOL_OK) dispatch(context, &frame);
                if (result != PROTOCOL_CRC && result != PROTOCOL_FORMAT) discard = size;
            }
            stream->used -= discard;
            memmove(p, p + discard, stream->used);
        }
    }
}

ProtocolResult Protocol_OpenReplySlot(ProtocolReplySlot *slot, uint32_t rx_us,
                                      uint32_t turnaround_us, uint32_t rx_period_us, uint32_t guard_us)
{
    if (!slot) return PROTOCOL_ARGUMENT;
    *slot = (ProtocolReplySlot){0};
    if (rx_period_us >= 0x80000000U || guard_us >= rx_period_us ||
        turnaround_us >= rx_period_us - guard_us)
        return PROTOCOL_WINDOW;
    *slot = (ProtocolReplySlot){rx_us, turnaround_us, rx_period_us, guard_us, true};
    return PROTOCOL_OK;
}

ProtocolResult Protocol_ClaimReplySlot(ProtocolReplySlot *slot, uint32_t now_us,
                                       uint32_t worst_case_airtime_us)
{
    if (!slot || !worst_case_airtime_us) return PROTOCOL_ARGUMENT;
    uint32_t elapsed = now_us - slot->origin_us;
    uint32_t end = slot->rx_period_us - slot->guard_us;
    if (!slot->available || elapsed >= end)
    {
        slot->available = false;
        return PROTOCOL_WINDOW;
    }
    if (elapsed < slot->turnaround_us || worst_case_airtime_us > end - elapsed)
        return PROTOCOL_WINDOW;
    slot->available = false;
    return PROTOCOL_OK;
}
