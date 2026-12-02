#include "service.h"
#include "wire.h"

static bool Service_StateFresh(const ServiceSnapshot *state, uint32_t now_ms)
{
    return state->max_age_ms && now_ms - state->captured_ms < state->max_age_ms;
}

static void Service_WriteStatus(const ServiceSnapshot *state, uint8_t *data)
{
    data[0] = state->state;
    data[1] = state->mode;
    data[2] = state->disarmed ? 1U : 0U;
    Wire_WriteU32(data + 3, state->faults);
    Wire_WriteU32(data + 7, state->log_drops);
    Wire_WriteU32(data + 11, state->captured_ms);
}

static ServiceResult Service_MapParameter(ParamResult result)
{
    switch (result)
    {
    case PARAM_OK: return SERVICE_OK;
    case PARAM_ARGUMENT: return SERVICE_ARGUMENT;
    case PARAM_LOCKED: return SERVICE_DENIED;
    case PARAM_RANGE: return SERVICE_RANGE;
    case PARAM_VERSION:
    case PARAM_UNLOADED: return SERVICE_NOT_READY;
    default: return SERVICE_STORAGE;
    }
}

static ServiceResult Service_FillReply(FlightService *service, const ProtocolFrame *request,
                                      uint32_t now_ms, ProtocolFrame *reply)
{
    uint8_t *payload = reply->payload + 2;
    switch (request->type)
    {
    case PROTOCOL_STATUS:
        if (!Service_StateFresh(&service->snapshot, now_ms)) return SERVICE_STALE;
        Service_WriteStatus(&service->snapshot, payload);
        reply->length = 17;
        return SERVICE_OK;
    case PROTOCOL_VERSION_QUERY:
        Wire_WriteU16(payload, service->version.fw_major);
        Wire_WriteU16(payload + 2, service->version.fw_minor);
        Wire_WriteU16(payload + 4, service->version.fw_patch);
        Wire_WriteU16(payload + 6, service->version.hardware);
        Wire_WriteU16(payload + 8, service->version.parameter_format);
        payload[10] = FLIGHT_LOG_VERSION;
        reply->length = 13;
        return SERVICE_OK;
    case PROTOCOL_PARAM_GET:
    case PROTOCOL_PARAM_SET:
    case PROTOCOL_PARAM_SAVE:
    {
        if (!service->parameters) return SERVICE_NOT_READY;
        if (request->type != PROTOCOL_PARAM_GET)
        {
            if (!Service_StateFresh(&service->snapshot, now_ms)) return SERVICE_STALE;
            if (!service->allow_parameter_writes || !service->snapshot.disarmed) return SERVICE_DENIED;
        }
        if (request->type == PROTOCOL_PARAM_SAVE && !service->param_backend) return SERVICE_NOT_READY;
        uint32_t value = 0;
        ServiceResult result = Service_MapParameter(Param_HandleFrame(service->parameters,
            service->param_backend, request, service->snapshot.disarmed, &value));
        if (result == SERVICE_OK && request->type != PROTOCOL_PARAM_SAVE)
        {
            Wire_WriteU16(payload, Wire_ReadU16(request->payload));
            Wire_WriteU32(payload + 2, value);
            reply->length = 8;
        }
        return result;
    }
    case PROTOCOL_LOG_READ:
    {
        if (!service->storage) return SERVICE_NOT_READY;
        uint8_t length;
        NorStorageResult result = NorStorage_ReadLogFrame(service->storage, request, reply->payload,
                                                          sizeof(reply->payload), &length);
        if (result == NOR_STORAGE_ARGUMENT) return SERVICE_RANGE;
        if (result != NOR_STORAGE_OK) return SERVICE_STORAGE;
        reply->length = length;
        return SERVICE_OK;
    }
    default: return SERVICE_UNSUPPORTED;
    }
}

ServiceResult Service_Reply(FlightService *service, const ProtocolFrame *request, uint32_t now_ms,
                            uint16_t tx_sequence, ProtocolFrame *reply)
{
    if (!service || !service->link || !request || !reply || request == reply) return SERVICE_ARGUMENT;
    *reply = (ProtocolFrame){0};
    if (!service->link->session || request->session != service->link->session)
        return SERVICE_DENIED;
    uint32_t age = now_ms - (request->sent_ms + service->link->peer_to_local_ms);
    if (!request->ttl_ms || request->ttl_ms > PROTOCOL_TTL_MAX_MS || age >= request->ttl_ms)
        return SERVICE_STALE;
    *reply = (ProtocolFrame){.type = PROTOCOL_REPLY, .session = request->session,
        .sequence = tx_sequence, .sent_ms = now_ms, .ttl_ms = (uint16_t)(request->ttl_ms - age),
        .length = 2, .payload = {(uint8_t)request->type, 0}};
    ServiceResult result = Service_FillReply(service, request, now_ms, reply);
    reply->payload[1] = (uint8_t)result;
    return result;
}

ServiceResult Service_MakeTelemetry(const FlightService *service, uint32_t now_ms, uint16_t ttl_ms,
                                   uint16_t tx_sequence, ProtocolFrame *frame)
{
    if (!service || !service->link || !frame || !ttl_ms || ttl_ms > PROTOCOL_TTL_MAX_MS)
        return SERVICE_ARGUMENT;
    *frame = (ProtocolFrame){0};
    if (!service->link->session) return SERVICE_DENIED;
    if (!Service_StateFresh(&service->snapshot, now_ms)) return SERVICE_STALE;
    *frame = (ProtocolFrame){.type = PROTOCOL_TELEMETRY, .session = service->link->session,
        .sent_ms = now_ms, .ttl_ms = ttl_ms, .sequence = tx_sequence, .length = 16, .payload = {1}};
    Service_WriteStatus(&service->snapshot, frame->payload + 1);
    return SERVICE_OK;
}
