#ifndef __SERVICE_H
#define __SERVICE_H

#include "nor_storage.h"

typedef enum
{
    SERVICE_OK, SERVICE_ARGUMENT, SERVICE_DENIED, SERVICE_STALE, SERVICE_UNSUPPORTED,
    SERVICE_RANGE, SERVICE_STORAGE, SERVICE_NOT_READY
} ServiceResult;

typedef struct
{
    uint32_t captured_ms, faults, log_drops;
    uint16_t max_age_ms;
    uint8_t state, mode;
    bool disarmed;
} ServiceSnapshot;

typedef struct
{
    const ProtocolLink *link;
    ParamStore *parameters;
    const ParamBackend *param_backend;
    NorStorage *storage;
    FlightLogMetadata version;
    ServiceSnapshot snapshot;
    bool allow_parameter_writes;
} FlightService;

/* Serialized worker. Externally hold the disarmed configuration lease for SET/SAVE.
 * Each request previously passed Protocol_Receive; queue delay is rechecked on dispatch. */
ServiceResult Service_Reply(FlightService *service, const ProtocolFrame *request, uint32_t now_ms,
                            uint16_t tx_sequence, ProtocolFrame *reply);
ServiceResult Service_MakeTelemetry(const FlightService *service, uint32_t now_ms, uint16_t ttl_ms,
                                   uint16_t tx_sequence, ProtocolFrame *frame);

#endif
