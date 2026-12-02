#ifndef __PARAMETERS_H
#define __PARAMETERS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "protocol.h"

#define PARAM_FORMAT_VERSION 1U
#define PARAM_SLOT_COUNT 2U
#define PARAM_RECORD_BYTES 22U

typedef enum { PARAM_RC_TIMEOUT_MS = 1, PARAM_LOG_RATE_HZ, PARAM_LOG_MASK, PARAM_COUNT } ParamId;
typedef struct
{
    ParamId id;
    const char *name, *unit, *description;
    uint32_t default_value, minimum, maximum;
    bool disarmed_only;
} ParamSpec;

typedef struct
{
    uint32_t rc_timeout_ms, log_rate_hz, log_mask;
} ParamValues;

typedef enum
{
    PARAM_OK, PARAM_DEFAULTS, PARAM_ARGUMENT, PARAM_RANGE, PARAM_LOCKED,
    PARAM_IO, PARAM_VERSION, PARAM_UNLOADED
} ParamResult;

typedef struct
{
    void *context;
    /* Slots must be in different erase blocks. Workers may block in these callbacks. */
    ParamResult (*read)(void *context, unsigned slot, size_t offset, uint8_t *dst, size_t count);
    ParamResult (*erase)(void *context, unsigned slot);
    ParamResult (*program)(void *context, unsigned slot, size_t offset, const uint8_t *src, size_t count);
} ParamBackend;

typedef struct
{
    ParamValues values;
    uint32_t generation;
    int active_slot;
    bool loaded, dirty, backend_scanned;
} ParamStore;

const ParamSpec *Param_GetSpec(ParamId id);
void Param_InitDefaults(ParamStore *store);
ParamResult Param_GetValue(const ParamStore *store, ParamId id, uint32_t *out);
ParamResult Param_SetValue(ParamStore *store, ParamId id, uint32_t value, bool disarmed);
ParamResult Param_Load(ParamStore *store, const ParamBackend *backend);
ParamResult Param_Save(ParamStore *store, const ParamBackend *backend, bool disarmed);
/* Worker path, after frame validation and transport authorization. GET/SET reply with current value. */
ParamResult Param_HandleFrame(ParamStore *store, const ParamBackend *backend,
                              const ProtocolFrame *frame, bool disarmed, uint32_t *value);

#endif
