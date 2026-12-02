#include "parameters.h"
#include "wire.h"
#include <string.h>

#define PARAM_SIGNATURE 0x504eU
#define PARAM_COMMIT 0xa5U
#define PARAM_CRC_OFFSET 19U
#define PARAM_COMMIT_OFFSET 21U

static const ParamSpec param_specs[] = {
    {PARAM_RC_TIMEOUT_MS, "rc_timeout_ms", "ms", "Maximum accepted RC age", 100U, 10U, 500U, true},
    {PARAM_LOG_RATE_HZ, "log_rate_hz", "Hz", "Flight sample logging rate", 100U, 1U, 200U, true},
    {PARAM_LOG_MASK, "log_mask", "bitmask", "Enable IMU, attitude, power, event and motor records", 31U, 0U, 31U, true}
};

const ParamSpec *Param_GetSpec(ParamId id)
{
    if ((unsigned)id < PARAM_RC_TIMEOUT_MS || (unsigned)id >= PARAM_COUNT) return NULL;
    return &param_specs[(unsigned)id - 1U];
}

static ParamValues Param_DefaultValues(void)
{
    return (ParamValues){param_specs[0].default_value, param_specs[1].default_value,
                         param_specs[2].default_value};
}

void Param_InitDefaults(ParamStore *store)
{
    if (store) *store = (ParamStore){.values = Param_DefaultValues(), .active_slot = -1,
                                    .loaded = true, .dirty = true};
}

ParamResult Param_GetValue(const ParamStore *store, ParamId id, uint32_t *out)
{
    if (!store || !out) return PARAM_ARGUMENT;
    if (!store->loaded) return PARAM_UNLOADED;
    switch (id)
    {
    case PARAM_RC_TIMEOUT_MS: *out = store->values.rc_timeout_ms; break;
    case PARAM_LOG_RATE_HZ: *out = store->values.log_rate_hz; break;
    case PARAM_LOG_MASK: *out = store->values.log_mask; break;
    default: return PARAM_ARGUMENT;
    }
    return PARAM_OK;
}

ParamResult Param_SetValue(ParamStore *store, ParamId id, uint32_t value, bool disarmed)
{
    const ParamSpec *spec = Param_GetSpec(id);
    if (!store || !spec) return PARAM_ARGUMENT;
    if (!store->loaded) return PARAM_UNLOADED;
    if (spec->disarmed_only && !disarmed) return PARAM_LOCKED;
    if (value < spec->minimum || value > spec->maximum) return PARAM_RANGE;
    uint32_t *field;
    switch (id)
    {
    case PARAM_RC_TIMEOUT_MS: field = &store->values.rc_timeout_ms; break;
    case PARAM_LOG_RATE_HZ: field = &store->values.log_rate_hz; break;
    case PARAM_LOG_MASK: field = &store->values.log_mask; break;
    default: return PARAM_ARGUMENT;
    }
    store->dirty |= *field != value;
    *field = value;
    return PARAM_OK;
}

static bool Param_InRange(ParamId id, uint32_t value)
{
    const ParamSpec *spec = Param_GetSpec(id);
    return spec && value >= spec->minimum && value <= spec->maximum;
}

static ParamResult Param_DecodeSlot(const uint8_t *data, ParamValues *values, uint32_t *generation)
{
    if (Wire_ReadU16(data) != PARAM_SIGNATURE || data[PARAM_COMMIT_OFFSET] != PARAM_COMMIT ||
        Wire_ReadU16(data + PARAM_CRC_OFFSET) != Wire_Crc16(data, PARAM_CRC_OFFSET))
        return PARAM_DEFAULTS;
    if (data[2] != PARAM_FORMAT_VERSION) return PARAM_VERSION;
    *generation = Wire_ReadU32(data + 3);
    *values = (ParamValues){Wire_ReadU32(data + 7), Wire_ReadU32(data + 11), Wire_ReadU32(data + 15)};
    if (!Param_InRange(PARAM_RC_TIMEOUT_MS, values->rc_timeout_ms) ||
        !Param_InRange(PARAM_LOG_RATE_HZ, values->log_rate_hz) ||
        !Param_InRange(PARAM_LOG_MASK, values->log_mask))
        return PARAM_DEFAULTS;
    return PARAM_OK;
}

ParamResult Param_Load(ParamStore *store, const ParamBackend *backend)
{
    if (!store || !backend || !backend->read) return PARAM_ARGUMENT;
    *store = (ParamStore){.values = Param_DefaultValues(), .active_slot = -1};
    ParamStore candidate = *store;
    for (unsigned slot = 0; slot < PARAM_SLOT_COUNT; ++slot)
    {
        uint8_t data[PARAM_RECORD_BYTES];
        ParamValues values;
        uint32_t generation;
        if (backend->read(backend->context, slot, 0, data, sizeof(data)) != PARAM_OK) return PARAM_IO;
        ParamResult result = Param_DecodeSlot(data, &values, &generation);
        if (result == PARAM_VERSION) return result;
        if (result == PARAM_OK && (candidate.active_slot < 0 ||
            (generation != candidate.generation && generation - candidate.generation < 0x80000000U)))
        {
            candidate.values = values;
            candidate.generation = generation;
            candidate.active_slot = (int)slot;
        }
    }
    candidate.loaded = true;
    candidate.backend_scanned = true;
    candidate.dirty = candidate.active_slot < 0;
    *store = candidate;
    return store->dirty ? PARAM_DEFAULTS : PARAM_OK;
}

ParamResult Param_Save(ParamStore *store, const ParamBackend *backend, bool disarmed)
{
    if (!store || !backend || !backend->read || !backend->erase || !backend->program)
        return PARAM_ARGUMENT;
    if (!disarmed) return PARAM_LOCKED;
    if (!store->loaded || !store->backend_scanned) return PARAM_UNLOADED;
    if (!store->dirty) return PARAM_OK;
    uint8_t data[PARAM_RECORD_BYTES], verify[PARAM_RECORD_BYTES];
    const unsigned slot = store->active_slot == 0 ? 1U : 0U;
    uint32_t generation = store->generation + 1U;
    Wire_WriteU16(data, PARAM_SIGNATURE);
    data[2] = PARAM_FORMAT_VERSION;
    Wire_WriteU32(data + 3, generation);
    Wire_WriteU32(data + 7, store->values.rc_timeout_ms);
    Wire_WriteU32(data + 11, store->values.log_rate_hz);
    Wire_WriteU32(data + 15, store->values.log_mask);
    Wire_WriteU16(data + PARAM_CRC_OFFSET, Wire_Crc16(data, PARAM_CRC_OFFSET));
    data[PARAM_COMMIT_OFFSET] = PARAM_COMMIT;
    if (backend->erase(backend->context, slot) != PARAM_OK ||
        backend->program(backend->context, slot, 0, data, PARAM_COMMIT_OFFSET) != PARAM_OK ||
        backend->read(backend->context, slot, 0, verify, sizeof(verify)) != PARAM_OK ||
        memcmp(data, verify, PARAM_COMMIT_OFFSET) != 0 || verify[PARAM_COMMIT_OFFSET] != UINT8_MAX ||
        backend->program(backend->context, slot, PARAM_COMMIT_OFFSET, data + PARAM_COMMIT_OFFSET, 1) != PARAM_OK ||
        backend->read(backend->context, slot, 0, verify, sizeof(verify)) != PARAM_OK ||
        memcmp(data, verify, sizeof(verify)) != 0)
        return PARAM_IO;
    store->active_slot = (int)slot;
    store->generation = generation;
    store->dirty = false;
    return PARAM_OK;
}

ParamResult Param_HandleFrame(ParamStore *store, const ParamBackend *backend,
                              const ProtocolFrame *frame, bool disarmed, uint32_t *value)
{
    if (!frame || !store || !value) return PARAM_ARGUMENT;
    if (frame->type == PROTOCOL_PARAM_SAVE && frame->length == 0)
        return Param_Save(store, backend, disarmed);
    if ((frame->type == PROTOCOL_PARAM_GET && frame->length == 2) ||
        (frame->type == PROTOCOL_PARAM_SET && frame->length == 6))
    {
        ParamId id = (ParamId)Wire_ReadU16(frame->payload);
        if (frame->type == PROTOCOL_PARAM_SET)
        {
            ParamResult result = Param_SetValue(store, id, Wire_ReadU32(frame->payload + 2), disarmed);
            if (result != PARAM_OK) return result;
        }
        return Param_GetValue(store, id, value);
    }
    return PARAM_ARGUMENT;
}
