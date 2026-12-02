#include "nor_storage.h"
#include "wire.h"
#include <string.h>

NorStorageResult NorStorage_Init(NorStorage *store, W25qDevice *device, NorStorageLayout layout,
                                void *clock_context, uint32_t (*now_us)(void *),
                                W25qResult (*wait_poll)(void *))
{
    if (!store || !device || device->state != W25Q_IDLE || !now_us || !wait_poll ||
        !layout.log_bytes || layout.log_base >= W25Q_CAPACITY ||
        layout.log_bytes > W25Q_CAPACITY - layout.log_base ||
        layout.log_base % W25Q_SECTOR_BYTES || layout.log_bytes % W25Q_SECTOR_BYTES ||
        layout.param_sector[0] == layout.param_sector[1]) return NOR_STORAGE_ARGUMENT;
    for (unsigned i = 0; i < PARAM_SLOT_COUNT; ++i)
    {
        uint32_t sector = layout.param_sector[i];
        if (sector >= W25Q_CAPACITY || sector % W25Q_SECTOR_BYTES ||
            (sector >= layout.log_base && sector < layout.log_base + layout.log_bytes))
            return NOR_STORAGE_ARGUMENT;
    }
    *store = (NorStorage){.device = device, .layout = layout, .clock_context = clock_context,
                          .now_us = now_us, .wait_poll = wait_poll};
    return NOR_STORAGE_OK;
}

static W25qResult NorStorage_FinishJob(NorStorage *store, W25qResult result, uint32_t previous_us)
{
    while (result == W25Q_BUSY)
    {
        if (store->wait_poll(store->clock_context) != W25Q_OK)
        {
            W25q_Abort(store->device);
            return W25Q_IO;
        }
        uint32_t now = store->now_us(store->clock_context);
        if (now == previous_us)
        {
            W25q_Abort(store->device);
            return W25Q_TIMEOUT;
        }
        result = W25q_Poll(store->device, now);
        previous_us = now;
    }
    return result;
}

static W25qResult NorStorage_Program(NorStorage *store, uint32_t address, const uint8_t *src, size_t count)
{
    if (store->device->state != W25Q_IDLE) return W25Q_IO;
    uint32_t now = store->now_us(store->clock_context);
    W25qResult result = W25q_StartProgram(store->device, address, src, count, now);
    return NorStorage_FinishJob(store, result, now);
}

static ParamResult NorStorage_ReadParam(void *ctx, unsigned slot, size_t offset, uint8_t *dst, size_t count)
{
    NorStorage *store = ctx;
    if (!store || slot >= PARAM_SLOT_COUNT || offset > PARAM_RECORD_BYTES || count > PARAM_RECORD_BYTES - offset)
        return PARAM_ARGUMENT;
    uint32_t address = store->layout.param_sector[slot] + (uint32_t)offset;
    return W25q_Read(store->device, address, dst, count) == W25Q_OK ? PARAM_OK : PARAM_IO;
}

static ParamResult NorStorage_EraseParam(void *ctx, unsigned slot)
{
    NorStorage *store = ctx;
    if (!store || slot >= PARAM_SLOT_COUNT) return PARAM_ARGUMENT;
    if (store->device->state != W25Q_IDLE) return PARAM_IO;
    uint32_t now = store->now_us(store->clock_context);
    W25qResult result = W25q_StartErase(store->device, store->layout.param_sector[slot], now);
    return NorStorage_FinishJob(store, result, now) == W25Q_OK ? PARAM_OK : PARAM_IO;
}

static ParamResult NorStorage_ProgramParam(void *ctx, unsigned slot, size_t offset, const uint8_t *src, size_t count)
{
    NorStorage *store = ctx;
    if (!store || slot >= PARAM_SLOT_COUNT || offset > PARAM_RECORD_BYTES || count > PARAM_RECORD_BYTES - offset)
        return PARAM_ARGUMENT;
    uint32_t address = store->layout.param_sector[slot] + (uint32_t)offset;
    return NorStorage_Program(store, address, src, count) == W25Q_OK ? PARAM_OK : PARAM_IO;
}

ParamBackend NorStorage_GetParamBackend(NorStorage *store)
{
    return (ParamBackend){store, NorStorage_ReadParam, NorStorage_EraseParam, NorStorage_ProgramParam};
}

NorStorageResult NorStorage_OpenLogWrite(NorStorage *store)
{
    if (!store || !store->device) return NOR_STORAGE_ARGUMENT;
    store->log_writable = false;
    store->log_length = 0;
    uint8_t bytes[W25Q_PAGE_BYTES];
    for (uint32_t offset = 0; offset < store->layout.log_bytes; offset += sizeof(bytes))
    {
        if (W25q_Read(store->device, store->layout.log_base + offset, bytes, sizeof(bytes)) != W25Q_OK)
            return NOR_STORAGE_IO;
        for (size_t i = 0; i < sizeof(bytes); ++i)
            if (bytes[i] != UINT8_MAX) return NOR_STORAGE_OCCUPIED;
    }
    store->log_writable = true;
    return NOR_STORAGE_OK;
}

static bool NorStorage_CheckCrc(const uint8_t *data, size_t bytes)
{
    return Wire_Crc16(data, bytes - 2U) == Wire_ReadU16(data + bytes - 2U);
}

NorStorageResult NorStorage_OpenLogRead(NorStorage *store)
{
    if (!store || !store->device) return NOR_STORAGE_ARGUMENT;
    store->log_writable = false;
    store->log_length = 0;
    uint8_t data[FLIGHT_LOG_RECORD_BYTES];
    const uint32_t base = store->layout.log_base;
    if (W25q_Read(store->device, base, data, FLIGHT_LOG_HEADER_BYTES) != W25Q_OK) return NOR_STORAGE_IO;
    if (data[0] == UINT8_MAX) return NOR_STORAGE_EMPTY;
    uint8_t version = data[4];
    if (memcmp(data, "NVLG", 4) != 0 || (version != 1U && version != FLIGHT_LOG_VERSION) ||
        data[5] != FLIGHT_LOG_HEADER_BYTES || !NorStorage_CheckCrc(data, FLIGHT_LOG_HEADER_BYTES))
        return NOR_STORAGE_TRUNCATED;
    store->log_length = FLIGHT_LOG_HEADER_BYTES;
    static const uint8_t payload_bytes[] = {0, 24, 16, 8, 4, 84};
    while (store->log_length < store->layout.log_bytes)
    {
        uint32_t left = store->layout.log_bytes - store->log_length;
        uint32_t address = base + store->log_length;
        size_t prefix = left < 4U ? left : 4U;
        if (W25q_Read(store->device, address, data, prefix) != W25Q_OK) return NOR_STORAGE_IO;
        if (data[0] == UINT8_MAX) return NOR_STORAGE_OK;
        if (prefix != 4U || Wire_ReadU16(data) != 0x524eU || !data[2] ||
            data[2] >= sizeof(payload_bytes) || (version == 1U && data[2] == FLIGHT_LOG_MOTOR) ||
            data[3] != payload_bytes[data[2]])
            return NOR_STORAGE_TRUNCATED;
        size_t length = 18U + data[3];
        if (length > left) return NOR_STORAGE_TRUNCATED;
        if (W25q_Read(store->device, address, data, length) != W25Q_OK) return NOR_STORAGE_IO;
        if (!NorStorage_CheckCrc(data, length)) return NOR_STORAGE_TRUNCATED;
        store->log_length += (uint32_t)length;
    }
    return NOR_STORAGE_OK;
}

FlightLogResult NorStorage_WriteLog(void *context, uint32_t offset, const uint8_t *data, size_t count)
{
    NorStorage *store = context;
    if (!store || !data || !count || !store->log_writable || offset != store->log_length)
        return FLIGHT_LOG_ARGUMENT;
    if (offset > store->layout.log_bytes || count > store->layout.log_bytes - offset)
        return FLIGHT_LOG_LIMIT;
    if (NorStorage_Program(store, store->layout.log_base + offset, data, count) != W25Q_OK)
        return FLIGHT_LOG_IO;
    store->log_length += (uint32_t)count;
    return FLIGHT_LOG_OK;
}

NorStorageResult NorStorage_ReadLogFrame(NorStorage *store, const ProtocolFrame *request,
                                        uint8_t *reply_payload, size_t capacity, uint8_t *reply_length)
{
    if (reply_length) *reply_length = 0;
    if (!store || !request || !reply_payload || !reply_length ||
        request->type != PROTOCOL_LOG_READ || request->length != 5) return NOR_STORAGE_ARGUMENT;
    uint32_t offset = Wire_ReadU32(request->payload);
    uint8_t count = request->payload[4];
    if (!count || count > PROTOCOL_PAYLOAD_MAX - 2U || capacity < (size_t)count + 2U ||
        offset > store->log_length || count > store->log_length - offset) return NOR_STORAGE_ARGUMENT;
    if (W25q_Read(store->device, store->layout.log_base + offset, reply_payload + 2, count) != W25Q_OK)
        return NOR_STORAGE_IO;
    reply_payload[0] = PROTOCOL_LOG_READ;
    reply_payload[1] = 0;
    *reply_length = (uint8_t)(count + 2U);
    return NOR_STORAGE_OK;
}
