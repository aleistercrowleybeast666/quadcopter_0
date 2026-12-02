#ifndef __NOR_STORAGE_H
#define __NOR_STORAGE_H

#include "flight_log.h"
#include "parameters.h"
#include "w25q.h"

typedef enum
{
    NOR_STORAGE_OK, NOR_STORAGE_ARGUMENT, NOR_STORAGE_IO, NOR_STORAGE_OCCUPIED,
    NOR_STORAGE_TRUNCATED, NOR_STORAGE_EMPTY
} NorStorageResult;

typedef struct
{
    uint32_t param_sector[2], log_base, log_bytes;
} NorStorageLayout;

typedef struct
{
    W25qDevice *device;
    NorStorageLayout layout;
    void *clock_context;
    uint32_t (*now_us)(void *context);
    /* Low-priority worker waits/yields between polls. Return failure if time service is unavailable. */
    W25qResult (*wait_poll)(void *context);
    uint32_t log_length;
    bool log_writable;
} NorStorage;

NorStorageResult NorStorage_Init(NorStorage *store, W25qDevice *device, NorStorageLayout layout,
                                void *clock_context, uint32_t (*now_us)(void *),
                                W25qResult (*wait_poll)(void *));
ParamBackend NorStorage_GetParamBackend(NorStorage *store);
/* Fresh write requires an erased extent. Read opening recovers the validated prefix on reboot. */
NorStorageResult NorStorage_OpenLogWrite(NorStorage *store);
NorStorageResult NorStorage_OpenLogRead(NorStorage *store);
FlightLogResult NorStorage_WriteLog(void *context, uint32_t offset, const uint8_t *data, size_t count);
/* Input is a validated log-read frame. Replies carry request type, status (zero), then bytes. */
NorStorageResult NorStorage_ReadLogFrame(NorStorage *store, const ProtocolFrame *request,
                                        uint8_t *reply_payload, size_t capacity, uint8_t *reply_length);

#endif
