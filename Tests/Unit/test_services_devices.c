#include "sx1281.h"
#include "w25q.h"
#include "nor_storage.h"
#include "wire.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(condition) do { if (!(condition)) { fprintf(stderr, "%s:%d failed %s\n", \
    __FILE__, __LINE__, #condition); exit(1); } } while (0)

typedef struct
{
    uint8_t memory[W25Q_SECTOR_BYTES * 3U], busy, id_type;
    bool wel, stuck_busy, protected;
    unsigned page_count, erase_count;
} NorChip;

static W25qResult Nor_Transfer(void *ctx, const uint8_t *cmd, size_t cmd_size,
                              const uint8_t *tx, uint8_t *rx, size_t length)
{
    NorChip *chip = ctx;
    if (cmd_size == 1)
    {
        switch (*cmd)
        {
        case 0x05:
            CHECK(length == 1 && rx);
            *rx = (uint8_t)((chip->wel ? 2U : 0U) | ((chip->busy || chip->stuck_busy) ? 1U : 0U));
            if (chip->busy) --chip->busy;
            return W25Q_OK;
        case 0x06: CHECK(!length); chip->wel = true; return W25Q_OK;
        case 0x9f:
            CHECK(length == 3 && rx);
            rx[0] = 0xef; rx[1] = chip->id_type; rx[2] = 0x18;
            return W25Q_OK;
        default: return W25Q_IO;
        }
    }
    CHECK(cmd_size == 4);
    uint32_t address = ((uint32_t)cmd[1] << 16) | ((uint32_t)cmd[2] << 8) | cmd[3];
    CHECK(address + length <= sizeof(chip->memory) && !chip->busy);
    if (*cmd == 3)
    {
        CHECK(!tx && rx);
        memcpy(rx, chip->memory + address, length);
        return W25Q_OK;
    }
    CHECK(chip->wel);
    chip->wel = false;
    chip->busy = 1;
    if (*cmd == 2)
    {
        CHECK(tx && !rx && length > 0 && length <= 256U - address % 256U);
        ++chip->page_count;
        if (!chip->protected)
            for (size_t i = 0; i < length; ++i) chip->memory[address + i] &= tx[i];
    }
    else
    {
        CHECK(*cmd == 0x20 && !length && address % W25Q_SECTOR_BYTES == 0);
        ++chip->erase_count;
        if (!chip->protected) memset(chip->memory + address, UINT8_MAX, W25Q_SECTOR_BYTES);
    }
    return W25Q_OK;
}

static void Test_Nor(void)
{
    NorChip chip = {.id_type = 0x40};
    W25qBus bus = {&chip, Nor_Transfer, 20, 200};
    W25qDevice dev;
    CHECK(W25q_Probe(&dev, &bus) == W25Q_OK);
    CHECK(W25q_StartErase(&dev, 1, 0) == W25Q_ARGUMENT);
    CHECK(W25q_StartErase(&dev, 0, 0) == W25Q_BUSY);
    unsigned t = 0;
    W25qResult result;
    do { result = W25q_Poll(&dev, ++t); CHECK(t < 100); } while (result == W25Q_BUSY);
    CHECK(result == W25Q_OK && chip.erase_count == 1);
    uint8_t payload[260], readback[sizeof(payload)];
    for (size_t i = 0; i < sizeof(payload); ++i) payload[i] = (uint8_t)i;
    CHECK(W25q_StartProgram(&dev, 254, payload, sizeof(payload), t) == W25Q_BUSY);
    CHECK(W25q_Read(&dev, 0, readback, 2) == W25Q_BUSY);
    do { result = W25q_Poll(&dev, ++t); CHECK(t < 110); } while (result == W25Q_BUSY);
    CHECK(result == W25Q_OK && chip.page_count == 3);
    CHECK(W25q_Read(&dev, 254, readback, sizeof(readback)) == W25Q_OK);
    CHECK(memcmp(readback, payload, sizeof(payload)) == 0 && chip.memory[253] == UINT8_MAX);
    CHECK(W25q_StartProgram(&dev, W25Q_CAPACITY - 1U, payload, 2, t) == W25Q_ARGUMENT);
    chip.protected = true;
    CHECK(W25q_StartProgram(&dev, 0, payload, 4, t) == W25Q_BUSY);
    CHECK(W25q_Poll(&dev, ++t) == W25Q_BUSY && W25q_Poll(&dev, ++t) == W25Q_VERIFY);
    CHECK(W25q_Read(&dev, 0, readback, 1) == W25Q_IO);
    CHECK(W25q_Probe(&dev, &bus) == W25Q_OK);
    CHECK(W25q_StartErase(&dev, 0, UINT32_MAX - 100U) == W25Q_BUSY);
    chip.stuck_busy = true;
    CHECK(W25q_Poll(&dev, 100) == W25Q_TIMEOUT);
    CHECK(W25q_Probe(&dev, &bus) == W25Q_BUSY);
    chip.stuck_busy = false;
    chip.id_type = 7;
    CHECK(W25q_Probe(&dev, &bus) == W25Q_ID);
}

typedef struct
{
    bool ready;
    uint8_t type, length, status, irq[2], payload[PROTOCOL_FRAME_MAX], mode;
    unsigned resets;
} RadioChip;

static Sx1281Result Radio_Reset(void *context)
{
    RadioChip *chip = context;
    chip->mode = 0;
    ++chip->resets;
    return SX1281_OK;
}

static Sx1281Result Radio_Wait(void *context, uint32_t timeout_us)
{
    CHECK(timeout_us == 1000);
    return ((RadioChip *)context)->ready ? SX1281_OK : SX1281_TIMEOUT;
}

static Sx1281Result Radio_Transfer(void *context, const uint8_t *cmd, size_t prefix,
                                  const uint8_t *tx, uint8_t *rx, size_t n)
{
    RadioChip *chip = context;
    switch (*cmd)
    {
    case 0x80: CHECK(prefix == 1 && n == 1 && *tx == 0); chip->mode = 0; break;
    case 0x8a: CHECK(prefix == 1 && n == 1); chip->type = *tx; break;
    case 0x03: CHECK(prefix == 2 && cmd[1] == 0 && n == 1); *rx = chip->type; break;
    case 0x86: CHECK(n == 3); break;
    case 0x8b: CHECK(n == 3 && tx[0] == 0x45 && tx[1] == 0 && tx[2] == 0x10); break;
    case 0x18: CHECK(n == 6 && tx[0] == 9 && tx[1] == 0xcf); break;
    case 0x8e: CHECK(n == 2); break;
    case 0x8f: CHECK(n == 2 && tx[0] == 0 && tx[1] == 128); break;
    case 0x8d: CHECK(n == 8 && tx[2] == 0x40 && tx[3] == 0x43); break;
    case 0x97: CHECK(n == 2); chip->irq[0] &= (uint8_t)~tx[0]; chip->irq[1] &= (uint8_t)~tx[1]; break;
    case 0x15: CHECK(prefix == 2 && cmd[1] == 0 && n == 2); memcpy(rx, chip->irq, 2); break;
    case 0x8c: CHECK(n == 7 && tx[3] == 0x20 && tx[5] == 0x10 && tx[6] == 8); chip->length = tx[4]; break;
    case 0x82: case 0x83: CHECK(n == 3 && tx[0] == 2 && tx[2] != 0); chip->mode = *cmd; break;
    case 0x1d: CHECK(n == 5 && prefix == 2); memset(rx, 0, n); rx[1] = 88; rx[2] = chip->status; break;
    case 0x17: CHECK(n == 2 && prefix == 2); rx[0] = 28; rx[1] = 128; break;
    case 0x1a: CHECK(prefix == 2 && cmd[1] == 0); memcpy(chip->payload, tx, n); break;
    case 0x1b: CHECK(prefix == 3 && cmd[1] == 128 && cmd[2] == 0); memcpy(rx, chip->payload, n); break;
    default: return SX1281_IO;
    }
    return SX1281_OK;
}

static uint32_t Store_Now(void *context)
{
    return *(uint32_t *)context;
}

static W25qResult Store_Wait(void *context)
{
    ++*(uint32_t *)context;
    return W25Q_OK;
}

static void Test_StorageBinding(void)
{
    NorChip chip = {.id_type = 0x40};
    memset(chip.memory, UINT8_MAX, sizeof(chip.memory));
    W25qBus bus = {&chip, Nor_Transfer, 20, 200};
    W25qDevice device;
    NorStorage storage;
    NorStorageLayout layout = {{0, W25Q_SECTOR_BYTES}, 2U * W25Q_SECTOR_BYTES, W25Q_SECTOR_BYTES};
    uint32_t clock = 0;
    CHECK(W25q_Probe(&device, &bus) == W25Q_OK);
    CHECK(NorStorage_Init(&storage, &device, layout, &clock, Store_Now, Store_Wait) == NOR_STORAGE_OK);
    ParamBackend backend = NorStorage_GetParamBackend(&storage);
    ParamStore params;
    CHECK(Param_Load(&params, &backend) == PARAM_DEFAULTS);
    CHECK(Param_Save(&params, &backend, true) == PARAM_OK);
    CHECK(Param_SetValue(&params, PARAM_LOG_RATE_HZ, 125, true) == PARAM_OK);
    CHECK(Param_Save(&params, &backend, true) == PARAM_OK && chip.erase_count == 2);
    CHECK(Param_Load(&params, &backend) == PARAM_OK && params.values.log_rate_hz == 125);
    FlightLog log;
    CHECK(FlightLog_Init(&log, (FlightLogMetadata){0,1,0,0,1}, 125, FLIGHT_LOG_MASK_ALL) == FLIGHT_LOG_OK);
    CHECK(NorStorage_OpenLogRead(&storage) == NOR_STORAGE_EMPTY);
    CHECK(NorStorage_OpenLogWrite(&storage) == NOR_STORAGE_OK);
    CHECK(FlightLog_PushEvent(&log, 7000, 8) == FLIGHT_LOG_OK);
    CHECK(FlightLog_DrainOne(&log, NorStorage_WriteLog, &storage) == FLIGHT_LOG_OK);
    CHECK(FlightLog_DrainOne(&log, NorStorage_WriteLog, &storage) == FLIGHT_LOG_OK);
    CHECK(storage.log_length == FLIGHT_LOG_HEADER_BYTES + 22U);
    FlightLogMotor motors[FLIGHT_LOG_MOTOR_COUNT] = {0};
    motors[2] = (FlightLogMotor){6900, 120.0f, 0.8f, 0.25f, 2, true};
    CHECK(FlightLog_PushMotor(&log, 7000, motors) == FLIGHT_LOG_OK);
    CHECK(FlightLog_DrainOne(&log, NorStorage_WriteLog, &storage) == FLIGHT_LOG_OK);
    CHECK(storage.log_length == FLIGHT_LOG_HEADER_BYTES + 22U + FLIGHT_LOG_RECORD_BYTES);
    CHECK(NorStorage_OpenLogWrite(&storage) == NOR_STORAGE_OCCUPIED);
    CHECK(NorStorage_OpenLogRead(&storage) == NOR_STORAGE_OK);
    ProtocolFrame req = {.type = PROTOCOL_LOG_READ, .length = 5, .payload = {18,0,0,0,22}};
    uint8_t reply[PROTOCOL_PAYLOAD_MAX], len;
    CHECK(NorStorage_ReadLogFrame(&storage, &req, reply, sizeof(reply), &len) == NOR_STORAGE_OK);
    CHECK(len == 24 && reply[0] == PROTOCOL_LOG_READ && reply[4] == FLIGHT_LOG_EVENT);
    chip.memory[layout.log_base + storage.log_length - 1U] ^= 1;
    CHECK(NorStorage_OpenLogRead(&storage) == NOR_STORAGE_TRUNCATED && storage.log_length == FLIGHT_LOG_HEADER_BYTES + 22U);
    Wire_WriteU32(req.payload, storage.log_length);
    CHECK(NorStorage_ReadLogFrame(&storage, &req, reply, sizeof(reply), &len) == NOR_STORAGE_ARGUMENT);
    uint8_t *legacy = chip.memory + layout.log_base;
    legacy[4] = 1;
    Wire_WriteU16(legacy + 16, Wire_Crc16(legacy, 16));
    legacy[FLIGHT_LOG_HEADER_BYTES + 22] = UINT8_MAX;
    CHECK(NorStorage_OpenLogRead(&storage) == NOR_STORAGE_OK && storage.log_length == FLIGHT_LOG_HEADER_BYTES + 22U);
    layout.log_base = W25Q_SECTOR_BYTES;
    CHECK(NorStorage_Init(&storage, &device, layout, &clock, Store_Now, Store_Wait) == NOR_STORAGE_ARGUMENT);
}

static void Test_Radio(void)
{
    RadioChip chip = {.ready = true};
    Sx1281Bus bus = {&chip, Radio_Reset, Radio_Wait, Radio_Transfer};
    Sx1281Config cfg = {2440000000U, 0xba123456U, 1000U, 10U, 2U, -10};
    Sx1281 radio;
    CHECK(Sx1281_StartFlrc(&radio, &bus, &cfg) == SX1281_OK && chip.resets == 1 && chip.mode == 0x82);
    Sx1281Packet packet;
    CHECK(Sx1281_ServiceIrq(&radio, &packet) == SX1281_EMPTY && !packet.length);
    chip.irq[1] = 2;
    chip.status = 0x10;
    CHECK(Sx1281_ServiceIrq(&radio, &packet) == SX1281_BAD_PACKET && !packet.length && radio.crc_errors == 1);
    ProtocolFrame frame = {.type = PROTOCOL_RC, .length = 8, .ttl_ms = 25, .session = 4, .sent_ms = 10};
    size_t n;
    CHECK(Protocol_Encode(&frame, chip.payload, sizeof(chip.payload), &n) == PROTOCOL_OK);
    chip.irq[1] = 2;
    chip.status = 2;
    CHECK(Sx1281_ServiceIrq(&radio, &packet) == SX1281_OK && packet.length == n && packet.rssi_half_dbm == -88);
    ProtocolLink link;
    Protocol_Open(&link, 4, 0);
    CHECK(Protocol_Receive(&link, packet.data, packet.length, 11, &frame) == PROTOCOL_OK);
    ProtocolReplySlot slot;
    CHECK(Protocol_OpenReplySlot(&slot, 100, 10, 5000, 200) == PROTOCOL_OK);
    CHECK(Sx1281_SendReply(&radio, &slot, 105, 900, packet.data, n) == SX1281_WINDOW);
    CHECK(Sx1281_SendReply(&radio, &slot, 200, 900, packet.data, n) == SX1281_OK && chip.mode == 0x83);
    chip.irq[1] = 1;
    CHECK(Sx1281_ServiceIrq(&radio, &packet) == SX1281_OK && chip.mode == 0x82 && radio.tx_packets == 1);
    chip.irq[0] = 0x40;
    CHECK(Sx1281_ServiceIrq(&radio, &packet) == SX1281_TIMEOUT && radio.state == SX1281_RX);
    chip.ready = false;
    CHECK(Sx1281_ServiceIrq(&radio, &packet) == SX1281_TIMEOUT && radio.state == SX1281_OFF);
    chip.ready = true;
    CHECK(Sx1281_StartFlrc(&radio, &bus, &cfg) == SX1281_OK && chip.resets == 2);
}

int main(void)
{
    Test_Nor();
    Test_StorageBinding();
    Test_Radio();
    puts("W25Q page and erase jobs, SX1281 FLRC model and protocol handoff passed");
    return 0;
}
