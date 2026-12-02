#include "protocol.h"
#include "parameters.h"
#include "flight_log.h"
#include "wire.h"
#include "service.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(condition) do { if (!(condition)) { fprintf(stderr, "%s:%d failed %s\n", \
    __FILE__, __LINE__, #condition); exit(1); } } while (0)

typedef struct
{
    uint8_t slots[PARAM_SLOT_COUNT][PARAM_RECORD_BYTES];
    size_t byte_budget;
    unsigned erases;
    bool fail_read;
} MockNor;

static ParamResult Mock_Read(void *ctx, unsigned slot, size_t offset, uint8_t *dst, size_t count)
{
    MockNor *nor = ctx;
    CHECK(slot < PARAM_SLOT_COUNT && offset + count <= PARAM_RECORD_BYTES);
    if (nor->fail_read) return PARAM_IO;
    memcpy(dst, nor->slots[slot] + offset, count);
    return PARAM_OK;
}

static ParamResult Mock_Erase(void *ctx, unsigned slot)
{
    MockNor *nor = ctx;
    CHECK(slot < PARAM_SLOT_COUNT);
    memset(nor->slots[slot], UINT8_MAX, PARAM_RECORD_BYTES);
    ++nor->erases;
    return PARAM_OK;
}

static ParamResult Mock_Program(void *ctx, unsigned slot, size_t offset, const uint8_t *src, size_t count)
{
    MockNor *nor = ctx;
    CHECK(slot < PARAM_SLOT_COUNT && offset + count <= PARAM_RECORD_BYTES);
    for (size_t i = 0; i < count; ++i)
    {
        if (!nor->byte_budget) return PARAM_IO;
        --nor->byte_budget;
        uint8_t *dst = &nor->slots[slot][offset + i];
        CHECK((*dst & src[i]) == src[i]);
        *dst &= src[i];
    }
    return PARAM_OK;
}

static void Test_Parameters(void)
{
    MockNor nor = {.byte_budget = SIZE_MAX};
    memset(nor.slots, UINT8_MAX, sizeof(nor.slots));
    ParamBackend backend = {&nor, Mock_Read, Mock_Erase, Mock_Program};
    ParamStore store;
    uint32_t value;
    CHECK(Param_Load(&store, &backend) == PARAM_DEFAULTS);
    CHECK(Param_GetValue(&store, PARAM_RC_TIMEOUT_MS, &value) == PARAM_OK && value == 100);
    CHECK(Param_Save(&store, &backend, false) == PARAM_LOCKED && nor.erases == 0);
    CHECK(Param_SetValue(&store, PARAM_RC_TIMEOUT_MS, 0, true) == PARAM_RANGE);
    CHECK(Param_Save(&store, &backend, true) == PARAM_OK && nor.erases == 1);
    CHECK(Param_Save(&store, &backend, true) == PARAM_OK && nor.erases == 1);
    ProtocolFrame frame = {.type = PROTOCOL_PARAM_SET, .length = 6};
    Wire_WriteU16(frame.payload, PARAM_RC_TIMEOUT_MS);
    Wire_WriteU32(frame.payload + 2, 150U);
    CHECK(Param_HandleFrame(&store, &backend, &frame, false, &value) == PARAM_LOCKED);
    CHECK(Param_HandleFrame(&store, &backend, &frame, true, &value) == PARAM_OK && value == 150);
    frame.type = PROTOCOL_ARM;
    CHECK(Param_HandleFrame(&store, &backend, &frame, true, &value) == PARAM_ARGUMENT);

    MockNor baseline = nor;
    for (size_t cutoff = 0; cutoff <= PARAM_RECORD_BYTES; ++cutoff)
    {
        nor = baseline;
        nor.byte_budget = cutoff;
        ParamStore writable = store;
        ParamResult saved = Param_Save(&writable, &backend, true);
        ParamStore reboot;
        CHECK(Param_Load(&reboot, &backend) == PARAM_OK);
        CHECK(Param_GetValue(&reboot, PARAM_RC_TIMEOUT_MS, &value) == PARAM_OK);
        if (cutoff < PARAM_RECORD_BYTES)
        {
            CHECK(saved == PARAM_IO && value == 100 && reboot.generation == 1);
        }
        else
        {
            CHECK(saved == PARAM_OK && value == 150 && reboot.generation == 2);
        }
    }
    nor.slots[1][5] ^= 1;
    CHECK(Param_Load(&store, &backend) == PARAM_OK && store.generation == 1);
    nor.fail_read = true;
    CHECK(Param_Load(&store, &backend) == PARAM_IO);
    CHECK(Param_Save(&store, &backend, true) == PARAM_UNLOADED);
}

static void Test_CountFrame(void *ctx, const ProtocolFrame *frame)
{
    CHECK(frame->type == PROTOCOL_RC);
    ++*(unsigned *)ctx;
}

static void Test_Protocol(void)
{
    uint8_t data[PROTOCOL_FRAME_MAX];
    size_t n;
    CHECK(Wire_Crc16((const uint8_t *)"123456789", 9) == 0x29b1U);
    ProtocolLink link;
    Protocol_Open(&link, 7U, 8U);
    ProtocolFrame rc = {.type = PROTOCOL_RC, .sequence = UINT16_MAX, .session = 7,
                        .sent_ms = UINT32_MAX - 4U, .ttl_ms = 10U, .length = 8};
    Wire_WriteU16(rc.payload, (uint16_t)-500);
    Wire_WriteU16(rc.payload + 6, 750U);
    ProtocolFrame decoded;
    ProtocolRc sticks;
    CHECK(Protocol_Encode(&rc, data, 1, &n) == PROTOCOL_FORMAT && n == 0);
    CHECK(Protocol_Encode(&rc, data, sizeof(data), &n) == PROTOCOL_OK && n == 28);
    CHECK(Protocol_Receive(&link, data, n - 1U, 3, &decoded) == PROTOCOL_FORMAT);
    data[n - 1U] ^= 1;
    CHECK(Protocol_Receive(&link, data, n, 3, &decoded) == PROTOCOL_CRC);
    data[n - 1U] ^= 1;
    CHECK(Protocol_Receive(&link, data, n, 2, &decoded) == PROTOCOL_EXPIRED);
    CHECK(Protocol_Receive(&link, data, n, 3, &decoded) == PROTOCOL_OK);
    CHECK(Protocol_GetRc(&decoded, &sticks) == PROTOCOL_OK && sticks.roll == -0.5f && sticks.throttle == 0.75f);
    CHECK(Protocol_Receive(&link, data, n, 4, &decoded) == PROTOCOL_SEQUENCE);
    CHECK(Protocol_IsRcFresh(&link, 12, 100) && !Protocol_IsRcFresh(&link, 13, 100));
    CHECK(!Protocol_IsRcFresh(&link, 8, 5));
    CHECK(Protocol_Receive(&link, data, n, 13, &decoded) == PROTOCOL_EXPIRED);
    rc.sequence = 0;
    CHECK(Protocol_Encode(&rc, data, sizeof(data), &n) == PROTOCOL_OK);
    ProtocolStream stream = {0};
    unsigned callbacks = 0;
    const uint8_t noise[] = {0xff, 0x4e, 0x4e};
    Protocol_FeedStream(&stream, &link, noise, sizeof(noise), 4, Test_CountFrame, &callbacks);
    for (size_t i = 0; i < n; ++i)
        Protocol_FeedStream(&stream, &link, data + i, 1, 4, Test_CountFrame, &callbacks);
    CHECK(callbacks == 1 && stream.used == 0);
    ProtocolFrame estop = rc;
    estop.type = PROTOCOL_ESTOP;
    estop.length = 0;
    estop.sequence = UINT16_MAX;
    CHECK(Protocol_Encode(&estop, data, sizeof(data), &n) == PROTOCOL_OK);
    CHECK(Protocol_Receive(&link, data, n, 4, &decoded) == PROTOCOL_OK && decoded.type == PROTOCOL_ESTOP);
    CHECK(Protocol_Receive(&link, data, n, 4, &decoded) == PROTOCOL_OK);
    Protocol_Open(&link, 8888, 8);
    CHECK(Protocol_Receive(&link, data, n, 4, &decoded) == PROTOCOL_SESSION);
    CHECK(!Protocol_IsRcFresh(&link, 4, 50));

    ProtocolReplySlot slot;
    CHECK(Protocol_OpenReplySlot(&slot, UINT32_MAX - 9U, 10, 100, 30) == PROTOCOL_OK);
    CHECK(Protocol_ClaimReplySlot(&slot, UINT32_MAX, 1) == PROTOCOL_WINDOW);
    CHECK(Protocol_ClaimReplySlot(&slot, 0, 61) == PROTOCOL_WINDOW);
    CHECK(Protocol_ClaimReplySlot(&slot, 0, 60) == PROTOCOL_OK);
    CHECK(Protocol_ClaimReplySlot(&slot, 0, 1) == PROTOCOL_WINDOW);
}

typedef struct { uint8_t data[512]; size_t length; bool fail; } LogSink;

static FlightLogResult Test_WriteBytes(void *ctx, uint32_t offset, const uint8_t *bytes, size_t count)
{
    LogSink *sink = ctx;
    CHECK(offset == sink->length && offset + count <= sizeof(sink->data));
    if (sink->fail) return FLIGHT_LOG_IO;
    memcpy(sink->data + offset, bytes, count);
    sink->length += count;
    return FLIGHT_LOG_OK;
}

static void Test_Log(const char *output_path)
{
    FlightLog log;
    FlightLogMetadata meta = {1, 2, 3, 0, PARAM_FORMAT_VERSION};
    CHECK(FlightLog_Init(&log, meta, 100U, 15U) == FLIGHT_LOG_OK);
    float bad[] = {NAN, 0};
    float power[] = {3.75f, 1.25f};
    CHECK(FlightLog_PushSample(&log, FLIGHT_LOG_POWER, 0, bad, 2) == FLIGHT_LOG_ARGUMENT);
    CHECK(FlightLog_PushSample(&log, FLIGHT_LOG_POWER, 0, power, 2) == FLIGHT_LOG_OK);
    CHECK(FlightLog_PushSample(&log, FLIGHT_LOG_POWER, 9999, power, 2) == FLIGHT_LOG_SKIPPED);
    for (unsigned i = 1; i < FLIGHT_LOG_DEPTH; ++i)
        CHECK(FlightLog_PushEvent(&log, UINT64_C(4700000000) + i, i) == FLIGHT_LOG_OK);
    CHECK(FlightLog_PushEvent(&log, UINT64_C(4800000000), 7) == FLIGHT_LOG_FULL);
    CHECK(FlightLog_GetDrops(&log) == 1);
    LogSink sink = {.fail = true};
    CHECK(FlightLog_DrainOne(&log, Test_WriteBytes, &sink) == FLIGHT_LOG_IO && !sink.length);
    sink.fail = false;
    CHECK(FlightLog_DrainOne(&log, Test_WriteBytes, &sink) == FLIGHT_LOG_OK);
    CHECK(FlightLog_DrainOne(&log, Test_WriteBytes, &sink) == FLIGHT_LOG_OK);
    sink.fail = true;
    CHECK(FlightLog_DrainOne(&log, Test_WriteBytes, &sink) == FLIGHT_LOG_IO);
    sink.fail = false;
    CHECK(FlightLog_PushSample(&log, FLIGHT_LOG_POWER, 10000, power, 2) == FLIGHT_LOG_OK);
    for (unsigned i = 0; i < FLIGHT_LOG_DEPTH; ++i)
        CHECK(FlightLog_DrainOne(&log, Test_WriteBytes, &sink) == FLIGHT_LOG_OK);
    CHECK(FlightLog_DrainOne(&log, Test_WriteBytes, &sink) == FLIGHT_LOG_EMPTY);
    FlightLogMotor motors[4] = {
        {UINT64_C(4700000004), 200.0f, 0.75f, 0.25f, 1, true},
        {UINT64_C(4700000001), 210.0f, 0.5f, 0.5f, 2, true},
        {UINT64_C(4700000003), 205.0f, 0.9f, 0.3f, 3, true},
        {0, NAN, NAN, 0.125f, 0, false}
    };
    const uint64_t cycle_us = UINT64_C(4700000005);
    CHECK(FlightLog_PushMotor(&log, cycle_us, motors) == FLIGHT_LOG_SKIPPED);
    CHECK(FlightLog_Configure(&log, 100, FLIGHT_LOG_MASK_ALL) == FLIGHT_LOG_OK);
    CHECK(FlightLog_PushMotor(&log, cycle_us - 2U, motors) == FLIGHT_LOG_ARGUMENT);
    CHECK(FlightLog_PushMotor(&log, cycle_us, motors) == FLIGHT_LOG_OK);
    CHECK(FlightLog_PushMotor(&log, cycle_us + 1U, motors) == FLIGHT_LOG_SKIPPED);
    CHECK(FlightLog_DrainOne(&log, Test_WriteBytes, &sink) == FLIGHT_LOG_OK);
    if (output_path)
    {
        FILE *out = fopen(output_path, "wb");
        CHECK(out && fwrite(sink.data, 1, sink.length, out) == sink.length && fclose(out) == 0);
    }
}

static void Test_ServiceReplies(void)
{
    ProtocolLink link;
    Protocol_Open(&link, 78, 4);
    ParamStore parameters;
    Param_InitDefaults(&parameters);
    FlightService service = {.link = &link, .parameters = &parameters, .version = {0,1,0,7,1},
                             .snapshot = {.captured_ms = 23, .max_age_ms = 10, .disarmed = true}};
    ProtocolFrame request = {.type = PROTOCOL_PARAM_SET, .session = 78, .sent_ms = 19,
                             .ttl_ms = 30, .length = 6};
    ProtocolFrame reply;
    Wire_WriteU16(request.payload, PARAM_LOG_RATE_HZ);
    Wire_WriteU32(request.payload + 2, 150U);
    CHECK(Service_Reply(&service, &request, 23, 2, &reply) == SERVICE_DENIED && reply.length == 2);
    service.allow_parameter_writes = true;
    CHECK(Service_Reply(&service, &request, 24, 2, &reply) == SERVICE_OK);
    CHECK(reply.type == PROTOCOL_REPLY && reply.payload[0] == PROTOCOL_PARAM_SET && reply.ttl_ms == 29);
    CHECK(Wire_ReadU32(reply.payload + 4) == 150 && parameters.values.log_rate_hz == 150);
    CHECK(Service_Reply(&service, &request, 33, 3, &reply) == SERVICE_STALE && reply.length == 2);
    CHECK(Service_Reply(&service, &request, 53, 3, &reply) == SERVICE_STALE && !reply.length);
    request.type = PROTOCOL_ARM;
    request.length = 0;
    CHECK(Service_Reply(&service, &request, 24, 3, &reply) == SERVICE_UNSUPPORTED);
    request.type = PROTOCOL_VERSION_QUERY;
    CHECK(Service_Reply(&service, &request, 24, 3, &reply) == SERVICE_OK && reply.length == 13);
    CHECK(Wire_ReadU16(reply.payload + 8) == 7 && reply.payload[12] == FLIGHT_LOG_VERSION);
    request.type = PROTOCOL_STATUS;
    CHECK(Service_Reply(&service, &request, 24, 3, &reply) == SERVICE_OK && reply.length == 17);
    CHECK(Service_MakeTelemetry(&service, 24, 10, 5, &reply) == SERVICE_OK && reply.type == PROTOCOL_TELEMETRY);
    service.snapshot.disarmed = false;
    request.type = PROTOCOL_PARAM_SAVE;
    CHECK(Service_Reply(&service, &request, 24, 3, &reply) == SERVICE_DENIED);
}

int main(int argc, char **argv)
{
    Test_Protocol();
    Test_Parameters();
    Test_ServiceReplies();
    Test_Log(argc == 2 ? argv[1] : NULL);
    puts("service protocol, parameter power-cut and log tests passed");
    return 0;
}
