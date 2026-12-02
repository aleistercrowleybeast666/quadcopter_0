#ifndef __FLIGHT_LOG_H
#define __FLIGHT_LOG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdatomic.h>

#define FLIGHT_LOG_VERSION 2U
#define FLIGHT_LOG_DEPTH 8U
#define FLIGHT_LOG_HEADER_BYTES 18U
#define FLIGHT_LOG_RECORD_BYTES 102U
#define FLIGHT_LOG_MOTOR_COUNT 4U
#define FLIGHT_LOG_MASK_ALL 31U

typedef enum { FLIGHT_LOG_IMU = 1, FLIGHT_LOG_QUAT, FLIGHT_LOG_POWER, FLIGHT_LOG_EVENT,
               FLIGHT_LOG_MOTOR } FlightLogType;
typedef enum
{
    FLIGHT_LOG_OK, FLIGHT_LOG_ARGUMENT, FLIGHT_LOG_SKIPPED, FLIGHT_LOG_FULL,
    FLIGHT_LOG_EMPTY, FLIGHT_LOG_IO, FLIGHT_LOG_LIMIT
} FlightLogResult;

typedef struct
{
    uint16_t fw_major, fw_minor, fw_patch, hardware, parameter_format;
} FlightLogMetadata;

typedef struct
{
    uint64_t sample_us;
    float omega_rad_s, confidence, duty;
    uint8_t source; /* 0 unavailable, 1 BEMF, 2 ripple, 3 fused, 4 model */
    bool valid;
} FlightLogMotor;

typedef struct
{
    uint8_t data[FLIGHT_LOG_RECORD_BYTES];
    uint8_t length;
} FlightLogRecord;

typedef struct
{
    FlightLogRecord ring[FLIGHT_LOG_DEPTH];
    atomic_uint head, tail, drops;
    uint64_t last_us[5];
    uint32_t period_us, channel_mask;
    uint8_t seen;
    uint8_t header[FLIGHT_LOG_HEADER_BYTES];
    uint32_t sink_offset;
} FlightLog;

/* Single producer. All timestamps are sample times in the local monotonic domain. */
FlightLogResult FlightLog_Init(FlightLog *log, FlightLogMetadata metadata, uint32_t rate_hz, uint32_t mask);
FlightLogResult FlightLog_Configure(FlightLog *log, uint32_t rate_hz, uint32_t mask);
FlightLogResult FlightLog_PushSample(FlightLog *log, FlightLogType type, uint64_t timestamp_us,
                                     const float *values, size_t count);
FlightLogResult FlightLog_PushEvent(FlightLog *log, uint64_t timestamp_us, uint32_t fault_mask);
FlightLogResult FlightLog_PushMotor(FlightLog *log, uint64_t cycle_us,
                                   const FlightLogMotor motors[FLIGHT_LOG_MOTOR_COUNT]);
unsigned FlightLog_GetDrops(const FlightLog *log);

/* Single worker, fixed-offset idempotent writes. Sink may block, producer never calls it. */
typedef FlightLogResult (*FlightLogWrite)(void *context, uint32_t offset, const uint8_t *data, size_t count);
FlightLogResult FlightLog_DrainOne(FlightLog *log, FlightLogWrite write, void *context);

#endif
