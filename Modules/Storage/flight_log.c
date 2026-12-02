#include "flight_log.h"
#include "wire.h"
#include <float.h>
#include <limits.h>
#include <math.h>
#include <string.h>

_Static_assert(ATOMIC_INT_LOCK_FREE == 2 && UINT_MAX == UINT32_MAX, "log needs lock-free 32-bit counters");
_Static_assert(sizeof(float) == 4 && FLT_RADIX == 2 && FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128,
               "log samples require IEEE binary32");
#define FLIGHT_LOG_RECORD_PREFIX 16U

FlightLogResult FlightLog_Configure(FlightLog *log, uint32_t rate_hz, uint32_t mask)
{
    if (!log || !rate_hz || rate_hz > 200U || mask > FLIGHT_LOG_MASK_ALL) return FLIGHT_LOG_ARGUMENT;
    log->period_us = (1000000U + rate_hz - 1U) / rate_hz;
    log->channel_mask = mask;
    return FLIGHT_LOG_OK;
}

FlightLogResult FlightLog_Init(FlightLog *log, FlightLogMetadata metadata, uint32_t rate_hz, uint32_t mask)
{
    if (FlightLog_Configure(log, rate_hz, mask) != FLIGHT_LOG_OK) return FLIGHT_LOG_ARGUMENT;
    atomic_init(&log->head, 0U);
    atomic_init(&log->tail, 0U);
    atomic_init(&log->drops, 0U);
    log->seen = 0;
    memset(log->last_us, 0, sizeof(log->last_us));
    log->sink_offset = 0;
    memcpy(log->header, "NVLG", 4);
    log->header[4] = FLIGHT_LOG_VERSION;
    log->header[5] = FLIGHT_LOG_HEADER_BYTES;
    Wire_WriteU16(log->header + 6, metadata.fw_major);
    Wire_WriteU16(log->header + 8, metadata.fw_minor);
    Wire_WriteU16(log->header + 10, metadata.fw_patch);
    Wire_WriteU16(log->header + 12, metadata.hardware);
    Wire_WriteU16(log->header + 14, metadata.parameter_format);
    Wire_WriteU16(log->header + 16, Wire_Crc16(log->header, 16));
    return FLIGHT_LOG_OK;
}

static FlightLogResult FlightLog_CheckSchedule(const FlightLog *log, FlightLogType type, uint64_t timestamp_us)
{
    const unsigned channel = (unsigned)type - 1U;
    const unsigned bit = 1U << channel;
    if (!(log->channel_mask & bit)) return FLIGHT_LOG_SKIPPED;
    if (log->seen & bit)
    {
        if (timestamp_us < log->last_us[channel]) return FLIGHT_LOG_ARGUMENT;
        if (type != FLIGHT_LOG_EVENT && timestamp_us - log->last_us[channel] < log->period_us)
            return FLIGHT_LOG_SKIPPED;
    }
    return FLIGHT_LOG_OK;
}

static FlightLogResult FlightLog_Enqueue(FlightLog *log, FlightLogType type, uint64_t timestamp_us,
                                         const uint8_t *payload, uint8_t length)
{
    const unsigned channel = (unsigned)type - 1U;
    log->seen |= (uint8_t)(1U << channel);
    log->last_us[channel] = timestamp_us;
    unsigned head = atomic_load_explicit(&log->head, memory_order_relaxed);
    if (head - atomic_load_explicit(&log->tail, memory_order_acquire) >= FLIGHT_LOG_DEPTH)
    {
        atomic_fetch_add_explicit(&log->drops, 1U, memory_order_relaxed);
        return FLIGHT_LOG_FULL;
    }
    FlightLogRecord *record = &log->ring[head % FLIGHT_LOG_DEPTH];
    uint8_t *p = record->data;
    Wire_WriteU16(p, 0x524eU);
    p[2] = (uint8_t)type;
    p[3] = length;
    Wire_WriteU64(p + 4, timestamp_us);
    Wire_WriteU32(p + 12, atomic_load_explicit(&log->drops, memory_order_relaxed));
    size_t crc_offset = FLIGHT_LOG_RECORD_PREFIX + p[3];
    memcpy(p + FLIGHT_LOG_RECORD_PREFIX, payload, length);
    Wire_WriteU16(p + crc_offset, Wire_Crc16(p, crc_offset));
    record->length = (uint8_t)(crc_offset + 2U);
    atomic_store_explicit(&log->head, head + 1U, memory_order_release);
    return FLIGHT_LOG_OK;
}

static void FlightLog_WriteFloat(uint8_t *dst, float value)
{
    uint32_t word;
    memcpy(&word, &value, sizeof(word));
    Wire_WriteU32(dst, word);
}

FlightLogResult FlightLog_PushSample(FlightLog *log, FlightLogType type, uint64_t timestamp_us,
                                     const float *values, size_t count)
{
    uint8_t payload[6U * 4U];
    if (!log || !values) return FLIGHT_LOG_ARGUMENT;
    switch (type)
    {
    case FLIGHT_LOG_IMU: if (count != 6) return FLIGHT_LOG_ARGUMENT; break;
    case FLIGHT_LOG_QUAT: if (count != 4) return FLIGHT_LOG_ARGUMENT; break;
    case FLIGHT_LOG_POWER: if (count != 2) return FLIGHT_LOG_ARGUMENT; break;
    default: return FLIGHT_LOG_ARGUMENT;
    }
    FlightLogResult schedule = FlightLog_CheckSchedule(log, type, timestamp_us);
    if (schedule != FLIGHT_LOG_OK) return schedule;
    for (size_t i = 0; i < count; ++i)
    {
        if (!isfinite(values[i])) return FLIGHT_LOG_ARGUMENT;
        FlightLog_WriteFloat(payload + 4U * i, values[i]);
    }
    return FlightLog_Enqueue(log, type, timestamp_us, payload, (uint8_t)(count * 4U));
}

FlightLogResult FlightLog_PushEvent(FlightLog *log, uint64_t timestamp_us, uint32_t fault_mask)
{
    if (!log) return FLIGHT_LOG_ARGUMENT;
    FlightLogResult schedule = FlightLog_CheckSchedule(log, FLIGHT_LOG_EVENT, timestamp_us);
    if (schedule != FLIGHT_LOG_OK) return schedule;
    uint8_t payload[4];
    Wire_WriteU32(payload, fault_mask);
    return FlightLog_Enqueue(log, FLIGHT_LOG_EVENT, timestamp_us, payload, sizeof(payload));
}

FlightLogResult FlightLog_PushMotor(FlightLog *log, uint64_t cycle_us,
                                   const FlightLogMotor motors[FLIGHT_LOG_MOTOR_COUNT])
{
    if (!log || !motors) return FLIGHT_LOG_ARGUMENT;
    FlightLogResult schedule = FlightLog_CheckSchedule(log, FLIGHT_LOG_MOTOR, cycle_us);
    if (schedule != FLIGHT_LOG_OK) return schedule;
    uint8_t payload[FLIGHT_LOG_MOTOR_COUNT * 21U];
    for (unsigned i = 0; i < FLIGHT_LOG_MOTOR_COUNT; ++i)
    {
        const FlightLogMotor *motor = &motors[i];
        if (!isfinite(motor->duty) || motor->duty < 0.0f || motor->duty > 1.0f ||
            motor->source > 4U) return FLIGHT_LOG_ARGUMENT;
        if (motor->valid && (!motor->source || motor->sample_us > cycle_us ||
            !isfinite(motor->omega_rad_s) || motor->omega_rad_s < 0.0f ||
            !isfinite(motor->confidence) || motor->confidence < 0.0f || motor->confidence > 1.0f))
            return FLIGHT_LOG_ARGUMENT;
        uint8_t *p = payload + 21U * i;
        Wire_WriteU64(p, motor->sample_us);
        FlightLog_WriteFloat(p + 8, motor->valid ? motor->omega_rad_s : 0.0f);
        FlightLog_WriteFloat(p + 12, motor->valid ? motor->confidence : 0.0f);
        FlightLog_WriteFloat(p + 16, motor->duty);
        p[20] = (uint8_t)(motor->source | (motor->valid ? 0x80U : 0U));
    }
    return FlightLog_Enqueue(log, FLIGHT_LOG_MOTOR, cycle_us, payload, sizeof(payload));
}

unsigned FlightLog_GetDrops(const FlightLog *log)
{
    return log ? atomic_load_explicit(&log->drops, memory_order_relaxed) : 0U;
}

FlightLogResult FlightLog_DrainOne(FlightLog *log, FlightLogWrite write, void *context)
{
    if (!log || !write) return FLIGHT_LOG_ARGUMENT;
    if (!log->sink_offset)
    {
        FlightLogResult result = write(context, 0, log->header, sizeof(log->header));
        if (result != FLIGHT_LOG_OK) return result;
        log->sink_offset = (uint32_t)sizeof(log->header);
        return FLIGHT_LOG_OK;
    }
    unsigned tail = atomic_load_explicit(&log->tail, memory_order_relaxed);
    if (tail == atomic_load_explicit(&log->head, memory_order_acquire)) return FLIGHT_LOG_EMPTY;
    const FlightLogRecord *record = &log->ring[tail % FLIGHT_LOG_DEPTH];
    if (record->length > UINT32_MAX - log->sink_offset) return FLIGHT_LOG_LIMIT;
    FlightLogResult result = write(context, log->sink_offset, record->data, record->length);
    if (result != FLIGHT_LOG_OK) return result;
    log->sink_offset += record->length;
    atomic_store_explicit(&log->tail, tail + 1U, memory_order_release);
    return FLIGHT_LOG_OK;
}
