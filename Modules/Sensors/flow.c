#include "flow.h"
#include "wire.h"
#include <math.h>
#include <string.h>

/* MicoAir Micolink, fixed 0x51 payload. Decode without packed/unaligned loads. */
#define FLOW_SYNC 0xefU
#define FLOW_MESSAGE 0x51U
#define FLOW_HEADER_BYTES 6U
#define FLOW_PAYLOAD_BYTES 20U
#define FLOW_STATUS_GOOD 1U

_Static_assert(FLOW_FRAME_BYTES == FLOW_HEADER_BYTES + FLOW_PAYLOAD_BYTES + 1U, "frame size");

FlowResult Flow_Init(FlowReceiver *rx, uint32_t frame_timeout_us)
{
    if (!rx) return FLOW_INVALID;
    *rx = (FlowReceiver){.frame_timeout_us = frame_timeout_us};
    return frame_timeout_us ? FLOW_OK : FLOW_INVALID;
}

static float Flow_ReadRate(const uint8_t *p)
{
    int32_t raw = Wire_ReadU16(p);
    if (raw > INT16_MAX) raw -= 65536;
    /* cm/s normalized to one metre, equivalent to small-angle rad/s. */
    return (float)raw * 0.01f;
}

static FlowResult Flow_Decode(FlowReceiver *rx)
{
    const uint8_t *b = rx->bytes;
    const uint8_t *p = b + FLOW_HEADER_BYTES;
    uint32_t sensor_ms = Wire_ReadU32(p);
    if (rx->have_frame) {
        const FlowFrame *last = &rx->latest;
        if (b[1] != last->device_id || b[2] != last->system_id) return FLOW_SOURCE;
        uint8_t step = (uint8_t)(b[4] - last->sequence);
        uint32_t elapsed = sensor_ms - last->sensor_ms;
        if (!step || step >= 0x80U || !elapsed || elapsed >= 0x80000000U ||
            rx->last_byte_us <= last->received_us) return FLOW_ORDER;
    }
    rx->latest = (FlowFrame){
        .received_us = rx->last_byte_us, .sensor_ms = sensor_ms,
        .device_id = b[1], .system_id = b[2], .sequence = b[4],
        .range_m = (float)Wire_ReadU32(p + 4) / 1000.0f,
        .strength = p[8], .precision = p[9], .tof_status = p[10],
        .flow_rad_s = {Flow_ReadRate(p + 12), Flow_ReadRate(p + 14)},
        .quality = p[16], .flow_status = p[17]
    };
    rx->have_frame = true;
    return FLOW_OK;
}

/* Retain a possible overlapping header after corruption. Keep the original
 * start time as a conservative bound on the recovered frame's duration. */
static void Flow_Resync(FlowReceiver *rx)
{
    size_t i = 1;
    while (i < rx->used && rx->bytes[i] != FLOW_SYNC) ++i;
    rx->used -= (uint8_t)i;
    if (rx->used) memmove(rx->bytes, rx->bytes + i, rx->used);
}

FlowResult Flow_PushByte(FlowReceiver *rx, uint8_t byte, uint64_t received_us)
{
    if (!rx || !rx->frame_timeout_us || rx->used >= FLOW_FRAME_BYTES) return FLOW_INVALID;
    if (received_us < rx->last_byte_us) {
        rx->used = 0;
        return FLOW_ORDER;
    }
    rx->last_byte_us = received_us;
    FlowResult result = FLOW_WAIT;
    if (rx->used && received_us - rx->started_us > rx->frame_timeout_us) {
        rx->used = 0;
        result = FLOW_TIMEOUT;
    }
    if (!rx->used) {
        if (byte != FLOW_SYNC) return result;
        rx->started_us = received_us;
    }
    rx->bytes[rx->used++] = byte;
    while (rx->used) {
        if ((rx->used >= 4U && rx->bytes[3] != FLOW_MESSAGE) ||
            (rx->used >= FLOW_HEADER_BYTES && rx->bytes[5] != FLOW_PAYLOAD_BYTES)) {
            if (result == FLOW_WAIT) result = FLOW_FORMAT;
            Flow_Resync(rx);
            continue;
        }
        if (rx->used < FLOW_FRAME_BYTES) break;
        uint8_t sum = 0;
        for (size_t i = 0; i < FLOW_FRAME_BYTES - 1U; ++i) sum += rx->bytes[i];
        if (sum == rx->bytes[FLOW_FRAME_BYTES - 1U]) {
            rx->used = 0;
            return Flow_Decode(rx);
        }
        result = FLOW_CHECKSUM;
        Flow_Resync(rx);
    }
    return result;
}

static bool Flow_IsCalibrated(const FlowCalibration *c)
{
    if (!c || !c->max_age_us || !c->min_quality ||
        !(c->min_range_m > 0.0f && c->min_range_m <= c->min_flow_range_m &&
          c->min_flow_range_m < c->max_range_m && isfinite(c->max_range_m)) ||
        !(c->max_rate_rad_s > 0.0f && isfinite(c->max_rate_rad_s)) ||
        !(c->range_variance_m2 > 0.0f && isfinite(c->range_variance_m2)) ||
        !(c->flow_variance_rad2_s2 > 0.0f && isfinite(c->flow_variance_rad2_s2))) return false;
    for (unsigned i = 0; i < 3; ++i)
        if (!isfinite(c->lever_arm_flu_m[i])) return false;
    int x = c->axes[0], y = c->axes[1];
    if (x < 0) x = -x;
    if (y < 0) y = -y;
    return (!x && !y) || (x == 1 && y == 2) || (x == 2 && y == 1);
}

FlowResult Flow_MakeObservations(const FlowReceiver *rx, const FlowCalibration *cal,
                                 uint64_t sample_us, uint64_t now_us, FlowObservations *out)
{
    if (!out) return FLOW_INVALID;
    *out = (FlowObservations){0};
    if (!rx || !rx->frame_timeout_us || !Flow_IsCalibrated(cal)) return FLOW_INVALID;
    if (!rx->have_frame) return FLOW_WAIT;
    const FlowFrame *f = &rx->latest;
    if (!sample_us || sample_us > f->received_us || rx->last_byte_us > now_us) return FLOW_ORDER;
    if (now_us - sample_us >= cal->max_age_us) return FLOW_TIMEOUT;
    SensorObservation *range = &out->range, *flow = &out->flow;
    range->kind = OBS_TOF_SLANT_RANGE;
    range->frame = OBS_FRAME_SENSOR;
    range->sample_us = flow->sample_us = sample_us;
    range->received_us = flow->received_us = f->received_us;
    memcpy(range->lever_arm_flu_m, cal->lever_arm_flu_m, sizeof(cal->lever_arm_flu_m));
    memcpy(flow->lever_arm_flu_m, cal->lever_arm_flu_m, sizeof(cal->lever_arm_flu_m));
    range->variance[0] = cal->range_variance_m2;
    range->valid = f->tof_status == FLOW_STATUS_GOOD &&
                   f->range_m >= cal->min_range_m && f->range_m <= cal->max_range_m;
    if (range->valid) range->value[0] = f->range_m;
    flow->kind = OBS_OPTICAL_FLOW;
    flow->frame = OBS_FRAME_FLU;
    flow->variance[0] = flow->variance[1] = cal->flow_variance_rad2_s2;
    float x = f->flow_rad_s[0], y = f->flow_rad_s[1];
    /* Local policy requires in-range ToF for scale and a known mounting map.
     * This is still uncompensated optical motion, never position or velocity. */
    flow->valid = range->valid && f->range_m >= cal->min_flow_range_m && cal->axes[0] &&
                  f->flow_status == FLOW_STATUS_GOOD && f->quality >= cal->min_quality &&
                  isfinite(x) && isfinite(y) && x*x + y*y <= cal->max_rate_rad_s * cal->max_rate_rad_s;
    if (flow->valid) {
        for (unsigned i = 0; i < 2; ++i) {
            int a = cal->axes[i];
            float value = (a == 1 || a == -1) ? x : y;
            flow->value[i] = a > 0 ? value : -value;
        }
    }
    return range->valid ? FLOW_OK : FLOW_UNUSABLE;
}
