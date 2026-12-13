#ifndef __FLOW_H
#define __FLOW_H

#include "observation.h"

#define FLOW_FRAME_BYTES 27U

typedef enum {
    FLOW_OK, FLOW_WAIT, FLOW_INVALID, FLOW_TIMEOUT, FLOW_FORMAT,
    FLOW_CHECKSUM, FLOW_ORDER, FLOW_SOURCE, FLOW_UNUSABLE
} FlowResult;

/* Raw sensor axes. A complete frame may still contain two unusable readings. */
typedef struct {
    uint64_t received_us;
    uint32_t sensor_ms;
    uint8_t sequence, device_id, system_id;
    uint8_t strength, precision, tof_status, quality, flow_status;
    float range_m, flow_rad_s[2];
} FlowFrame;

typedef struct {
    FlowFrame latest;
    uint64_t started_us, last_byte_us;
    uint32_t frame_timeout_us;
    uint8_t bytes[FLOW_FRAME_BYTES], used;
    bool have_frame;
} FlowReceiver;

typedef struct {
    uint32_t max_age_us;
    float min_range_m, max_range_m, min_flow_range_m;
    float max_rate_rad_s, range_variance_m2, flow_variance_rad2_s2;
    float lever_arm_flu_m[3];
    uint8_t min_quality;
    /* Measured map to forward and left. +/-1 means +/-X, +/-2 means +/-Y.
     * Leave both zero until confirmed. Range can still be used independently. */
    int8_t axes[2];
} FlowCalibration;

typedef struct {
    SensorObservation range, flow;
} FlowObservations;

/* Single owner. The first complete packet binds the source until reinitialization. */
FlowResult Flow_Init(FlowReceiver *rx, uint32_t frame_timeout_us);
/* FLOW_OK means rx->latest was replaced, not that navigation may use it. */
FlowResult Flow_PushByte(FlowReceiver *rx, uint8_t byte, uint64_t received_us);
/* Supply the estimated acquisition time of latest.sensor_ms in the host clock.
 * Pass zero if unsynchronized. On FLOW_OK check both valid flags separately. */
FlowResult Flow_MakeObservations(const FlowReceiver *rx, const FlowCalibration *cal,
                                 uint64_t sample_us, uint64_t now_us, FlowObservations *out);

#endif
