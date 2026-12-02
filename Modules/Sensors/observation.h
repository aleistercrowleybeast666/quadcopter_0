#ifndef __OBSERVATION_H
#define __OBSERVATION_H

#include <stdbool.h>
#include <stdint.h>

/* Extension ingress. Adapter aligns clocks and converts units before publishing. */
typedef enum {
    OBS_BARO_HEIGHT, OBS_TOF_SLANT_RANGE, OBS_MAG_FIELD, OBS_OPTICAL_FLOW,
    OBS_VISUAL_POSITION, OBS_VISUAL_VELOCITY, OBS_VISUAL_ATTITUDE,
    OBS_GNSS_POSITION, OBS_GNSS_VELOCITY
} ObservationKind;
typedef enum { OBS_FRAME_SENSOR, OBS_FRAME_FLU, OBS_FRAME_ENU } ObservationFrame;
typedef struct {
    uint64_t sample_us, received_us;
    ObservationKind kind;
    ObservationFrame frame;
    /* m, m/s, T, optical angular velocity rad/s or Hamilton wxyz. */
    float value[4], variance[3], lever_arm_flu_m[3];
    bool valid;
} SensorObservation;

#endif
