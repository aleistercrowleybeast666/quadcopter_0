#ifndef __IMU_FILTER_H
#define __IMU_FILTER_H

#include "attitude.h"

typedef struct {
    uint32_t period_us, tolerance_us;
    uint16_t samples_per_output, count;
    uint64_t first_us, last_us;
    bool have_time;
    NanoVector3 gyro_sum, accel_sum;
} ImuFilter;
typedef enum { IMU_FILTER_OK, IMU_FILTER_WAIT, IMU_FILTER_INVALID, IMU_FILTER_GAP } ImuFilterResult;

ImuFilterResult ImuFilter_Init(ImuFilter *filter, uint32_t input_hz, uint32_t output_hz,
                               uint32_t tolerance_us);
/* Average complete windows of timestamped, equispaced FLU samples. Hardware LPF
 * bandwidth must be chosen for the output Nyquist rate before decimation. */
ImuFilterResult ImuFilter_Update(ImuFilter *filter, const FlightImuSample *sample, FlightImuSample *out);

#endif
