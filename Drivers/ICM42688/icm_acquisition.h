#ifndef __ICM_ACQUISITION_H
#define __ICM_ACQUISITION_H

#include "icm42688.h"

/* Single acquisition task owns the device; ISR posts DRDY time and DMA
 * completion independently. poll() reads the BSP completion state without waiting. */
typedef enum { IMU_DMA_PENDING, IMU_DMA_DONE, IMU_DMA_ERROR } ImuDmaResult;
typedef struct {
    void *context;
    IcmSpiResult (*start)(void *ctx, uint8_t command, uint8_t *dst, size_t n);
    ImuDmaResult (*poll)(void *ctx);
    /* Return only after CS is released and DMA can no longer write dst. */
    void (*abort)(void *ctx);
} IcmDmaPort;
typedef struct {
    IcmDmaPort port;
    uint8_t burst[ICM_SENSOR_BURST_BYTES];
    uint64_t edge_us;
    bool busy, have_edge;
    uint32_t overruns, errors;
} IcmAcquisition;
IcmResult Icm_BeginAcquisition(IcmAcquisition *acq, const IcmDevice *device, uint64_t edge_us);
IcmResult Icm_FinishAcquisition(IcmAcquisition *acq, const IcmDevice *device,
                               uint64_t now_us, IcmSample *out);

typedef struct {
    /* Physical response envelope from the qualified device test procedure.
     * Values in sensor/board FLU order; all six axes must have explicit limits. */
    float min_response[6], max_response[6];
    uint32_t settle_us;
    uint16_t samples;
} IcmSelfTestConfig;
typedef enum { IMU_TEST_IDLE, IMU_TEST_BASELINE, IMU_TEST_SETTLE, IMU_TEST_EXCITED,
               IMU_TEST_PASSED, IMU_TEST_FAILED } IcmSelfTestStage;
typedef struct {
    IcmSelfTestConfig config;
    IcmSelfTestStage stage;
    uint16_t count;
    float mean[2][6], response[6];
    uint64_t stimulus_us, last_us;
    bool have_time;
} IcmSelfTest;
/* Exclusive bench/boot operation. Stop normal consumers and FIFO/DMA first.
 * Each Step consumes one unique DRDY edge and performs a bounded sensor burst. */
IcmResult Icm_StartSelfTest(IcmSelfTest *test, IcmDevice *device, const IcmSelfTestConfig *config);
IcmResult Icm_StepSelfTest(IcmSelfTest *test, IcmDevice *device, uint64_t edge_us, uint64_t now_us);
void Icm_AbortSelfTest(IcmSelfTest *test, IcmDevice *device);

#endif
