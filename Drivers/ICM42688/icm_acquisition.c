#include "icm_acquisition.h"
#include <math.h>

#define ICM_REG_SELF_TEST 0x70U
#define ICM_ALL_AXIS_STIMULUS 0x7FU

IcmResult Icm_BeginAcquisition(IcmAcquisition *acq, const IcmDevice *device, uint64_t edge_us)
{
    if (!acq || !device || !acq->port.start || !acq->port.poll || !acq->port.abort) return ICM_INVALID;
    if (device->state != ICM_RUNNING) return ICM_NOT_READY;
    if (acq->busy) { ++acq->overruns; return ICM_WAIT; }
    if (acq->have_edge && edge_us <= acq->edge_us) return ICM_BAD_SAMPLE;
    acq->edge_us = edge_us;
    acq->have_edge = true;
    if (acq->port.start(acq->port.context, ICM_SENSOR_BURST_COMMAND,
                        acq->burst, sizeof(acq->burst)) != ICM_SPI_OK) {
        acq->port.abort(acq->port.context);
        ++acq->errors;
        return ICM_BUS_ERROR;
    }
    acq->busy = true;
    return ICM_OK;
}

IcmResult Icm_FinishAcquisition(IcmAcquisition *acq, const IcmDevice *device,
                               uint64_t now_us, IcmSample *out)
{
    if (!out) return ICM_INVALID;
    *out = (IcmSample){0};
    if (!acq || !device || !acq->busy) return ICM_NOT_READY;
    ImuDmaResult result = acq->port.poll(acq->port.context);
    if (device->state != ICM_RUNNING || now_us < acq->edge_us ||
        now_us - acq->edge_us >= 1000000U / device->config.rate_hz || result == IMU_DMA_ERROR) {
        acq->port.abort(acq->port.context);
        acq->busy = false;
        ++acq->errors;
        return result == IMU_DMA_ERROR ? ICM_BUS_ERROR : ICM_BAD_SAMPLE;
    }
    if (result == IMU_DMA_PENDING) return ICM_WAIT;
    acq->busy = false;
    return Icm_DecodeBurst(device, acq->burst, sizeof(acq->burst), acq->edge_us, now_us, out);
}

static bool Icm_SetStimulus(IcmDevice *device, uint8_t stimulus)
{
    return device->transfer(device->context, ICM_REG_SELF_TEST, &stimulus, NULL, 1) == ICM_SPI_OK;
}

void Icm_AbortSelfTest(IcmSelfTest *test, IcmDevice *device)
{
    if (test) test->stage = IMU_TEST_FAILED;
    if (device && device->transfer) {
        (void)Icm_SetStimulus(device, 0);
        device->state = ICM_FAILED;
    }
}

IcmResult Icm_StartSelfTest(IcmSelfTest *t, IcmDevice *device, const IcmSelfTestConfig *c)
{
    if (!t || !device || !c || !c->settle_us || c->samples < 2) return ICM_INVALID;
    if (device->state != ICM_RUNNING || device->config.fifo) return ICM_NOT_READY;
    for (unsigned i = 0; i < 6; ++i)
        if (!isfinite(c->min_response[i]) || c->min_response[i] <= 0.0f ||
            !isfinite(c->max_response[i]) || c->max_response[i] <= c->min_response[i]) return ICM_BAD_CONFIG;
    if (!Icm_SetStimulus(device, 0)) { Icm_AbortSelfTest(t, device); return ICM_BUS_ERROR; }
    *t = (IcmSelfTest){.config=*c,.stage=IMU_TEST_BASELINE};
    device->state = ICM_TESTING;
    return ICM_WAIT;
}

IcmResult Icm_StepSelfTest(IcmSelfTest *t, IcmDevice *dev, uint64_t edge_us, uint64_t now_us)
{
    if (!t || !dev || dev->state != ICM_TESTING) return ICM_NOT_READY;
    if (now_us < edge_us || (t->have_time && edge_us <= t->last_us)) {
        Icm_AbortSelfTest(t, dev); return ICM_BAD_SAMPLE;
    }
    t->have_time = true; t->last_us = edge_us;
    if (t->stage == IMU_TEST_SETTLE) {
        if (edge_us < t->stimulus_us || edge_us - t->stimulus_us < t->config.settle_us) return ICM_WAIT;
        t->stage = IMU_TEST_EXCITED;
    }
    /* Decode through a local view: the published device remains ICM_TESTING. */
    IcmDevice view = *dev;
    view.state = ICM_RUNNING;
    uint8_t data[ICM_SENSOR_BURST_BYTES];
    IcmSample sample;
    if (dev->transfer(dev->context, ICM_SENSOR_BURST_COMMAND, NULL, data, sizeof(data)) != ICM_SPI_OK) {
        Icm_AbortSelfTest(t, dev); return ICM_BUS_ERROR;
    }
    if (Icm_DecodeBurst(&view, data, sizeof(data), edge_us, now_us, &sample) != ICM_OK) {
        Icm_AbortSelfTest(t, dev); return ICM_BAD_SAMPLE;
    }
    unsigned phase = t->stage == IMU_TEST_EXCITED ? 1U : 0U;
    ++t->count;
    for (unsigned i = 0; i < 6; ++i) {
        float value = i < 3 ? sample.accel_m_s2[i] : sample.gyro_rad_s[i-3];
        t->mean[phase][i] += (value - t->mean[phase][i]) / (float)t->count;
    }
    if (t->count < t->config.samples) return ICM_WAIT;
    t->count = 0;
    if (!phase) {
        if (!Icm_SetStimulus(dev, ICM_ALL_AXIS_STIMULUS)) { Icm_AbortSelfTest(t,dev); return ICM_BUS_ERROR; }
        t->stage = IMU_TEST_SETTLE; t->stimulus_us = now_us;
        return ICM_WAIT;
    }
    if (!Icm_SetStimulus(dev, 0)) { Icm_AbortSelfTest(t,dev); return ICM_BUS_ERROR; }
    bool pass = true;
    for (unsigned i = 0; i < 6; ++i) {
        t->response[i] = fabsf(t->mean[1][i] - t->mean[0][i]);
        pass &= t->response[i] >= t->config.min_response[i] && t->response[i] <= t->config.max_response[i];
    }
    t->stage = pass ? IMU_TEST_PASSED : IMU_TEST_FAILED;
    /* Always require normal soft reset and settling after stimulus. */
    dev->state = ICM_OFF;
    return pass ? ICM_OK : ICM_BAD_SAMPLE;
}
