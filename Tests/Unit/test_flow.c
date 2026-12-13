#include "flow.h"
#include "wire.h"
#include <assert.h>
#include <math.h>
#include <string.h>

/* Independently packed synthetic 0x51 frame, including checksum. */
static const uint8_t reference[FLOW_FRAME_BYTES] = {
    239,15,0,81,255,20,248,255,255,255,176,4,0,0,108,4,1,0,133,255,45,0,70,1,0,0,116
};
static const FlowCalibration calibration = {
    .max_age_us = 60000, .min_range_m = 0.02f, .max_range_m = 2.5f, .min_flow_range_m = 0.08f,
    .max_rate_rad_s = 7.0f, .range_variance_m2 = 0.0004f, .flow_variance_rad2_s2 = 0.01f,
    .lever_arm_flu_m = {0.012f, -0.002f, -0.01f}, .min_quality = 60, .axes = {-2, 1}
};

static void Frame_Checksum(uint8_t *b)
{
    uint32_t sum = 0;
    for (size_t i = 0; i < FLOW_FRAME_BYTES - 1U; ++i) sum += b[i];
    b[FLOW_FRAME_BYTES - 1U] = (uint8_t)sum;
}

static FlowResult Frame_Feed(FlowReceiver *rx, const uint8_t *b, uint64_t end_us)
{
    FlowResult result = FLOW_WAIT;
    for (size_t i = 0; i < FLOW_FRAME_BYTES; ++i) {
        result = Flow_PushByte(rx, b[i], end_us - 87U * (FLOW_FRAME_BYTES - 1U - i));
        if (i + 1U < FLOW_FRAME_BYTES) assert(result != FLOW_OK);
    }
    return result;
}

static void Test_FlowTiming(void)
{
    FlowReceiver rx = {0};
    FlowObservations obs;
    assert(Flow_Init(NULL, 6000) == FLOW_INVALID);
    assert(Flow_Init(&rx, 0) == FLOW_INVALID);
    assert(Flow_PushByte(&rx, 0, 0) == FLOW_INVALID);
    assert(Flow_Init(&rx, 6000) == FLOW_OK);
    assert(Flow_MakeObservations(&rx, &calibration, 0, 0, &obs) == FLOW_WAIT);
    assert(Frame_Feed(&rx, reference, 10000) == FLOW_OK);
    assert(rx.latest.sensor_ms == 0xfffffff8U && rx.latest.received_us == 10000);
    assert(rx.latest.quality == 70 && rx.latest.strength == 108 && rx.latest.precision == 4);
    assert(Flow_MakeObservations(&rx, &calibration, 7000, 12000, &obs) == FLOW_OK);
    assert(obs.range.valid && obs.flow.valid);
    assert(obs.range.kind == OBS_TOF_SLANT_RANGE && obs.range.frame == OBS_FRAME_SENSOR);
    assert(obs.flow.kind == OBS_OPTICAL_FLOW && obs.flow.frame == OBS_FRAME_FLU);
    assert(obs.flow.sample_us == 7000 && obs.range.received_us == 10000);
    assert(obs.flow.lever_arm_flu_m[0] == 0.012f && obs.range.variance[0] == 0.0004f);
    assert(fabsf(obs.range.value[0] - 1.2f) < 1e-6f);
    assert(fabsf(obs.flow.value[0] + 0.45f) < 1e-6f);
    assert(fabsf(obs.flow.value[1] + 1.23f) < 1e-6f);
    assert(Flow_MakeObservations(&rx, &calibration, 7000, 67000, &obs) == FLOW_TIMEOUT);
    assert(!obs.flow.valid && !obs.range.valid);
    assert(Flow_MakeObservations(&rx, &calibration, 0, 12000, &obs) == FLOW_ORDER);
    assert(Flow_MakeObservations(&rx, &calibration, 10001, 12000, &obs) == FLOW_ORDER);
    assert(Flow_MakeObservations(&rx, &calibration, 7000, 9999, &obs) == FLOW_ORDER);
    assert(Frame_Feed(&rx, reference, 20000) == FLOW_ORDER);
    uint8_t frame[FLOW_FRAME_BYTES];
    memcpy(frame, reference, sizeof(frame));
    frame[4] = 0;
    Frame_Checksum(frame);
    assert(Frame_Feed(&rx, frame, 25000) == FLOW_ORDER); /* frozen sensor clock */
    Wire_WriteU32(frame + 6, 12);
    Frame_Checksum(frame);
    assert(Frame_Feed(&rx, frame, 30000) == FLOW_OK); /* sequence and sensor clock wrap */
    assert(Frame_Feed(&rx, reference, 40000) == FLOW_ORDER);
    frame[2]++;
    frame[4]++;
    Wire_WriteU32(frame + 6, 32);
    Frame_Checksum(frame);
    assert(Frame_Feed(&rx, frame, 50000) == FLOW_SOURCE);
    assert(rx.latest.received_us == 30000 && rx.latest.sequence == 0);
    assert(Flow_PushByte(&rx, 0xef, 49999) == FLOW_ORDER);
}

static void Test_FlowRecovery(void)
{
    FlowReceiver rx;
    uint8_t frame[FLOW_FRAME_BYTES];
    memcpy(frame, reference, sizeof(frame));
    assert(Flow_Init(&rx, 6000) == FLOW_OK);
    assert(Flow_PushByte(&rx, 0x23, 100) == FLOW_WAIT);
    for (unsigned i = 0; i < 5; ++i) assert(Flow_PushByte(&rx, frame[i], 200) == FLOW_WAIT);
    assert(Flow_PushByte(&rx, 255, 200) == FLOW_FORMAT);
    for (unsigned i = 0; i < 3; ++i) assert(Flow_PushByte(&rx, frame[i], 300) == FLOW_WAIT);
    assert(Flow_PushByte(&rx, 0x52, 300) == FLOW_FORMAT);
    frame[26] ^= 1;
    assert(Frame_Feed(&rx, frame, 4000) == FLOW_CHECKSUM && !rx.have_frame);
    assert(Flow_PushByte(&rx, 0xef, 5000) == FLOW_WAIT);
    assert(Flow_PushByte(&rx, 0xef, 12000) == FLOW_TIMEOUT);
    for (unsigned i = 1; i < FLOW_FRAME_BYTES - 1U; ++i)
        assert(Flow_PushByte(&rx, reference[i], 12000) == FLOW_WAIT);
    assert(Flow_PushByte(&rx, reference[26], 12000) == FLOW_OK);
    assert(Flow_Init(&rx, 6000) == FLOW_OK);
    /* Truncated payload immediately followed by an intact frame. */
    for (unsigned i = 0; i < 15; ++i) assert(Flow_PushByte(&rx, frame[i], 16000) == FLOW_WAIT);
    assert(Frame_Feed(&rx, reference, 20000) == FLOW_OK);
    assert(Flow_Init(&rx, 6000) == FLOW_OK);
    frame[8] = 0xef; /* A sync octet in the payload must not trigger a reset. */
    Frame_Checksum(frame);
    assert(Frame_Feed(&rx, frame, 25000) == FLOW_OK);
    frame[26] ^= 1;
    assert(Frame_Feed(&rx, frame, 30000) == FLOW_CHECKSUM);
    assert(rx.latest.received_us == 25000);
}

static void Test_FlowQuality(void)
{
    FlowReceiver rx;
    FlowObservations obs;
    FlowCalibration c = calibration;
    assert(Flow_Init(&rx, 6000) == FLOW_OK);
    assert(Frame_Feed(&rx, reference, 10000) == FLOW_OK);
    c.axes[0] = c.axes[1] = 0;
    assert(Flow_MakeObservations(&rx, &c, 7000, 12000, &obs) == FLOW_OK);
    assert(obs.range.valid && !obs.flow.valid);
    c.axes[0] = c.axes[1] = 1;
    assert(Flow_MakeObservations(&rx, &c, 7000, 12000, &obs) == FLOW_INVALID);
    c = calibration;
    c.lever_arm_flu_m[1] = NAN;
    assert(Flow_MakeObservations(&rx, &c, 7000, 12000, &obs) == FLOW_INVALID);
    assert(!obs.flow.valid && !obs.range.valid);
    for (unsigned i = 0; i < 7; ++i) {
        uint8_t frame[FLOW_FRAME_BYTES];
        memcpy(frame, reference, sizeof(frame));
        frame[4] = (uint8_t)i;
        Wire_WriteU32(frame + 6, 12 + 20*i);
        switch (i) {
        case 0: frame[22] = 59; break;               /* weak flow */
        case 1: frame[23] = 0; break;                /* bad flow status */
        case 2: Wire_WriteU32(frame + 10, 79); break; /* too close */
        case 3: Wire_WriteU16(frame + 18, 0x8000); break;
        case 4: frame[16] = 0; break;                /* bad ToF status */
        case 5: Wire_WriteU32(frame + 10, 0); break;
        case 6: Wire_WriteU32(frame + 10, 2501); break;
        }
        Frame_Checksum(frame);
        uint64_t received = 30000 + 20000*i;
        assert(Frame_Feed(&rx, frame, received) == FLOW_OK);
        FlowResult result = Flow_MakeObservations(&rx, &calibration, received - 3000, received, &obs);
        assert(result == (i < 4 ? FLOW_OK : FLOW_UNUSABLE));
        assert(obs.range.valid == (i < 4) && !obs.flow.valid);
    }
}

int main(void)
{
    Test_FlowTiming();
    Test_FlowRecovery();
    Test_FlowQuality();
    return 0;
}
