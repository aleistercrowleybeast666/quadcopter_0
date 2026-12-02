#include "icm42688.h"
#include "icm_acquisition.h"
#include "imu_filter.h"
#include <assert.h>
#include <math.h>
#include <string.h>

typedef struct { uint8_t regs[128], fifo[16]; bool fail; } MockImu;
typedef struct { uint8_t *dst; ImuDmaResult status; bool aborted; } MockDma;

static IcmSpiResult Mock_Start(void *ctx, uint8_t command, uint8_t *dst, size_t n)
{
    MockDma *dma = ctx;
    assert(command==ICM_SENSOR_BURST_COMMAND && n==14);
    dma->dst=dst;
    return ICM_SPI_OK;
}
static ImuDmaResult Mock_Poll(void *ctx) { return ((MockDma *)ctx)->status; }
static void Mock_Abort(void *ctx) { ((MockDma *)ctx)->aborted=true; }

static IcmSpiResult Mock_Transfer(void *ctx, uint8_t command, const uint8_t *tx, uint8_t *rx, size_t n)
{
    MockImu *mock = ctx;
    unsigned reg = command & 0x7fU;
    if (mock->fail || n > sizeof(mock->regs) - reg) return ICM_SPI_TIMEOUT;
    if (command & 0x80) memcpy(rx, reg == 0x30 ? mock->fifo : mock->regs + reg, n);
    else memcpy(mock->regs + reg, tx, n);
    return ICM_SPI_OK;
}

int main(void)
{
    IcmDevice dev = {0};
    IcmConfig cfg = {.rate_hz=2000,.filter_code=3,.axes={-2,1,3},.fifo=true};
    MockImu m = {0};
    assert(!Board_IsRotationValid((int8_t[]){1,2,-3}));
    assert(!Board_IsRotationValid((int8_t[]){1,1,3}));
    assert(Icm_Start(&dev,&cfg,Mock_Transfer,&m,100) == ICM_WRONG_ID);
    m.regs[0x75] = 0x47;
    assert(Icm_Start(&dev,&cfg,Mock_Transfer,&m,100) == ICM_WAIT);
    assert(Icm_PollInit(&dev,1099) == ICM_WAIT && !m.regs[0x4e]);
    assert(Icm_PollInit(&dev,1100) == ICM_WAIT && m.regs[0x4e] == 15);
    assert(m.regs[0x4f] == 5 && m.regs[0x50] == 5 && m.regs[0x52] == 0x33);
    assert(Icm_PollInit(&dev,46099) == ICM_WAIT);
    assert(Icm_PollInit(&dev,46100) == ICM_OK && m.regs[0x16] == 0x40);
    uint8_t raw[14] = {0,0, 0,0, 0x08,0, 0,0, 0,0, 0x40,0, 0,0};
    IcmSample sample;
    assert(Icm_DecodeBurst(&dev,raw,14,47000,47020,&sample) == ICM_OK);
    assert(sample.valid && sample.has_host_sample_time && sample.sample_us == 47000);
    assert(fabsf(sample.accel_m_s2[0]+9.80665f) < 0.0001f);
    assert(fabsf(sample.gyro_rad_s[0]+17.453293f) < 0.0001f);
    assert(sample.temperature_c == 25.0f);
    assert(Icm_DecodeBurst(&dev,raw,14,47000,47500,&sample) == ICM_BAD_SAMPLE && !sample.valid);
    raw[8]=0x80;
    assert(Icm_DecodeBurst(&dev,raw,14,47000,47001,&sample) == ICM_BAD_SAMPLE && !sample.valid);
    assert(Icm_ReadFifo(&dev,48000,&sample) == ICM_WAIT);
    m.regs[0x2f]=16; m.fifo[0]=0x68; m.fifo[14]=0x12; m.fifo[15]=0x34;
    assert(Icm_ReadFifo(&dev,48000,&sample) == ICM_OK && sample.valid &&
           sample.sensor_ticks == 0x1234 && !sample.has_host_sample_time);
    m.fifo[0]=0x80;
    assert(Icm_ReadFifo(&dev,48000,&sample) == ICM_BAD_SAMPLE && !sample.valid);
    m.fail=true;
    assert(Icm_ReadFifo(&dev,48000,&sample)==ICM_BUS_ERROR && dev.state==ICM_FAILED);
    m.fail=false;
    assert(Icm_Start(&dev,&cfg,Mock_Transfer,&m,48000) == ICM_WAIT);
    cfg.axes[0]=0;
    assert(Icm_Start(&dev,&cfg,Mock_Transfer,&m,48000) == ICM_BAD_CONFIG);
    cfg.axes[0]=-2; cfg.fifo=false;
    assert(Icm_Start(&dev,&cfg,Mock_Transfer,&m,50000)==ICM_WAIT);
    assert(Icm_PollInit(&dev,51000)==ICM_WAIT && Icm_PollInit(&dev,96000)==ICM_OK);
    MockDma dma={0};
    IcmAcquisition acq={.port={&dma,Mock_Start,Mock_Poll,Mock_Abort}};
    assert(Icm_BeginAcquisition(&acq,&dev,97000)==ICM_OK && dma.dst!=NULL);
    assert(Icm_BeginAcquisition(&acq,&dev,97001)==ICM_WAIT && acq.overruns==1);
    assert(Icm_FinishAcquisition(&acq,&dev,97010,&sample)==ICM_WAIT && !sample.valid);
    dma.status=IMU_DMA_DONE;
    assert(Icm_FinishAcquisition(&acq,&dev,97015,&sample)==ICM_OK && sample.valid);
    assert(Icm_BeginAcquisition(&acq,&dev,97000)==ICM_BAD_SAMPLE);
    assert(Icm_BeginAcquisition(&acq,&dev,97500)==ICM_OK);
    dma.status=IMU_DMA_PENDING;
    assert(Icm_FinishAcquisition(&acq,&dev,98000,&sample)==ICM_BAD_SAMPLE && dma.aborted && !sample.valid);

    IcmSelfTestConfig limits={.settle_us=500,.samples=2};
    for (unsigned i=0;i<6;++i) { limits.min_response[i]=0.005f; limits.max_response[i]=2.0f; }
    IcmSelfTest t={0};
    assert(Icm_StartSelfTest(&t,&dev,&limits)==ICM_WAIT && dev.state==ICM_TESTING);
    assert(Icm_BeginAcquisition(&acq,&dev,98000)==ICM_NOT_READY);
    assert(Icm_StepSelfTest(&t,&dev,98000,98001)==ICM_WAIT);
    assert(Icm_StepSelfTest(&t,&dev,98500,98501)==ICM_WAIT && m.regs[0x70]==0x7f);
    assert(Icm_StepSelfTest(&t,&dev,99000,99001)==ICM_WAIT && t.count==0);
    for (unsigned i=0;i<6;++i) m.regs[0x20+2*i]=50;
    assert(Icm_StepSelfTest(&t,&dev,99500,99501)==ICM_WAIT);
    assert(Icm_StepSelfTest(&t,&dev,100000,100001)==ICM_OK && t.stage==IMU_TEST_PASSED);
    assert(dev.state==ICM_OFF && m.regs[0x70]==0);
    ImuFilter filter;
    assert(ImuFilter_Init(&filter,2000,1000,25)==IMU_FILTER_OK);
    FlightImuSample in={.sample_us=1000,.valid=true,.gyro_rad_s.x=1}, filtered;
    assert(ImuFilter_Update(&filter,&in,&filtered)==IMU_FILTER_WAIT && !filtered.valid);
    in.sample_us=1500; in.gyro_rad_s.x=3;
    assert(ImuFilter_Update(&filter,&in,&filtered)==IMU_FILTER_OK && filtered.gyro_rad_s.x==2);
    assert(filtered.sample_us==1250 && filtered.valid);
    in.sample_us=2500;
    assert(ImuFilter_Update(&filter,&in,&filtered)==IMU_FILTER_GAP && !filtered.valid);
    return 0;
}
