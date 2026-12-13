#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/printk.h>
#include <errno.h>
#include <string.h>
#include "attitude.h"
#include "bmp390.h"
#include "flow.h"
#include "icm42688.h"

/* R1 bench only. No PWM driver, arming commands, FPV power or radio TX. */
BUILD_ASSERT(!IS_ENABLED(CONFIG_PWM) && !DT_NODE_HAS_STATUS(DT_NODELABEL(timers4), okay));
BUILD_ASSERT(!IS_ENABLED(CONFIG_SENSOR), "One owner per SPI device");
BUILD_ASSERT(!IS_ENABLED(CONFIG_USB_DEVICE_DRIVER), "Keep STM32G4 dead battery pulls off");
enum {
    R1_FLOW_FRAME_US = 6000, R1_FLOW_REBIND_US = 500000,
    R1_BARO_POLL_US = 15000, R1_BARO_SETUP_MS = 5, R1_AUX_FRESH_US = 150000
};
#define R1_INHIBIT_PIN(node, prop, i) GPIO_DT_SPEC_GET_BY_IDX(node, prop, i),
static const struct gpio_dt_spec inhibit[] = {
    DT_FOREACH_PROP_ELEM(DT_PATH(zephyr_user), inhibit_gpios, R1_INHIBIT_PIN)
};
BUILD_ASSERT(ARRAY_SIZE(inhibit) == 5);
static const struct gpio_dt_spec ready = GPIO_DT_SPEC_GET(DT_NODELABEL(imu), int_gpios);
static const struct device *const aux = DEVICE_DT_GET(DT_NODELABEL(usart1));

typedef enum { R1_GUARD_OK, R1_GUARD_FAULT } R1GuardResult;

static R1GuardResult R1_InhibitOutputs(void)
{
    R1GuardResult result = R1_GUARD_OK;
    for (size_t i = 0; i < ARRAY_SIZE(inhibit); ++i) {
        if (!gpio_is_ready_dt(&inhibit[i]) ||
            gpio_pin_configure_dt(&inhibit[i], GPIO_OUTPUT_LOW) != 0)
            result = R1_GUARD_FAULT;
    }
    return result;
}

static uint64_t R1_NowUs(void)
{
    return k_cyc_to_us_floor64(k_cycle_get_64());
}

/* One owner per bus. Keep descriptors and data alive after timeout. Never
 * resubmit on a failed bus while a late completion may still be pending. */
typedef struct {
    struct spi_dt_spec spec;
    struct spi_buf tx, rx;
    struct spi_buf_set writes, reads;
    uint8_t out[24], in[24];
    bool failed;
} R1Spi;
static R1Spi imu_bus = {.spec = SPI_DT_SPEC_GET(DT_NODELABEL(imu), SPI_WORD_SET(8))};
static R1Spi baro_bus = {.spec = SPI_DT_SPEC_GET(DT_NODELABEL(barometer), SPI_WORD_SET(8))};

static IcmSpiResult R1_Transfer(R1Spi *bus, uint8_t cmd, const uint8_t *tx,
                               uint8_t *rx, size_t length, size_t prefix)
{
    if (!bus || bus->failed || !length || (tx == NULL) == (rx == NULL) ||
        prefix > sizeof(bus->out) || length > sizeof(bus->out) - prefix ||
        !spi_is_ready_dt(&bus->spec)) return ICM_SPI_ERROR;
    memset(bus->out, 0, sizeof(bus->out));
    bus->out[0] = cmd;
    if (tx) memcpy(bus->out + prefix, tx, length);
    bus->tx = (struct spi_buf){.buf = bus->out, .len = prefix + length};
    bus->rx = (struct spi_buf){.buf = bus->in, .len = prefix + length};
    bus->writes = (struct spi_buf_set){.buffers = &bus->tx, .count = 1};
    bus->reads = (struct spi_buf_set){.buffers = &bus->rx, .count = 1};
    int rc = spi_transceive_dt(&bus->spec, &bus->writes, &bus->reads);
    if (rc != 0) {
        bus->failed = true;
        return rc == -ETIMEDOUT ? ICM_SPI_TIMEOUT : ICM_SPI_ERROR;
    }
    if (rx) memcpy(rx, bus->in + prefix, length);
    return ICM_SPI_OK;
}

static IcmSpiResult R1_TransferImu(void *context, uint8_t command, const uint8_t *tx,
                                   uint8_t *rx, size_t size)
{
    return R1_Transfer(context, command, tx, rx, size, 1);
}

static Bmp390Result R1_TransferBaro(void *context, uint8_t command, const uint8_t *tx,
                                   uint8_t *rx, size_t size)
{
    if (R1_Transfer(context, command, tx, rx, size, rx ? 2 : 1) != ICM_SPI_OK)
        return BMP390_BUS_ERROR;
    /* Allow mode transitions between setup writes, outside the IMU thread. */
    if (tx) k_msleep(R1_BARO_SETUP_MS);
    return BMP390_OK;
}

/* Axis signs and noise thresholds are placeholders for static bench tests.
 * Never publish them as calibrated FLU measurements. */
static const IcmConfig imu_profile = {.rate_hz = 1000, .filter_code = 3, .axes = {1, 2, 3}};
static const AttitudeConfig estimator = {
    .gravity_m_s2 = 9.80665f, .accel_reject_m_s2 = 2.0f,
    .static_gyro_max_rad_s = 0.08f, .static_accel_spread_m_s2 = 0.4f,
    .correction_kp = 2.0f, .bias_ki = 0.04f, .bias_limit_rad_s = 0.15f,
    .alignment_samples = 256, .max_gap_us = 1500
};

typedef struct {
    uint64_t time_us;
    atomic_val_t sequence;
} ImuEdge;
typedef struct {
    uint32_t count, rejected, timeouts, worst_us;
    IcmResult result;
    bool aligned;
    NanoQuaternion q;
} ImuReport;
K_MSGQ_DEFINE_STATIC_TYPE(imu_edges, ImuEdge, 1);
K_MSGQ_DEFINE_STATIC_TYPE(imu_reports, ImuReport, 2);
static struct gpio_callback drdy_callback;
static atomic_t edge_sequence, lost_edges;
static struct k_thread capture_thread;
static K_THREAD_STACK_DEFINE(capture_stack, 3072);

static void R1_OnDrdy(const struct device *port, struct gpio_callback *cb, gpio_port_pins_t pins)
{
    if (port != ready.port || cb != &drdy_callback || !(pins & BIT(ready.pin))) return;
    ImuEdge edge = {.time_us = R1_NowUs()};
    atomic_inc(&edge_sequence);
    edge.sequence = atomic_get(&edge_sequence);
    if (k_msgq_put(&imu_edges, &edge, K_NO_WAIT) != 0) atomic_inc(&lost_edges);
}

static IcmResult R1_StartImu(IcmDevice *device)
{
    if (!gpio_is_ready_dt(&ready) || gpio_pin_configure_dt(&ready, GPIO_INPUT) != 0)
        return ICM_NOT_READY;
    IcmResult result = Icm_Start(device, &imu_profile, R1_TransferImu, &imu_bus, R1_NowUs());
    while (result == ICM_WAIT) {
        k_msleep(2);
        result = Icm_PollInit(device, R1_NowUs());
    }
    if (result != ICM_OK) return result;
    gpio_init_callback(&drdy_callback, R1_OnDrdy, BIT(ready.pin));
    if (gpio_add_callback(ready.port, &drdy_callback) != 0 ||
        gpio_pin_interrupt_configure_dt(&ready, GPIO_INT_EDGE_TO_ACTIVE) != 0)
        return ICM_NOT_READY;
    return ICM_OK;
}

static IcmResult R1_ReadImu(const IcmDevice *device, const ImuEdge *edge, IcmSample *sample)
{
    uint8_t bytes[ICM_SENSOR_BURST_BYTES];
    if (atomic_get(&edge_sequence) != edge->sequence) return ICM_BAD_SAMPLE;
    if (R1_TransferImu(&imu_bus, ICM_SENSOR_BURST_COMMAND, NULL, bytes, sizeof(bytes)) != ICM_SPI_OK)
        return ICM_BUS_ERROR;
    /* A later edge invalidates the register-to-timestamp pairing. */
    uint64_t received_us = R1_NowUs();
    if (atomic_get(&edge_sequence) != edge->sequence) return ICM_BAD_SAMPLE;
    return Icm_DecodeBurst(device, bytes, sizeof(bytes), edge->time_us, received_us, sample);
}

static void R1_Capture(void *unused1, void *unused2, void *unused3)
{
    ARG_UNUSED(unused1);
    ARG_UNUSED(unused2);
    ARG_UNUSED(unused3);
    IcmDevice imu;
    AttitudeState state;
    Attitude_Reset(&state);
    ImuReport report = {.result = R1_StartImu(&imu)};
    if (report.result != ICM_OK) {
        (void)k_msgq_put(&imu_reports, &report, K_NO_WAIT);
        return;
    }
    uint64_t deadline = R1_NowUs() + USEC_PER_SEC;
    while (report.result == ICM_OK || report.result == ICM_BAD_SAMPLE ||
           report.result == ICM_WAIT) {
        ImuEdge edge;
        IcmSample sample;
        if (k_msgq_get(&imu_edges, &edge, K_MSEC(10)) != 0) {
            ++report.timeouts;
            report.result = ICM_WAIT;
            Attitude_Reset(&state);
        } else if ((report.result = R1_ReadImu(&imu, &edge, &sample)) != ICM_OK) {
            ++report.rejected;
            Attitude_Reset(&state);
        } else {
            ++report.count;
            const float *a = sample.accel_m_s2;
            const float *g = sample.gyro_rad_s;
            FlightImuSample input = {
                .sample_us = sample.sample_us, .valid = sample.valid,
                .gyro_rad_s = {g[0], g[1], g[2]}, .specific_force_m_s2 = {a[0], a[1], a[2]}
            };
            Attitude_Update(&state, &estimator, &input);
            uint32_t elapsed = (uint32_t)(R1_NowUs() - edge.time_us);
            report.worst_us = MAX(report.worst_us, elapsed);
        }
        if (R1_NowUs() >= deadline) {
            report.aligned = state.valid;
            report.q = state.q_nb;
            (void)k_msgq_put(&imu_reports, &report, K_NO_WAIT);
            report = (ImuReport){.result = report.result};
            deadline += USEC_PER_SEC;
        }
    }
    (void)gpio_pin_interrupt_configure_dt(&ready, GPIO_INT_DISABLE);
    (void)k_msgq_put(&imu_reports, &report, K_NO_WAIT);
}

typedef struct {
    uint64_t time_us;
    uint8_t value;
} AuxByte;
K_MSGQ_DEFINE_STATIC_TYPE(aux_rx, AuxByte, 512);
static atomic_t aux_losses;

static void R1_OnAux(const struct device *port, void *context)
{
    if (port != aux || context != &aux_rx) return;
    uart_irq_update(port);
    if (uart_err_check(port) > 0) {
        atomic_inc(&aux_losses);
    }
    if (!uart_irq_rx_ready(port)) return;
    AuxByte byte = {0};
    while (uart_fifo_read(port, &byte.value, 1) == 1) {
        byte.time_us = R1_NowUs();
        if (k_msgq_put(&aux_rx, &byte, K_NO_WAIT) != 0) atomic_inc(&aux_losses);
    }
}

static void R1_PrintImu(const ImuReport *r)
{
    printk("imu=%d n=%u reject=%u timeout=%u drop_total=%u worst_us=%u aligned=%d",
           r->result, r->count, r->rejected, r->timeouts,
           (unsigned)atomic_get(&lost_edges), r->worst_us, r->aligned);
    if (r->aligned) printk(" q1e4=%d,%d,%d,%d", (int)(r->q.w * 10000.0f),
        (int)(r->q.x * 10000.0f), (int)(r->q.y * 10000.0f), (int)(r->q.z * 10000.0f));
    printk("\n");
}

int main(void)
{
    if (R1_InhibitOutputs() != R1_GUARD_OK) {
        printk("STOP: output GPIO setup failed\n");
        return 1;
    }
    printk("Nano V1 R1 sensor bench, PWM + FPV off, axes uncalibrated\n");
    k_msleep(10);
    k_thread_create(&capture_thread, capture_stack, K_THREAD_STACK_SIZEOF(capture_stack),
                    R1_Capture, NULL, NULL, NULL, K_PRIO_PREEMPT(2), K_FP_REGS, K_NO_WAIT);
    Bmp390 baro;
    Bmp390Result start = Bmp390_Start(&baro, R1_TransferBaro, &baro_bus);
    FlowReceiver flow;
    Flow_Init(&flow, R1_FLOW_FRAME_US);
    bool listening = device_is_ready(aux) &&
                     uart_irq_callback_user_data_set(aux, R1_OnAux, &aux_rx) == 0;
    if (listening) uart_irq_rx_enable(aux);
    printk("bmp_start=%d aux_rx=%d\n", start, listening);

    uint64_t next_poll = 0, next_report = R1_NowUs() + USEC_PER_SEC;
    uint32_t frames = 0, bad = 0, pressures = 0;
    atomic_val_t previous_losses = 0;
    Bmp390Sample pressure = {0};
    uint64_t pressure_received = 0;
    while (true) {
        AuxByte byte;
        bool received = k_msgq_get(&aux_rx, &byte, K_MSEC(10)) == 0;
        atomic_val_t losses = atomic_get(&aux_losses);
        if (losses != previous_losses ||
            (flow.have_frame && R1_NowUs() - flow.latest.received_us >= R1_FLOW_REBIND_US)) {
            /* Loss, restart or extended silence breaks the old time/sequence domain. */
            previous_losses = losses;
            k_msgq_purge(&aux_rx);
            Flow_Init(&flow, R1_FLOW_FRAME_US);
        } else if (received) {
            FlowResult rc = Flow_PushByte(&flow, byte.value, byte.time_us);
            if (rc == FLOW_OK) ++frames;
            else if (rc != FLOW_WAIT) ++bad;
        }
        uint64_t now = R1_NowUs();
        if (now >= next_poll && start == BMP390_OK) {
            Bmp390Sample current;
            Bmp390Result rc = Bmp390_Read(&baro, &current);
            if (rc == BMP390_OK) {
                pressure = current;
                pressure_received = R1_NowUs();
                ++pressures;
            } else if (rc != BMP390_NOT_READY) {
                pressure.valid = false;
                if (rc == BMP390_BUS_ERROR) start = rc;
            }
            next_poll = now + R1_BARO_POLL_US;
        }
        ImuReport report;
        if (k_msgq_get(&imu_reports, &report, K_NO_WAIT) == 0) R1_PrintImu(&report);
        now = R1_NowUs();
        if (now < next_report) continue;
        next_report = now + USEC_PER_SEC;
        bool fresh = pressure.valid && now - pressure_received < R1_AUX_FRESH_US;
        printk("baro_n=%u pa=%d temp_c100=%d aux_n=%u bad=%u loss_total=%u", pressures,
               fresh ? (int)pressure.pressure_pa : 0, fresh ? (int)(pressure.temperature_c * 100) : 0,
               frames, bad, (unsigned)atomic_get(&aux_losses));
        const FlowFrame *f = &flow.latest;
        if (flow.have_frame && now - f->received_us < R1_AUX_FRESH_US) {
            printk(" tof=%u cm=%d flow=%u quality=%u mrad_s=%d,%d", f->tof_status,
                   (int)(f->range_m * 100), f->flow_status, f->quality,
                   (int)(f->flow_rad_s[0] * 1000), (int)(f->flow_rad_s[1] * 1000));
        }
        printk("\n");
        frames = bad = pressures = 0;
    }
}
