#include "icm42688.h"

enum {
    REG_DEVICE_CONFIG = 0x11, REG_INT_CONFIG = 0x14, REG_FIFO_CONFIG = 0x16,
    REG_FIFO_COUNT = 0x2E, REG_FIFO_DATA = 0x30, REG_INTERFACE = 0x4C,
    REG_POWER = 0x4E, REG_GYRO = 0x4F, REG_ACCEL = 0x50, REG_FILTER = 0x52,
    REG_FIFO_CONFIG1 = 0x5F, REG_INT_CONFIG1 = 0x64, REG_INT_SOURCE0 = 0x65,
    REG_ID = 0x75, CHIP_ID = 0x47, READ_BIT = 0x80,
    RESET_WAIT_US = 1000, SETTLE_US = 45000
};

static bool Icm_Write(IcmDevice *device, uint8_t address, uint8_t value)
{
    return device->transfer(device->context, address, &value, NULL, 1) == ICM_SPI_OK;
}

static bool Icm_Read(IcmDevice *device, uint8_t address, uint8_t *data, size_t size)
{
    return device->transfer(device->context, address | READ_BIT, NULL, data, size) == ICM_SPI_OK;
}

static IcmResult Icm_Fail(IcmDevice *device, IcmResult reason)
{
    device->state = ICM_FAILED;
    return reason;
}

IcmResult Icm_Start(IcmDevice *device, const IcmConfig *config, IcmTransfer transfer,
                    void *context, uint64_t now_us)
{
    if (!device) return ICM_INVALID;
    device->state = ICM_FAILED;
    if (!config || !transfer || !Board_IsRotationValid(config->axes) ||
        (config->rate_hz != 2000 && config->rate_hz != 1000) ||
        config->gyro_range_code > 7 || config->accel_range_code > 3 ||
        config->filter_code > 7) return ICM_BAD_CONFIG;
    *device = (IcmDevice){ .config=*config, .transfer=transfer, .context=context,
                           .stage_us=now_us, .state=ICM_RESET_WAIT };
    uint8_t id;
    if (!Icm_Read(device, REG_ID, &id, 1)) return Icm_Fail(device, ICM_BUS_ERROR);
    if (id != CHIP_ID) return Icm_Fail(device, ICM_WRONG_ID);
    if (!Icm_Write(device, REG_DEVICE_CONFIG, 1)) return Icm_Fail(device, ICM_BUS_ERROR);
    return ICM_WAIT;
}

IcmResult Icm_PollInit(IcmDevice *device, uint64_t now_us)
{
    if (!device || !device->transfer) return ICM_INVALID;
    if (now_us < device->stage_us) return Icm_Fail(device, ICM_INVALID);
    uint64_t elapsed = now_us - device->stage_us;
    if (device->state == ICM_RESET_WAIT) {
        if (elapsed < RESET_WAIT_US) return ICM_WAIT;
        const IcmConfig *c = &device->config;
        uint8_t odr = c->rate_hz == 2000 ? 5U : 6U;
        uint8_t async, intf, id;
        if (!Icm_Read(device, REG_ID, &id, 1)) return Icm_Fail(device, ICM_BUS_ERROR);
        if (id != CHIP_ID) return Icm_Fail(device, ICM_WRONG_ID);
        if (!Icm_Read(device, REG_INT_CONFIG1, &async, 1) ||
            !Icm_Read(device, REG_INTERFACE, &intf, 1) ||
            !Icm_Write(device, REG_INTERFACE, (intf & 0x0CU) | 0x33U) ||
            !Icm_Write(device, REG_GYRO, (uint8_t)((c->gyro_range_code << 5) | odr)) ||
            !Icm_Write(device, REG_ACCEL, (uint8_t)((c->accel_range_code << 5) | odr)) ||
            !Icm_Write(device, REG_FILTER, (uint8_t)(c->filter_code * 0x11U)) ||
            !Icm_Write(device, REG_INT_CONFIG, 0x03) ||
            !Icm_Write(device, REG_INT_CONFIG1, async & 0xEFU) ||
            !Icm_Write(device, REG_INT_SOURCE0, 0x08) ||
            !Icm_Write(device, REG_POWER, 0x0F)) return Icm_Fail(device, ICM_BUS_ERROR);
        device->state = ICM_SETTLING;
        device->stage_us = now_us;
        return ICM_WAIT;
    }
    if (device->state == ICM_SETTLING) {
        if (elapsed < SETTLE_US) return ICM_WAIT;
        if (device->config.fifo && (!Icm_Write(device, REG_FIFO_CONFIG1, 0x07) ||
            !Icm_Write(device, REG_FIFO_CONFIG, 0x40))) return Icm_Fail(device, ICM_BUS_ERROR);
        device->state = ICM_RUNNING;
    }
    return device->state == ICM_RUNNING ? ICM_OK : ICM_NOT_READY;
}

static uint16_t Icm_Unsigned16(const uint8_t *data)
{
    return (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
}

static int32_t Icm_Signed16(const uint8_t *data)
{
    int32_t raw = Icm_Unsigned16(data);
    return raw >= 32768 ? raw - 65536 : raw;
}

static IcmResult Icm_ConvertAxes(const IcmConfig *c, const uint8_t *raw, IcmSample *sample)
{
    const float accel_scale = (16.0f * 9.80665f / 32768.0f) / (1U << c->accel_range_code);
    const float gyro_scale = (2000.0f * 0.01745329252f / 32768.0f) / (1U << c->gyro_range_code);
    for (unsigned i = 0; i < 3; ++i) {
        int axis = c->axes[i];
        int sign = axis < 0 ? -1 : 1;
        unsigned offset = (unsigned)(axis * sign - 1) * 2U;
        int32_t accel = Icm_Signed16(raw + offset);
        int32_t gyro = Icm_Signed16(raw + 6U + offset);
        if (accel == -32768 || gyro == -32768) return ICM_BAD_SAMPLE;
        sample->accel_m_s2[i] = (float)(sign * accel) * accel_scale;
        sample->gyro_rad_s[i] = (float)(sign * gyro) * gyro_scale;
    }
    sample->valid = true;
    return ICM_OK;
}

IcmResult Icm_DecodeBurst(const IcmDevice *device, const uint8_t *payload, size_t size,
                          uint64_t edge_us, uint64_t received_us, IcmSample *sample)
{
    if (!sample) return ICM_INVALID;
    *sample = (IcmSample){0};
    if (!device || !payload || size != ICM_SENSOR_BURST_BYTES) return ICM_INVALID;
    if (device->state != ICM_RUNNING) return ICM_NOT_READY;
    if (received_us < edge_us || received_us - edge_us >= 1000000U / device->config.rate_hz ||
        Icm_Signed16(payload) == -32768) return ICM_BAD_SAMPLE;
    sample->sample_us = edge_us;
    sample->received_us = received_us;
    sample->has_host_sample_time = true;
    sample->temperature_c = (float)Icm_Signed16(payload) / 132.48f + 25.0f;
    return Icm_ConvertAxes(&device->config, payload + 2, sample);
}

IcmResult Icm_ReadFifo(IcmDevice *device, uint64_t received_us, IcmSample *sample)
{
    if (!sample) return ICM_INVALID;
    *sample = (IcmSample){0};
    if (!device || device->state != ICM_RUNNING || !device->config.fifo) return ICM_NOT_READY;
    uint8_t count[2], data[ICM_FIFO_PACKET_BYTES];
    if (!Icm_Read(device, REG_FIFO_COUNT, count, sizeof(count))) return Icm_Fail(device, ICM_BUS_ERROR);
    if (Icm_Unsigned16(count) < sizeof(data)) return ICM_WAIT;
    if (!Icm_Read(device, REG_FIFO_DATA, data, sizeof(data))) return Icm_Fail(device, ICM_BUS_ERROR);
    /* Fixed packet 3, ODR timestamp. Reject ODR changes, invalid temp and other layouts. */
    if (data[0] != 0x68 || data[13] == 0x80) return ICM_BAD_SAMPLE;
    sample->received_us = received_us;
    sample->sensor_ticks = Icm_Unsigned16(data + 14);
    int temp = data[13] > 127 ? (int)data[13] - 256 : data[13];
    sample->temperature_c = (float)temp / 2.07f + 25.0f;
    return Icm_ConvertAxes(&device->config, data + 1, sample);
}
