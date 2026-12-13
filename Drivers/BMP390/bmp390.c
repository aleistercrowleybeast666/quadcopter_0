#include "bmp390.h"
#include "wire.h"

enum {
    BMP_ID = 0x00, BMP_ERROR = 0x02, BMP_STATUS = 0x03, BMP_DATA = 0x04,
    BMP_POWER = 0x1B, BMP_OSR = 0x1C, BMP_ODR = 0x1D, BMP_TRIM = 0x31,
    BMP_DEVICE_ID = 0x60, BMP_READ = 0x80, BMP_BOTH_READY = 0x60,
    BMP_TRIM_BYTES = 21, BMP_ERROR_MASK = 0x07, BMP_SLEEP = 0,
    BMP_NORMAL = 0x33, BMP_PRESSURE_X4 = 2, BMP_RATE_25_HZ = 3
};

static float Bmp390_Decode24(const uint8_t *bytes)
{
    return (float)(Wire_ReadU16(bytes) | ((uint32_t)bytes[2] << 16));
}

/* Bosch BST-BMP390-DS002 sections 8.4-8.6. Store binary scale factors exactly. */
static Bmp390Result Bmp390_LoadTrim(Bmp390 *device)
{
    uint8_t raw[BMP_TRIM_BYTES];
    if (device->transfer(device->context, BMP_TRIM | BMP_READ, NULL, raw, sizeof(raw)) != BMP390_OK)
        return BMP390_BUS_ERROR;
    if (!Wire_ReadU16(raw + 2) || Wire_ReadU16(raw + 2) == UINT16_MAX)
        return BMP390_BAD_TRIM;
    device->t[0] = Wire_ReadU16(raw) * 0x1p8f;
    device->t[1] = Wire_ReadU16(raw + 2) * 0x1p-30f;
    device->t[2] = (int8_t)raw[4] * 0x1p-48f;
    device->p[0] = ((int16_t)Wire_ReadU16(raw + 5) - 16384) * 0x1p-20f;
    device->p[1] = ((int16_t)Wire_ReadU16(raw + 7) - 16384) * 0x1p-29f;
    device->p[2] = (int8_t)raw[9] * 0x1p-32f;
    device->p[3] = (int8_t)raw[10] * 0x1p-37f;
    device->p[4] = Wire_ReadU16(raw + 11) * 0x1p3f;
    device->p[5] = Wire_ReadU16(raw + 13) * 0x1p-6f;
    device->p[6] = (int8_t)raw[15] * 0x1p-8f;
    device->p[7] = (int8_t)raw[16] * 0x1p-15f;
    device->p[8] = (int16_t)Wire_ReadU16(raw + 17) * 0x1p-48f;
    device->p[9] = (int8_t)raw[19] * 0x1p-48f;
    device->p[10] = (int8_t)raw[20] * 0x1p-65f;
    return BMP390_OK;
}

Bmp390Result Bmp390_Start(Bmp390 *device, Bmp390Transfer transfer, void *context)
{
    if (!device) return BMP390_INVALID;
    *device = (Bmp390){.transfer = transfer, .context = context};
    if (!transfer) return BMP390_INVALID;
    uint8_t id;
    /* First read establishes SPI mode. */
    if (transfer(context, BMP_ID | BMP_READ, NULL, &id, 1) != BMP390_OK ||
        transfer(context, BMP_ID | BMP_READ, NULL, &id, 1) != BMP390_OK)
        return BMP390_BUS_ERROR;
    if (id != BMP_DEVICE_ID) return BMP390_BAD_ID;
    Bmp390Result result = Bmp390_LoadTrim(device);
    if (result != BMP390_OK) return result;
    static const uint8_t setup[][2] = {
        {BMP_POWER, BMP_SLEEP}, {BMP_OSR, BMP_PRESSURE_X4},
        {BMP_ODR, BMP_RATE_25_HZ}, {BMP_POWER, BMP_NORMAL}
    };
    for (size_t i = 0; i < sizeof(setup) / sizeof(setup[0]); ++i) {
        if (transfer(context, setup[i][0], &setup[i][1], NULL, 1) != BMP390_OK)
            return BMP390_BUS_ERROR;
    }
    uint8_t error;
    if (transfer(context, BMP_ERROR | BMP_READ, NULL, &error, 1) != BMP390_OK)
        return BMP390_BUS_ERROR;
    if (error & BMP_ERROR_MASK) return BMP390_CONFIG_ERROR;
    device->active = true;
    return BMP390_OK;
}

Bmp390Result Bmp390_Read(Bmp390 *device, Bmp390Sample *sample)
{
    if (!sample) return BMP390_INVALID;
    *sample = (Bmp390Sample){0};
    if (!device || !device->active || !device->transfer) return BMP390_INVALID;
    uint8_t status, raw[6];
    if (device->transfer(device->context, BMP_STATUS | BMP_READ, NULL, &status, 1) != BMP390_OK)
        return BMP390_BUS_ERROR;
    if ((status & BMP_BOTH_READY) != BMP_BOTH_READY) return BMP390_NOT_READY;
    if (device->transfer(device->context, BMP_DATA | BMP_READ, NULL, raw, sizeof(raw)) != BMP390_OK)
        return BMP390_BUS_ERROR;
    float x = Bmp390_Decode24(raw);
    float d = Bmp390_Decode24(raw + 3) - device->t[0];
    float t = d * (device->t[1] + d * device->t[2]);
    const float *p = device->p;
    float offset = p[4] + t * (p[5] + t * (p[6] + t * p[7]));
    float scale = p[0] + t * (p[1] + t * (p[2] + t * p[3]));
    float pa = offset + x * (scale + x * (p[8] + t * p[9] + x * p[10]));
    if (!(t >= -40.0f && t <= 85.0f && pa >= 30000.0f && pa <= 125000.0f))
        return BMP390_BAD_DATA;
    *sample = (Bmp390Sample){.temperature_c = t, .pressure_pa = pa, .valid = true};
    return BMP390_OK;
}
