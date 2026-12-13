#include "bmp390.h"
#include <assert.h>
#include <math.h>
#include <string.h>

/* Synthetic Bosch-format trim, including negative and unsigned coefficients.
 * The expected values below use the expanded polynomial, in double precision
 * off target. No samples or calibration bytes are from a production device. */
static const uint8_t trim[21] = {
    168,97,238,77,246,89,87,14,58,14,249,99,23,70,5,235,240,248,0,248,200
};

typedef struct {
    uint8_t registers[128];
    unsigned calls, fail_at;
} BaroMock;

static void Mock_Reset(BaroMock *mock)
{
    *mock = (BaroMock){0};
    mock->registers[0] = 0x60;
    mock->registers[3] = 0x60;
    memcpy(mock->registers + 0x31, trim, sizeof(trim));
}

static Bmp390Result Mock_Transfer(void *context, uint8_t command, const uint8_t *tx,
                                  uint8_t *rx, size_t length)
{
    BaroMock *mock = context;
    assert(mock && length && length <= sizeof(mock->registers) - (command & 0x7fU));
    if (++mock->calls == mock->fail_at) return BMP390_BUS_ERROR;
    if (command & 0x80U) {
        assert(rx && !tx);
        memcpy(rx, mock->registers + (command & 0x7fU), length);
        if (mock->calls == 1) {
            assert(command == 0x80U && length == 1);
            *rx = 0; /* SPI mode selection, first ID unreliable */
        }
    } else {
        assert(tx && !rx && length == 1);
        mock->registers[command] = *tx;
    }
    return BMP390_OK;
}

static void Test_Compensation(void)
{
    static const struct {
        uint8_t bytes[6];
        float temp_c, pressure_pa;
    } vectors[] = {
        {{179,160,127,250,236,119}, 27.040741f, 94563.677f},
        {{128,54,139,48,106,77}, -24.709553f, 98980.142f}
    };
    Bmp390 device;
    BaroMock mock;
    Mock_Reset(&mock);
    assert(Bmp390_Start(&device, Mock_Transfer, &mock) == BMP390_OK);
    assert(mock.registers[0x1B] == 0x33 && mock.registers[0x1C] == 2 &&
           mock.registers[0x1D] == 3);
    Bmp390Sample sample;
    for (size_t i = 0; i < sizeof(vectors)/sizeof(vectors[0]); ++i) {
        memcpy(mock.registers + 4, vectors[i].bytes, 6);
        assert(Bmp390_Read(&device, &sample) == BMP390_OK && sample.valid);
        assert(fabsf(sample.temperature_c - vectors[i].temp_c) < 0.0001f);
        assert(fabsf(sample.pressure_pa - vectors[i].pressure_pa) < 0.05f);
    }
    mock.registers[3] = 0x20;
    assert(Bmp390_Read(&device, &sample) == BMP390_NOT_READY && !sample.valid);
    mock.registers[3] = 0x60;
    memcpy(mock.registers + 4, (uint8_t[]){0,0,0,78,106,249}, 6);
    assert(Bmp390_Read(&device, &sample) == BMP390_BAD_DATA && !sample.valid);
    memcpy(mock.registers + 4, (uint8_t[]){155,210,253,224,59,102}, 6);
    assert(Bmp390_Read(&device, &sample) == BMP390_BAD_DATA && !sample.valid);
}

static void Test_Faults(void)
{
    BaroMock mock;
    Bmp390 device;
    Bmp390Sample sample = {.valid = true};
    assert(Bmp390_Start(NULL, NULL, NULL) == BMP390_INVALID);
    assert(Bmp390_Start(&device, NULL, NULL) == BMP390_INVALID);
    assert(Bmp390_Read(&device, &sample) == BMP390_INVALID && !sample.valid);
    Mock_Reset(&mock);
    mock.registers[0] = 0x50;
    assert(Bmp390_Start(&device, Mock_Transfer, &mock) == BMP390_BAD_ID);
    Mock_Reset(&mock);
    memset(mock.registers + 0x31, 0xff, 21);
    assert(Bmp390_Start(&device, Mock_Transfer, &mock) == BMP390_BAD_TRIM);
    Mock_Reset(&mock);
    mock.registers[2] = 4;
    assert(Bmp390_Start(&device, Mock_Transfer, &mock) == BMP390_CONFIG_ERROR);
    Mock_Reset(&mock);
    assert(Bmp390_Start(&device, Mock_Transfer, &mock) == BMP390_OK);
    const unsigned startup = mock.calls;
    for (unsigned i = 1; i <= startup + 2; ++i) {
        Mock_Reset(&mock);
        mock.fail_at = i;
        Bmp390Result result = Bmp390_Start(&device, Mock_Transfer, &mock);
        if (i <= startup) {
            assert(result == BMP390_BUS_ERROR && !device.active);
            assert(Bmp390_Read(&device, &sample) == BMP390_INVALID);
        } else {
            assert(result == BMP390_OK);
            sample.valid = true;
            assert(Bmp390_Read(&device, &sample) == BMP390_BUS_ERROR && !sample.valid);
        }
    }
}

int main(void)
{
    Test_Compensation();
    Test_Faults();
    return 0;
}
