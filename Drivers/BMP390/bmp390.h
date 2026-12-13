#ifndef __BMP390_H
#define __BMP390_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    BMP390_OK, BMP390_NOT_READY, BMP390_INVALID, BMP390_BUS_ERROR,
    BMP390_BAD_ID, BMP390_BAD_TRIM, BMP390_CONFIG_ERROR, BMP390_BAD_DATA
} Bmp390Result;

/* Transfer keeps CS asserted for command + data, with one dummy byte on reads. */
typedef Bmp390Result (*Bmp390Transfer)(void *context, uint8_t command,
                                      const uint8_t *tx, uint8_t *rx, size_t length);
typedef struct {
    Bmp390Transfer transfer;
    void *context;
    float t[3], p[11];
    bool active;
} Bmp390;

typedef struct {
    float temperature_c, pressure_pa;
    bool valid;
} Bmp390Sample;

Bmp390Result Bmp390_Start(Bmp390 *device, Bmp390Transfer transfer, void *context);
Bmp390Result Bmp390_Read(Bmp390 *device, Bmp390Sample *sample);

#endif
