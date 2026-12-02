#ifndef __ICM42688_H
#define __ICM42688_H

#include "board.h"
#include <stddef.h>

#define ICM_FIFO_PACKET_BYTES 16U
#define ICM_SENSOR_BURST_BYTES 14U

typedef enum { ICM_SPI_OK, ICM_SPI_ERROR, ICM_SPI_TIMEOUT } IcmSpiResult;
/* One CS assertion per call. command includes the SPI read bit. Return after
 * completion or bounded timeout. tx and rx never include the command byte. */
typedef IcmSpiResult (*IcmTransfer)(void *context, uint8_t command, const uint8_t *tx,
                                   uint8_t *rx, size_t size);
typedef enum {
    ICM_OK, ICM_WAIT, ICM_INVALID, ICM_BUS_ERROR, ICM_WRONG_ID, ICM_BAD_SAMPLE,
    ICM_NOT_READY, ICM_BAD_CONFIG
} IcmResult;
typedef enum { ICM_OFF, ICM_RESET_WAIT, ICM_SETTLING, ICM_RUNNING, ICM_TESTING, ICM_FAILED } IcmState;
typedef struct {
    uint16_t rate_hz;
    uint8_t accel_range_code, gyro_range_code, filter_code;
    int8_t axes[3];
    bool fifo;
} IcmConfig;
typedef struct {
    IcmTransfer transfer;
    void *context;
    IcmConfig config;
    IcmState state;
    uint64_t stage_us;
} IcmDevice;
typedef struct {
    float accel_m_s2[3], gyro_rad_s[3], temperature_c;
    uint64_t sample_us, received_us;
    uint16_t sensor_ticks;
    bool valid, has_host_sample_time;
} IcmSample;

/* Retry after bus recovery with a new Start once outstanding DMA has stopped. */
IcmResult Icm_Start(IcmDevice *device, const IcmConfig *config, IcmTransfer transfer,
                    void *context, uint64_t now_us);
IcmResult Icm_PollInit(IcmDevice *device, uint64_t now_us);
/* A BSP can issue this command via DMA at DRDY and pass the completed payload below. */
#define ICM_SENSOR_BURST_COMMAND 0x9DU
IcmResult Icm_DecodeBurst(const IcmDevice *device, const uint8_t *payload, size_t size,
                          uint64_t edge_us, uint64_t received_us, IcmSample *sample);
/* FIFO sample time remains in the IMU clock domain until the BSP correlates clocks. */
IcmResult Icm_ReadFifo(IcmDevice *device, uint64_t received_us, IcmSample *sample);

#endif
