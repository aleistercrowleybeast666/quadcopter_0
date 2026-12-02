#ifndef __W25Q_H
#define __W25Q_H

#include <stddef.h>
#include <stdint.h>

#define W25Q_CAPACITY (1U << 24)
#define W25Q_PAGE_BYTES 256U
#define W25Q_SECTOR_BYTES 4096U

typedef enum { W25Q_OK, W25Q_BUSY, W25Q_ARGUMENT, W25Q_IO, W25Q_ID, W25Q_TIMEOUT, W25Q_VERIFY } W25qResult;
typedef struct
{
    void *context;
    /* One CS interval. After cmd, shift length bytes from tx or into rx. Bounded worker call. */
    W25qResult (*transfer)(void *context, const uint8_t *cmd, size_t cmd_size,
                           const uint8_t *tx, uint8_t *rx, size_t length);
    uint32_t program_timeout_us, erase_timeout_us;
} W25qBus;

typedef enum { W25Q_OFF, W25Q_IDLE, W25Q_PROGRAM, W25Q_ERASE, W25Q_VERIFY_ERASE } W25qState;
typedef struct
{
    W25qBus bus;
    W25qState state;
    uint32_t address, started_us, pending, remaining;
    const uint8_t *source;
} W25qDevice;

/* Examination is nondestructive. A timed-out chip must be probed again before changes. */
W25qResult W25q_Probe(W25qDevice *dev, const W25qBus *bus);
W25qResult W25q_Read(W25qDevice *dev, uint32_t address, uint8_t *dst, size_t length);
/* Source remains owned and immutable until W25q_Poll completes. Pre-erase target. */
W25qResult W25q_StartProgram(W25qDevice *dev, uint32_t address, const uint8_t *src,
                             size_t length, uint32_t now_us);
W25qResult W25q_StartErase(W25qDevice *dev, uint32_t sector_address, uint32_t now_us);
W25qResult W25q_Poll(W25qDevice *dev, uint32_t now_us);
/* Drop the borrowed source. Any active on-chip operation may still finish; probe before reuse. */
void W25q_Abort(W25qDevice *dev);

#endif
