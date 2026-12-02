#include "w25q.h"
#include <string.h>

#define W25Q_READ 0x03U
#define W25Q_PROGRAM_PAGE 0x02U
#define W25Q_ERASE_SECTOR 0x20U
#define W25Q_STATUS 0x05U
#define W25Q_WRITE_ENABLE 0x06U
#define W25Q_JEDEC_ID 0x9fU
#define W25Q_WIP 0x01U
#define W25Q_WEL 0x02U
#define W25Q_VERIFY_CHUNK 64U

static W25qResult W25q_Command(W25qDevice *dev, uint8_t opcode, uint8_t *rx, size_t length)
{
    return dev->bus.transfer(dev->bus.context, &opcode, 1, NULL, rx, length);
}

static W25qResult W25q_AddressCommand(W25qDevice *dev, uint8_t opcode, uint32_t address,
                                     const uint8_t *tx, uint8_t *rx, size_t length)
{
    const uint8_t cmd[] = {opcode, (uint8_t)(address >> 16), (uint8_t)(address >> 8), (uint8_t)address};
    return dev->bus.transfer(dev->bus.context, cmd, sizeof(cmd), tx, rx, length);
}

static W25qResult W25q_Fail(W25qDevice *dev, W25qResult result)
{
    dev->state = W25Q_OFF;
    dev->source = NULL;
    return result;
}

void W25q_Abort(W25qDevice *dev)
{
    if (dev) (void)W25q_Fail(dev, W25Q_IO);
}

W25qResult W25q_Probe(W25qDevice *dev, const W25qBus *bus)
{
    if (!dev || !bus || !bus->transfer || !bus->program_timeout_us || !bus->erase_timeout_us)
        return W25Q_ARGUMENT;
    *dev = (W25qDevice){.bus = *bus};
    uint8_t status, id[3];
    if (W25q_Command(dev, W25Q_STATUS, &status, 1) != W25Q_OK) return W25Q_IO;
    if (status & W25Q_WIP) return W25Q_BUSY;
    if (W25q_Command(dev, W25Q_JEDEC_ID, id, sizeof(id)) != W25Q_OK) return W25Q_IO;
    if (id[0] != 0xefU || id[1] != 0x40U || id[2] != 0x18U) return W25Q_ID;
    dev->state = W25Q_IDLE;
    return W25Q_OK;
}

W25qResult W25q_Read(W25qDevice *dev, uint32_t address, uint8_t *dst, size_t length)
{
    if (!dev || !dst || !length || address >= W25Q_CAPACITY || length > W25Q_CAPACITY - address)
        return W25Q_ARGUMENT;
    if (dev->state == W25Q_OFF) return W25Q_IO;
    if (dev->state != W25Q_IDLE) return W25Q_BUSY;
    return W25q_AddressCommand(dev, W25Q_READ, address, NULL, dst, length);
}

static W25qResult W25q_StartChunk(W25qDevice *dev, uint32_t now_us)
{
    uint8_t status;
    if (W25q_Command(dev, W25Q_WRITE_ENABLE, NULL, 0) != W25Q_OK ||
        W25q_Command(dev, W25Q_STATUS, &status, 1) != W25Q_OK ||
        (status & (W25Q_WIP | W25Q_WEL)) != W25Q_WEL)
        return W25q_Fail(dev, W25Q_IO);
    uint8_t opcode = W25Q_ERASE_SECTOR;
    dev->pending = 0;
    if (dev->state == W25Q_PROGRAM)
    {
        opcode = W25Q_PROGRAM_PAGE;
        dev->pending = W25Q_PAGE_BYTES - dev->address % W25Q_PAGE_BYTES;
        if (dev->pending > dev->remaining) dev->pending = dev->remaining;
    }
    if (W25q_AddressCommand(dev, opcode, dev->address, dev->source, NULL, dev->pending) != W25Q_OK)
        return W25q_Fail(dev, W25Q_IO);
    dev->started_us = now_us;
    return W25Q_BUSY;
}

W25qResult W25q_StartProgram(W25qDevice *dev, uint32_t address, const uint8_t *src,
                             size_t length, uint32_t now_us)
{
    if (!dev || !src || !length || address >= W25Q_CAPACITY || length > W25Q_CAPACITY - address)
        return W25Q_ARGUMENT;
    if (dev->state == W25Q_OFF) return W25Q_IO;
    if (dev->state != W25Q_IDLE) return W25Q_BUSY;
    dev->source = src;
    dev->address = address;
    dev->remaining = (uint32_t)length;
    dev->state = W25Q_PROGRAM;
    return W25q_StartChunk(dev, now_us);
}

W25qResult W25q_StartErase(W25qDevice *dev, uint32_t sector_address, uint32_t now_us)
{
    if (!dev || sector_address >= W25Q_CAPACITY || sector_address % W25Q_SECTOR_BYTES)
        return W25Q_ARGUMENT;
    if (dev->state == W25Q_OFF) return W25Q_IO;
    if (dev->state != W25Q_IDLE) return W25Q_BUSY;
    dev->source = NULL;
    dev->address = sector_address;
    dev->remaining = W25Q_SECTOR_BYTES;
    dev->state = W25Q_ERASE;
    return W25q_StartChunk(dev, now_us);
}

W25qResult W25q_Poll(W25qDevice *dev, uint32_t now_us)
{
    if (!dev || dev->state == W25Q_OFF) return W25Q_ARGUMENT;
    if (dev->state == W25Q_IDLE) return W25Q_OK;
    if (dev->state != W25Q_VERIFY_ERASE)
    {
        uint8_t status;
        if (W25q_Command(dev, W25Q_STATUS, &status, 1) != W25Q_OK) return W25q_Fail(dev, W25Q_IO);
        if (status & W25Q_WIP)
        {
            uint32_t timeout = dev->state == W25Q_ERASE ? dev->bus.erase_timeout_us : dev->bus.program_timeout_us;
            if (now_us - dev->started_us >= timeout) return W25q_Fail(dev, W25Q_TIMEOUT);
            return W25Q_BUSY;
        }
        if (dev->state == W25Q_ERASE) dev->state = W25Q_VERIFY_ERASE;
    }
    uint8_t actual[W25Q_PAGE_BYTES];
    size_t n = dev->state == W25Q_VERIFY_ERASE ? W25Q_VERIFY_CHUNK : dev->pending;
    if (W25q_AddressCommand(dev, W25Q_READ, dev->address, NULL, actual, n) != W25Q_OK)
        return W25q_Fail(dev, W25Q_IO);
    if (dev->state == W25Q_VERIFY_ERASE)
    {
        for (size_t i = 0; i < n; ++i)
            if (actual[i] != UINT8_MAX) return W25q_Fail(dev, W25Q_VERIFY);
    }
    else
    {
        if (memcmp(actual, dev->source, n) != 0) return W25q_Fail(dev, W25Q_VERIFY);
        dev->source += n;
    }
    dev->address += (uint32_t)n;
    dev->remaining -= (uint32_t)n;
    if (!dev->remaining)
    {
        dev->source = NULL;
        dev->state = W25Q_IDLE;
        return W25Q_OK;
    }
    return dev->state == W25Q_PROGRAM ? W25q_StartChunk(dev, now_us) : W25Q_BUSY;
}
