#include "wire.h"

uint16_t Wire_ReadU16(const uint8_t *src)
{
    return (uint16_t)((uint16_t)src[0] | ((uint16_t)src[1] << 8));
}

uint32_t Wire_ReadU32(const uint8_t *src)
{
    return (uint32_t)Wire_ReadU16(src) | ((uint32_t)Wire_ReadU16(src + 2) << 16);
}

void Wire_WriteU16(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)value;
    dst[1] = (uint8_t)(value >> 8);
}

void Wire_WriteU32(uint8_t *dst, uint32_t value)
{
    Wire_WriteU16(dst, (uint16_t)value);
    Wire_WriteU16(dst + 2, (uint16_t)(value >> 16));
}

void Wire_WriteU64(uint8_t *dst, uint64_t value)
{
    Wire_WriteU32(dst, (uint32_t)value);
    Wire_WriteU32(dst + 4, (uint32_t)(value >> 32));
}

uint16_t Wire_Crc16(const uint8_t *data, size_t length)
{
    uint16_t crc = UINT16_MAX;
    for (size_t i = 0; i < length; ++i)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (unsigned bit = 0; bit < 8; ++bit)
        {
            uint16_t polynomial = (crc & 0x8000U) ? 0x1021U : 0U;
            crc = (uint16_t)((crc << 1) ^ polynomial);
        }
    }
    return crc;
}
