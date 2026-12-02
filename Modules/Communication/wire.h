#ifndef __WIRE_H
#define __WIRE_H

#include <stddef.h>
#include <stdint.h>

/* Little-endian wire accessors. Caller supplies the indicated byte count. */
uint16_t Wire_ReadU16(const uint8_t *src);
uint32_t Wire_ReadU32(const uint8_t *src);
void Wire_WriteU16(uint8_t *dst, uint16_t value);
void Wire_WriteU32(uint8_t *dst, uint32_t value);
void Wire_WriteU64(uint8_t *dst, uint64_t value);
uint16_t Wire_Crc16(const uint8_t *data, size_t length);

#endif
