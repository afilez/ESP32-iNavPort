/*
 * Jeti EX Bus wire protocol CRC helpers.
 *
 * Exact ports of iNav 8.0 src/main/rx/jetiexbus.c:101-114 and
 * src/main/telemetry/jetiexbus.c:195-203.
 */

#include "protocol/jeti/jeti_exbus_protocol.h"

uint16_t jetiExBusCalcCRC16(uint8_t *pt, uint8_t msgLen)
{
    uint16_t crc16_data = 0;
    uint8_t data = 0;

    for (uint8_t mlen = 0; mlen < msgLen; mlen++) {
        data = pt[mlen] ^ ((uint8_t)(crc16_data) & (uint8_t)(0xFF));
        data ^= data << 4;
        crc16_data = ((((uint16_t)data << 8) | ((crc16_data & 0xFF00) >> 8))
                      ^ (uint8_t)(data >> 4)
                      ^ ((uint16_t)data << 3));
    }
    return crc16_data;
}

uint8_t calcCRC8(uint8_t *pt, uint8_t msgLen)
{
    uint8_t crc = 0;

    for (uint8_t mlen = 0; mlen < msgLen; mlen++) {
        crc ^= pt[mlen];
        crc = crc ^ (crc << 1) ^ (crc << 2) ^
              (0x0e090700 >> ((crc >> 3) & 0x18));
    }
    return crc;
}
