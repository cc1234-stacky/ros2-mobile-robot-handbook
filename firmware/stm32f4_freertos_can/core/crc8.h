#ifndef SMARTCAR_CRC8_H
#define SMARTCAR_CRC8_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Compute CRC-8/SAE-J1850 (poly=0x1D, init=0xFF, xorout=0xFF, no reflect).
 * Golden check value for ASCII "123456789" is 0x4B.
 */
uint8_t smartcar_crc8_sae_j1850(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* SMARTCAR_CRC8_H */
