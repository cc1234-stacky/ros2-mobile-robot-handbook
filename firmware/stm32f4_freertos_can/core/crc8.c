#include "crc8.h"

uint8_t smartcar_crc8_sae_j1850(const uint8_t *data, size_t len) {
    uint8_t crc = 0xFFu;
    size_t i;
    int bit;

    if (data == NULL) {
        return 0x00u;
    }

    for (i = 0u; i < len; ++i) {
        crc ^= data[i];
        for (bit = 0; bit < 8; ++bit) {
            if ((crc & 0x80u) != 0u) {
                crc = (uint8_t)(((uint8_t)(crc << 1u)) ^ 0x1Du);
            } else {
                crc = (uint8_t)(crc << 1u);
            }
        }
    }
    return (uint8_t)(crc ^ 0xFFu);
}
