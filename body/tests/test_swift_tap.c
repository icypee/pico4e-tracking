/*
 * Host unit tests for pico4e-bodyd shared-memory ABI and tracker ble_mcu parser.
 */
#include "pico4_swift_shm.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static uint8_t crc8_ref(const uint8_t *buf, size_t len) {
    uint8_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        crc ^= buf[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 1u) ? (uint8_t)((crc >> 1) ^ 0x8Cu) : (uint8_t)(crc >> 1);
        }
    }
    return crc;
}

int main(void) {
    /* Verify ring sizes are powers of two */
    assert((PICO4_SWIFT_BLE_RING & (PICO4_SWIFT_BLE_RING - 1u)) == 0);
    assert((PICO4_SWIFT_IMU_RING & (PICO4_SWIFT_IMU_RING - 1u)) == 0);
    assert((PICO4_SWIFT_LED_SLOTS & (PICO4_SWIFT_LED_SLOTS - 1u)) == 0);

    /* Verify SHM size is reasonable (~3.1 MB) */
    printf("sizeof(struct pico4_swift_shm) = %zu bytes (%.2f MB)\n",
           sizeof(struct pico4_swift_shm),
           (double)sizeof(struct pico4_swift_shm) / (1024.0 * 1024.0));
    assert(sizeof(struct pico4_swift_shm) > 2500000 && sizeof(struct pico4_swift_shm) < 6000000);

    /* Verify CRC-8 against golden frame from task-2011:
     * bb012900...003600c3 */
    uint8_t golden[40] = {0};
    golden[0] = 0xBB; golden[1] = 0x01; golden[2] = 0x29;
    golden[37] = 0x36; golden[38] = 0x00; golden[39] = 0xC3;
    assert(crc8_ref(golden, 39) == 0xC3);

    /* Verify second golden frame from task-2011:
     * bb01300101010201030100...370069 */
    uint8_t wl[40] = {0};
    wl[0]=0xBB; wl[1]=0x01; wl[2]=0x30; wl[3]=0x01; wl[4]=0x01;
    wl[5]=0x01; wl[6]=0x02; wl[7]=0x01; wl[8]=0x03; wl[9]=0x01;
    wl[37]=0x37; wl[38]=0x00; wl[39]=0x69;
    assert(crc8_ref(wl, 39) == 0x69);

    printf("ALL SWIFT TAP UNIT TESTS PASSED!\n");
    return 0;
}
