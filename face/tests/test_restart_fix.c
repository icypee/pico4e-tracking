/* SPDX-License-Identifier: MIT */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "restart_fix.h"

static pico4e_shm_t shm;

static void write_sample(void) { /* as worker.c does */
    uint32_t s = shm.face_seq;
    shm.face_seq = s + 1U;
    shm.face.timestamp_ns++;
    shm.face_seq = s + 2U;
}
static int readable(uint32_t *last) { /* as daemon.c does */
    uint32_t s = shm.face_seq;
    if ((s & 1U) || s == *last) return 0;
    *last = s;
    return 1;
}

int main(void) {
    for (int fixed = 0; fixed < 2; fixed++) {
        uint32_t last = 0;
        int got = 0;
        memset(&shm, 0, sizeof(shm));
        shm.capture_enable = 1U; shm.ipd_hundredths_mm = 6350U;
        for (int i = 0; i < 100; i++) { write_sample(); got += readable(&last); }
        assert(got == 100);
        shm.face_seq++; shm.eye_seq++; /* killed halfway through a write */
        shm.worker_streaming = 1U; shm.ir_active = 1U;
        if (fixed) eyeface_forget_worker(&shm);
        got = 0;
        for (int i = 0; i < 100; i++) { write_sample(); got += readable(&last); }
        assert(got == (fixed ? 100 : 0)); /* the old way never reads another sample */
        if (fixed) {
            assert(!(shm.eye_seq & 1U) && !shm.worker_streaming && !shm.ir_active);
            assert(shm.capture_enable == 1U && shm.ipd_hundredths_mm == 6350U);
        }
    }
    printf("test_restart_fix (eye and face) OK\n");
    return 0;
}
