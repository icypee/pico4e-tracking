/* SPDX-License-Identifier: MIT */
/*
 * Reads the newest skeleton the worker has written.
 *
 * The worker makes bones_seq odd for the ~30 us a write takes. Giving up while it is odd made the
 * daemon report "body lost" about once a minute, and SteamVR then drops every tracker at once. So
 * wait the write out, and if the worker is paused halfway through one, use the last full skeleton;
 * its age still tells the caller when tracking has really stopped.
 */
#ifndef PICO4E_BODY_READ_H
#define PICO4E_BODY_READ_H

#include <stdbool.h>
#include <string.h>
#include <time.h>
#include "pico4_body_shm.h"

struct body_last {
    bool                    valid;
    int64_t                 update_ns;
    struct pico4_body_joint joints[PICO4_BODY_NUM_JOINTS];
};

static inline bool body_read_joints(const struct pico4_body_shm *b, struct body_last *last,
                                    struct pico4_body_joint out[PICO4_BODY_NUM_JOINTS], int64_t *update_ns) {
    const struct timespec nap = { 0, 50000 };
    for (int retry = 0; b && retry < 20; retry++) {
        uint64_t s1 = __atomic_load_n(&b->bones_seq, __ATOMIC_ACQUIRE);
        if (s1 == 0) break;
        if (!(s1 & 1u)) {
            int64_t at = b->bones_update_ns;
            memcpy(out, b->joints, sizeof(b->joints));
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            if (__atomic_load_n(&b->bones_seq, __ATOMIC_RELAXED) == s1) {
                memcpy(last->joints, out, sizeof(last->joints));
                last->update_ns = at;
                last->valid = true;
                *update_ns = at;
                return true;
            }
        }
        nanosleep(&nap, NULL);
    }
    if (!last->valid) return false;
    memcpy(out, last->joints, sizeof(last->joints));
    *update_ns = last->update_ns;
    return true;
}

#endif
