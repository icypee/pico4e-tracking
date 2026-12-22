/* SPDX-License-Identifier: MIT */
/*
 * Keeps body tracking alive when another program restarts.
 *
 * SteamVR's driver tap clears /dev/shm/pico4-swift.mmap each time SteamVR starts, so its counters
 * begin at 0 again. The worker's own read positions were still far ahead, and it read nothing until
 * the counters caught up: 40 minutes without tracker data on 2026-12-21, until the headset was restarted.
 */
#ifndef PICO4E_RESTART_FIX_H
#define PICO4E_RESTART_FIX_H

#include <stdint.h>
#include "pico4_body_shm.h"

/* Where to read next in a ring that has had `written` entries and keeps the newest `keep`. */
static inline uint64_t ring_follow(uint64_t cursor, uint64_t written, uint64_t keep) {
    if (written < cursor) return written;               /* the writer started over */
    if (written - cursor > keep) return written - keep; /* fell behind: skip what is gone */
    return cursor;
}

/* The worker is gone, and the calibration it held with it. Call only after it has been reaped.
 * Without this the daemon went on reporting "calibrated" and sent the next worker's uncalibrated
 * poses; and a worker killed halfway through a write left bones_seq odd for good. */
static inline void body_forget_worker(struct pico4_body_shm *b) {
    __atomic_store_n(&b->wear_calib_state, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&b->wear_calib_active, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&b->wear_calib_err, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&b->wear_calib_cb_state, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&b->wear_calib_cb_exc, 0, __ATOMIC_RELAXED);
    for (uint32_t t = 0; t < PICO4_BODY_MAX_TRACKERS; t++)
        __atomic_store_n(&b->tracker_role[t], -1, __ATOMIC_RELAXED);
    /* a command the old worker never got to must not start by itself later */
    __atomic_store_n(&b->calib_cmd_ack, __atomic_load_n(&b->calib_cmd_seq, __ATOMIC_ACQUIRE), __ATOMIC_RELEASE);
    b->bones_update_ns = 0;
    uint64_t seq = __atomic_load_n(&b->bones_seq, __ATOMIC_ACQUIRE);
    if (seq & 1u) __atomic_store_n(&b->bones_seq, seq + 1u, __ATOMIC_RELEASE);
}

#endif
