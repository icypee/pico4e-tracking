/* SPDX-License-Identifier: MIT */
/*
 * Tidies the shared memory after the eye and face worker has died. Call only once it is reaped.
 *
 * The worker makes a sequence number odd while it writes a sample. Killed halfway, it left the number
 * odd, the next worker carried on from there, and every finished sample then looked half written:
 * no eye or face tracking until the daemon was restarted.
 */
#ifndef PICO4E_EYEFACE_RESTART_FIX_H
#define PICO4E_EYEFACE_RESTART_FIX_H

#include "pico4e_shm.h"

static inline void eyeface_forget_worker(pico4e_shm_t *shm) {
    if (shm->eye_seq & 1U) shm->eye_seq++;
    if (shm->face_seq & 1U) shm->face_seq++;
    shm->worker_ready = 0U;
    shm->worker_streaming = 0U;
    shm->ir_active = 0U; /* the daemon turns the light off itself */
}

#endif
