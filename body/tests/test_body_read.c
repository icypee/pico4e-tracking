/* SPDX-License-Identifier: MIT */
#undef NDEBUG
#include <assert.h>
#include <pthread.h>
#include <stdio.h>
#include <unistd.h>
#include "body_read.h"

static struct pico4_body_shm shm;
static int stop;

static void put(int64_t v) {
    shm.bones_update_ns = v;
    for (unsigned i = 0; i < PICO4_BODY_NUM_JOINTS; i++)
        for (int k = 0; k < 3; k++) shm.joints[i].global_pos[k] = (double)v;
}
static void *writer(void *a) { /* like the worker, but always busy and with slow writes */
    (void)a;
    for (int64_t v = 1; !__atomic_load_n(&stop, __ATOMIC_RELAXED); v++) {
        __atomic_fetch_add(&shm.bones_seq, 1, __ATOMIC_SEQ_CST);
        put(v);
        usleep(100);
        __atomic_fetch_add(&shm.bones_seq, 1, __ATOMIC_SEQ_CST);
        usleep(400);
    }
    return NULL;
}

int main(void) {
    static struct body_last last;
    struct pico4_body_joint j[PICO4_BODY_NUM_JOINTS];
    int64_t at = 0, prev = 0;
    assert(!body_read_joints(NULL, &last, j, &at));
    assert(!body_read_joints(&shm, &last, j, &at)); /* nothing written yet */

    pthread_t th;
    pthread_create(&th, NULL, writer, NULL);
    while (__atomic_load_n(&shm.bones_seq, __ATOMIC_ACQUIRE) < 4) usleep(100);
    int old_fails = 0;
    for (int n = 0; n < 5000; n++) {
        int ok = 0;
        for (int r = 0; r < 4 && !ok; r++) ok = !(__atomic_load_n(&shm.bones_seq, __ATOMIC_ACQUIRE) & 1u);
        old_fails += !ok;
        assert(body_read_joints(&shm, &last, j, &at));
        assert(at >= prev);
        for (unsigned i = 0; i < PICO4_BODY_NUM_JOINTS; i++) assert(j[i].global_pos[2] == (double)at); /* never half a pose */
        prev = at;
        usleep(37);
    }
    __atomic_store_n(&stop, 1, __ATOMIC_RELAXED);
    pthread_join(th, NULL);
    assert(old_fails > 0); /* the test does reach the case that used to fail */

    /* Worker paused in the middle of a write: the last full pose, with its own age. */
    assert(body_read_joints(&shm, &last, j, &at));
    prev = at;
    shm.bones_seq++;
    put(-1);
    assert(body_read_joints(&shm, &last, j, &at) && at == prev && j[0].global_pos[1] == (double)prev);
    printf("test_body_read OK (the old way failed %d of 5000)\n", old_fails);
    return 0;
}
