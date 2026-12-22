/* SPDX-License-Identifier: MIT */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include "body_read.h"
#include "restart_fix.h"

/* entries read while the writer adds 200, 5 at a time; `fixed` picks the new or the old rule */
static uint64_t drain(uint64_t *cur, uint64_t *w, uint64_t keep, int fixed) {
    uint64_t got = 0;
    for (int i = 0; i < 40; i++) {
        *w += 5;
        if (fixed) *cur = ring_follow(*cur, *w, keep);
        else if (*w > *cur + keep) *cur = *w - keep;
        while (*cur < *w) { (*cur)++; got++; }
    }
    return got;
}

int main(void) {
    for (int fixed = 0; fixed < 2; fixed++) {
        uint64_t cur = 700000, w = 700000;          /* an hour of tracker packets */
        assert(drain(&cur, &w, 2048, fixed) == 200); /* normal running: same as before */
        w = 0;                                       /* SteamVR restarts */
        if (fixed) cur = ring_follow(cur, w, 2048);  /* the worker looks every 1 ms */
        uint64_t got = drain(&cur, &w, 2048, fixed);
        assert(got == (fixed ? 200u : 0u));          /* the old way reads nothing */
    }
    assert(ring_follow(10, 10, 4) == 10);
    assert(ring_follow(10, 14, 4) == 10);  /* exactly full: nothing lost */
    assert(ring_follow(10, 15, 4) == 11);
    assert(ring_follow(9000, 3, 4) == 3);
    assert(ring_follow(0, 0, 4) == 0);

    /* The worker dies while calibrated, with a start command waiting and halfway through a write. */
    static struct pico4_body_shm b;
    static struct body_last last;
    struct pico4_body_joint j[PICO4_BODY_NUM_JOINTS];
    int64_t at = 0;
    b.wear_calib_state = 1; b.wear_calib_active = 1; b.wear_calib_err = 1;
    b.calib_cmd_seq = 7; b.calib_cmd_ack = 6;
    b.bones_seq = 1001; b.bones_update_ns = 123;
    b.human_height_cm = 162.0f; b.pelvis_mode = 1; b.config_seq = 5;
    body_forget_worker(&b);
    assert(b.wear_calib_state == 0 && b.wear_calib_active == 0 && b.wear_calib_err == 0);
    assert(b.calib_cmd_ack == 7 && b.tracker_role[0] == -1 && b.tracker_role[2] == -1);
    assert(b.human_height_cm == 162.0f && b.pelvis_mode == 1 && b.config_seq == 5); /* settings stay */
    /* a leftover pose never counts as fresh, and the next worker's poses can be read again */
    assert(body_read_joints(&b, &last, j, &at) && at == 0);
    b.bones_seq++; b.bones_update_ns = 456; b.bones_seq++;
    assert(!(b.bones_seq & 1u) && body_read_joints(&b, &last, j, &at) && at == 456);
    printf("test_restart_fix OK\n");
    return 0;
}
