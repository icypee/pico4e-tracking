/* SPDX-License-Identifier: MIT */
/*
 * Keeps the body facing the right way when Swift suddenly loses its heading.
 *
 * Now and then Swift turns the whole body around the head in one step, far faster than a person can
 * (recorded 2026-12-22: 115 degrees within 70 ms, every tracker's signal fine). The feet find back
 * within a second, but the waist can stay turned until the next calibration. So: refuse such a step,
 * let the legs glide to their new place, and while the waist disagrees with both feet, keep it where
 * it was in relation to them. The waist's own movements still go through. Without a jump nothing is
 * changed, not even by rounding.
 */
#ifndef PICO4E_JUMP_FIX_H
#define PICO4E_JUMP_FIX_H

#include <math.h>
#include <stdbool.h>
#include <string.h>
#include "pico4_body_shm.h"

#define JUMP_DEG(d)      ((d) * 0.017453292519943295)
#define JUMP_TURN        JUMP_DEG(40)  /* within JUMP_WINDOW_S; the fastest real turn seen was 355 degrees/s */
#define JUMP_WINDOW_S    0.055
#define JUMP_HOLD_S      0.2           /* the step can come in several parts */
#define JUMP_GRACE_S     5.0           /* Swift finds its heading in jumps right after a calibration */
#define JUMP_GLIDE_S     0.5
#define JUMP_FEET_WAIT_S 1.2           /* the feet need this long to find back */
#define JUMP_TWIST       JUMP_DEG(80)  /* waist against feet: nobody stands like this ... */
#define JUMP_TWIST_S     2.0           /* ... for this long */
#define JUMP_AGREE       JUMP_DEG(25)
#define JUMP_LOOSE       JUMP_DEG(12)  /* leave the waist this much freedom while it follows the feet */
#define JUMP_RING        8

enum { JUMP_LEGS = 6 };
static const int JUMP_LEG[JUMP_LEGS] = { 4, 5, 7, 8, 10, 11 }; /* knees, ankles, feet */

struct jump_past {
    double t, waist, left, right, head;      /* headings as Swift gives them */
    double out_waist;                        /* heading as sent */
    double pos[3];                           /* waist as sent */
    double leg_pos[JUMP_LEGS][3], leg_head[JUMP_LEGS];
};

struct jump_fix {
    bool     started, jumped, distrust;
    double   start, last, event, twist_since, agree_since;
    double   relation;                       /* waist heading against the feet's, while all is well */
    double   turn;                           /* added to the trunk's heading, around the head */
    double   shift[3];                       /* rest of the waist's step, glides out */
    double   leg_turn[JUMP_LEGS], leg_shift[JUMP_LEGS][3];
    struct jump_past ref, past[JUMP_RING];
    unsigned n, events;
};

static inline double jump_wrap(double a) { return remainder(a, 2.0 * M_PI); }

/* Which way a joint faces, seen from above. */
static inline double jump_heading(const double q[4]) {
    return atan2(2.0 * (q[1] * q[3] + q[0] * q[2]), 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]));
}

static inline void jump_turn_quat(double q[4], double a) {
    double c = cos(a / 2), s = sin(a / 2), o[4] = { q[0], q[1], q[2], q[3] };
    q[0] = c * o[0] - s * o[2]; q[1] = c * o[1] + s * o[3];
    q[2] = c * o[2] + s * o[0]; q[3] = c * o[3] - s * o[1];
}

static inline void jump_turn_around(double p[3], const double centre[3], double a) {
    double x = p[0] - centre[0], z = p[2] - centre[2], c = cos(a), s = sin(a);
    p[0] = centre[0] + c * x + s * z;
    p[2] = centre[2] - s * x + c * z;
}

static inline bool jump_is_leg(int j) {
    for (int i = 0; i < JUMP_LEGS; i++) if (JUMP_LEG[i] == j) return true;
    return false;
}

/* Did waist, or both feet, turn further than possible since p, and the head not with them? */
static inline bool jump_seen(const struct jump_past *p, const struct jump_past *n) {
    double w = jump_wrap(n->waist - p->waist), l = jump_wrap(n->left - p->left);
    double r = jump_wrap(n->right - p->right), h = jump_wrap(n->head - p->head);
    bool waist = fabs(w) > JUMP_TURN && fabs(jump_wrap(w - h)) > JUMP_TURN / 2;
    bool feet = fabs(l) > JUMP_TURN && fabs(r) > JUMP_TURN && l * r > 0 && fabs(jump_wrap(l - h)) > JUMP_TURN / 2;
    return waist || feet;
}

/* Once for every skeleton sent, before anything else changes it; now in seconds. */
static inline void jump_fix_apply(struct jump_fix *f, struct pico4_body_joint *j, double now) {
    double dt = now - f->last;
    if (!f->started || dt < 0.0 || dt > 0.5) { /* the first pose, or after a break */
        unsigned events = f->events;
        memset(f, 0, sizeof(*f));
        f->started = true;
        f->start = now;
        f->events = events;
        dt = 0.0;
    }
    f->last = now;

    struct jump_past in = { .t = now, .waist = jump_heading(j[0].global_quat), .left = jump_heading(j[7].global_quat),
                            .right = jump_heading(j[8].global_quat), .head = jump_heading(j[15].global_quat) };
    double feet = in.left + 0.5 * jump_wrap(in.right - in.left);
    bool feet_agree = fabs(jump_wrap(in.right - in.left)) < JUMP_DEG(100);
    double twist = jump_wrap(in.waist - feet);
    bool settled = now - f->start > JUMP_GRACE_S;

    if (settled && !(f->jumped && now - f->event < JUMP_HOLD_S)) {
        const struct jump_past *from = NULL; /* the last pose before the step began */
        for (unsigned k = 1; k <= JUMP_RING && k <= f->n; k++) {
            const struct jump_past *p = &f->past[(f->n - k) % JUMP_RING];
            if (now - p->t > JUMP_WINDOW_S) break;
            if (!from) {
                if (jump_seen(p, &in)) from = p;
            } else if (fabs(jump_wrap(from->waist - p->waist)) > JUMP_DEG(600) * (from->t - p->t)) {
                from = p; /* already on its way here */
            } else {
                break;
            }
        }
        if (from) {
            f->ref = *from;
            f->event = now;
            f->jumped = f->distrust = true;
            f->agree_since = 0.0;
            f->events++;
        }
    }

    /* A waist turned against both feet for long is wrong as well, however it got there. */
    if (settled && !f->distrust && feet_agree && fabs(twist) > JUMP_TWIST) {
        if (f->twist_since == 0.0) f->twist_since = now;
        if (now - f->twist_since > JUMP_TWIST_S) {
            f->distrust = true;
            f->agree_since = 0.0;
            f->events++;
        }
    } else {
        f->twist_since = 0.0;
    }

    const double *head = j[15].global_pos;
    bool hold = f->jumped && now - f->event < JUMP_HOLD_S;
    if (hold) {
        f->turn = jump_wrap(f->ref.out_waist - in.waist);
    } else if (f->distrust && now - f->event > JUMP_FEET_WAIT_S && feet_agree) {
        double err = jump_wrap(feet + f->relation - in.waist - f->turn);
        double over = fabs(err) > JUMP_LOOSE ? err - copysign(JUMP_LOOSE, err) : 0.0;
        double step = over * (1.0 - exp(-dt / 0.8)), most = JUMP_DEG(90) * dt;
        f->turn = jump_wrap(f->turn + fmax(-most, fmin(most, step)));
        if (fabs(jump_wrap(twist - f->relation)) < JUMP_AGREE) {
            if (f->agree_since == 0.0) f->agree_since = now;
            if (now - f->agree_since > 1.0) f->distrust = false; /* Swift is right again */
        } else {
            f->agree_since = 0.0;
        }
    } else if (!f->distrust && f->turn != 0.0) {
        double most = JUMP_DEG(30) * dt;
        f->turn = fabs(f->turn) <= most ? 0.0 : f->turn - copysign(most, f->turn);
    }
    if (!f->distrust && f->turn == 0.0 && feet_agree && fabs(twist) < JUMP_DEG(45)) {
        double to = fmax(-JUMP_DEG(30), fmin(JUMP_DEG(30), twist));
        f->relation += (to - f->relation) * (1.0 - exp(-dt / 3.0));
    }

    /* The trunk turns back around the head as one piece. */
    double hips[2][3];
    memcpy(hips[0], j[1].global_pos, sizeof(hips[0]));
    memcpy(hips[1], j[2].global_pos, sizeof(hips[1]));
    if (f->turn != 0.0) {
        for (int k = 0; k < (int)PICO4_BODY_NUM_JOINTS; k++) {
            if (k == 15 || jump_is_leg(k)) continue;
            jump_turn_around(j[k].global_pos, head, f->turn);
            jump_turn_quat(j[k].global_quat, f->turn);
        }
    }
    double fade = exp(-dt / JUMP_GLIDE_S);
    if (hold) {
        for (int a = 0; a < 3; a++) f->shift[a] = f->ref.pos[a] - j[0].global_pos[a];
    } else if (f->jumped) {
        for (int a = 0; a < 3; a++) f->shift[a] *= fade;
    }
    if (f->jumped)
        for (int k = 0; k < (int)PICO4_BODY_NUM_JOINTS; k++)
            if (k != 15 && !jump_is_leg(k))
                for (int a = 0; a < 3; a++) j[k].global_pos[a] += f->shift[a];

    for (int i = 0; i < JUMP_LEGS; i++) {
        struct pico4_body_joint *g = &j[JUMP_LEG[i]];
        if (i < 2 && f->turn != 0.0) { /* a knee lies between its corrected hip and its ankle */
            for (int a = 0; a < 3; a++) g->global_pos[a] += 0.5 * (j[1 + i].global_pos[a] - hips[i][a]);
            jump_turn_quat(g->global_quat, 0.5 * f->turn);
        }
        if (!f->jumped) continue;
        if (hold) {
            f->leg_turn[i] = jump_wrap(f->ref.leg_head[i] - jump_heading(g->global_quat));
            for (int a = 0; a < 3; a++) f->leg_shift[i][a] = f->ref.leg_pos[i][a] - g->global_pos[a];
        } else {
            f->leg_turn[i] *= fade;
            for (int a = 0; a < 3; a++) f->leg_shift[i][a] *= fade;
        }
        jump_turn_quat(g->global_quat, f->leg_turn[i]);
        for (int a = 0; a < 3; a++) g->global_pos[a] += f->leg_shift[i][a];
    }
    if (f->jumped && !f->distrust && f->turn == 0.0 && now - f->event > 12.0 * JUMP_GLIDE_S) f->jumped = false;

    in.out_waist = jump_heading(j[0].global_quat);
    memcpy(in.pos, j[0].global_pos, sizeof(in.pos));
    for (int i = 0; i < JUMP_LEGS; i++) {
        memcpy(in.leg_pos[i], j[JUMP_LEG[i]].global_pos, sizeof(in.leg_pos[i]));
        in.leg_head[i] = jump_heading(j[JUMP_LEG[i]].global_quat);
    }
    f->past[f->n++ % JUMP_RING] = in;
}

#endif
