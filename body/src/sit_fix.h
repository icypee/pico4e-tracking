/* SPDX-License-Identifier: MIT */
/*
 * Straightens the waist pose sent to the PC while the user sits.
 *
 * With one waist and two ankle trackers Swift puts the hips of a seated user too close to the head
 * and rolled back, and an avatar's spine folds into a slouch between the two. A seated back is
 * nearly as long as a standing one, so this moves the hips away from the head until the skeleton's
 * own back length fits, and turns them part of the way in line with the back. It fades in with bent
 * knees and out again near the floor. Standing, bowing and lying poses pass through unchanged.
 *
 * It must not follow the legs: the lower foot decides whether the user sits, so that lifting one
 * changes nothing, it fades in and out slowly, and it never turns the waist to the side.
 */
#ifndef PICO4E_SIT_FIX_H
#define PICO4E_SIT_FIX_H

#include <math.h>
#include <string.h>
#include "pico4_body_shm.h"

#define SIT_BACK_STRAIGHT 0.93 /* head-to-hip distance over the bones between, as Swift has it standing */
#define SIT_MAX_MOVE_M    0.12
#define SIT_TURN_SHARE    0.6
#define SIT_FADE_PER_S    0.5  /* two seconds from off to on */

/* How far the correction is faded in; one for each reader, all zero at the start. */
struct sit_fade {
    double  weight;
    int64_t at_ns;
};

static inline double sit_dist(const double a[3], const double b[3]) {
    double x = a[0] - b[0], y = a[1] - b[1], z = a[2] - b[2];
    return sqrt(x * x + y * y + z * z);
}

static inline double sit_ramp(double v, double lo, double hi) {
    double t = (v - lo) / (hi - lo);
    t = t < 0.0 ? 0.0 : t > 1.0 ? 1.0 : t;
    return t * t * (3.0 - 2.0 * t);
}

/* 0 = standing or on the floor, 1 = sitting: hip height over the ankles against leg length. */
static inline double sit_weight(const struct pico4_body_joint *j) {
    double leg = sit_dist(j[1].global_pos, j[4].global_pos) + sit_dist(j[4].global_pos, j[7].global_pos);
    if (!(leg > 0.3 && leg < 1.5)) return 0.0;
    double hip = j[0].global_pos[1] - fmin(j[7].global_pos[1], j[8].global_pos[1]);
    double r = hip / leg; /* about 1.1 standing, 0.65 on a chair */
    return (1.0 - sit_ramp(r, 0.78, 0.95)) * sit_ramp(r, 0.20, 0.38);
}

/* Follow the pose's weight at a limited speed. After a break (a new calibration) take it as it is. */
static inline double sit_fade_to(struct sit_fade *f, double target, int64_t now_ns) {
    double dt = (now_ns - f->at_ns) / 1e9;
    if (f->at_ns == 0 || dt < 0.0 || dt > 1.0) {
        f->weight = target;
    } else {
        double step = SIT_FADE_PER_S * dt;
        f->weight += fmax(-step, fmin(step, target - f->weight));
    }
    f->at_ns = now_ns;
    return f->weight;
}

/* The way the pelvis faces, seen from above. */
static inline double sit_heading(const double q[4]) {
    return atan2(2.0 * (q[1] * q[3] + q[0] * q[2]), 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]));
}

/* strength 0..1; changes only joints[0] (the waist). */
static inline void sit_fix_apply(struct pico4_body_joint *j, double strength, struct sit_fade *fade, int64_t now_ns) {
    static const int back[] = { 0, 3, 6, 9, 12, 15 }; /* pelvis, spine 1-3, neck, head */
    double w = sit_fade_to(fade, sit_weight(j), now_ns) * strength;
    if (!(w > 0.001)) return;

    double len = 0.0;
    for (int i = 0; i < 5; i++) len += sit_dist(j[back[i]].global_pos, j[back[i + 1]].global_pos);
    double *p = j[0].global_pos, *q = j[0].global_quat; /* q = w,x,y,z */
    const double *h = j[15].global_pos;
    double d = sit_dist(h, p);
    if (!(len > 0.3 && len < 0.9 && d > 0.15)) return;

    double up[3] = { (h[0] - p[0]) / d, (h[1] - p[1]) / d, (h[2] - p[2]) / d };
    double move = SIT_BACK_STRAIGHT * len - d;
    move = (move < 0.0 ? 0.0 : move > SIT_MAX_MOVE_M ? SIT_MAX_MOVE_M : move) * w;
    for (int k = 0; k < 3; k++) p[k] -= up[k] * move;

    /* Turn the pelvis' up axis part of the way towards the head, by the shortest arc. */
    double u[3] = { 2.0 * (q[1] * q[2] - q[0] * q[3]), 1.0 - 2.0 * (q[1] * q[1] + q[3] * q[3]),
                    2.0 * (q[2] * q[3] + q[0] * q[1]) };
    double ax[3] = { u[1] * up[2] - u[2] * up[1], u[2] * up[0] - u[0] * up[2], u[0] * up[1] - u[1] * up[0] };
    double s = sqrt(ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2]);
    double c = u[0] * up[0] + u[1] * up[1] + u[2] * up[2];
    if (s < 1e-6 || c < 0.0) return;
    double half = 0.5 * atan2(s, c) * SIT_TURN_SHARE * w, f = sin(half) / s;
    double r[4] = { cos(half), ax[0] * f, ax[1] * f, ax[2] * f }, o[4];
    o[0] = r[0] * q[0] - r[1] * q[1] - r[2] * q[2] - r[3] * q[3];
    o[1] = r[0] * q[1] + r[1] * q[0] + r[2] * q[3] - r[3] * q[2];
    o[2] = r[0] * q[2] - r[1] * q[3] + r[2] * q[0] + r[3] * q[1];
    o[3] = r[0] * q[3] + r[1] * q[2] - r[2] * q[1] + r[3] * q[0];
    /* The shortest arc also turns a waist that leans sideways: turn it back to where it faced. */
    double turn = 0.5 * (sit_heading(q) - sit_heading(o)), ct = cos(turn), st = sin(turn);
    q[0] = ct * o[0] - st * o[2];
    q[1] = ct * o[1] + st * o[3];
    q[2] = ct * o[2] + st * o[0];
    q[3] = ct * o[3] - st * o[1];
}

#endif
