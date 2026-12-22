/* SPDX-License-Identifier: MIT */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include "sit_fix.h"

#define DEG 0.017453292519943295
/* +z is forward. hip = height over the ankles; lean/bend/pitch in degrees, positive = forward. */
static void pose(struct pico4_body_joint *j, double hip, double head_up, double head_fwd, double pitch) {
    static const int back[] = { 0, 3, 6, 9, 12, 15 };
    memset(j, 0, sizeof(*j) * PICO4_BODY_NUM_JOINTS);
    double d = sqrt(head_up * head_up + head_fwd * head_fwd), len = 0.575; /* spine as measured */
    double bulge = 0.0, step = 0.3; /* back bent at spine 2 until its bones add up to len */
    for (int i = 0; i < 40; i++, step /= 2)
        if (hypot(0.4 * d, bulge + step) + hypot(0.6 * d, bulge + step) < len) bulge += step;
    for (int i = 0; i < 6; i++) {
        double t = i / 5.0, b = (i < 3 ? t / 0.4 : (1.0 - t) / 0.6) * bulge;
        j[back[i]].global_pos[1] = hip + head_up * t + b * head_fwd / d;
        j[back[i]].global_pos[2] = head_fwd * t - b * head_up / d;
    }
    double thigh_y = hip - 0.08 - 0.37;
    double z = thigh_y < 0.35 ? sqrt(0.35 * 0.35 - thigh_y * thigh_y) : 0.0;
    for (int s = 0; s < 2; s++) {
        j[1 + s].global_pos[1] = hip - 0.08;
        j[4 + s].global_pos[1] = 0.37; j[4 + s].global_pos[2] = z;
        j[7 + s].global_pos[2] = z;
    }
    j[0].global_quat[0] = cos(pitch * DEG / 2); j[0].global_quat[1] = sin(pitch * DEG / 2);
}
static double pitch_of(const struct pico4_body_joint *j) {
    const double *q = j->global_quat;
    return asin(-2.0 * (q[2] * q[3] - q[0] * q[1])) / DEG;
}
static double head_hip(const struct pico4_body_joint *j) { return sit_dist(j[0].global_pos, j[15].global_pos); }

/* One pose by itself, without a fade. */
static void fix(struct pico4_body_joint *j, double strength) {
    struct sit_fade fresh = { 0 };
    sit_fix_apply(j, strength, &fresh, 1);
}
/* Lift a leg from the hip: thigh and shank keep their lengths, the shank hangs straight down. */
static void lift(struct pico4_body_joint *j, int side, double deg) {
    const double *hip = j[1 + side].global_pos;
    double up = -cos(deg * DEG), fwd = sin(deg * DEG);
    j[4 + side].global_pos[1] = hip[1] + 0.35 * up; j[4 + side].global_pos[2] = hip[2] + 0.35 * fwd;
    j[7 + side].global_pos[1] = j[4 + side].global_pos[1] - 0.37; j[7 + side].global_pos[2] = j[4 + side].global_pos[2];
}
static double moved(const struct pico4_body_joint *a, const struct pico4_body_joint *b) {
    return sit_dist(a[0].global_pos, b[0].global_pos);
}

int main(void) {
    struct pico4_body_joint a[PICO4_BODY_NUM_JOINTS], b[PICO4_BODY_NUM_JOINTS];

    /* Measured 2026-12-22: standing and bowing must come out exactly as they went in. */
    pose(a, 0.80, 0.53, 0.02, -4); memcpy(b, a, sizeof(a)); fix(b, 1); assert(!memcmp(a, b, sizeof(a)));
    pose(a, 0.77, 0.30, 0.42, 38); memcpy(b, a, sizeof(a)); fix(b, 1); assert(!memcmp(a, b, sizeof(a)));
    /* Lying down too, and anything at strength 0. */
    pose(a, 0.05, 0.05, 0.52, 80); memcpy(b, a, sizeof(a)); fix(b, 1); assert(!memcmp(a, b, sizeof(a)));
    pose(a, 0.47, 0.43, 0.05, -30); memcpy(b, a, sizeof(a)); fix(b, 0); assert(!memcmp(a, b, sizeof(a)));

    /* Sitting upright, as measured: hips 0.47, head 0.43 above them, hips rolled back 30. */
    fix(b, 1);
    printf("sitting: head to hips %.2f -> %.2f m, hips lowered %.0f cm, hip pitch %.0f -> %.0f\n", head_hip(a), head_hip(b),
           100 * (a[0].global_pos[1] - b[0].global_pos[1]), pitch_of(a), pitch_of(b));
    fflush(stdout);
    assert(head_hip(b) > 0.52 && head_hip(b) < 0.55);
    assert(pitch_of(b) > -15 && pitch_of(b) < 5);
    assert(!memcmp(a + 1, b + 1, sizeof(a) - sizeof(a[0]))); /* only the waist */
    const double *q = b[0].global_quat;
    assert(fabs(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3] - 1) < 1e-9);

    /* A straight back in a chair needs no move. */
    pose(a, 0.47, 0.53, 0.02, 0); memcpy(b, a, sizeof(a)); fix(b, 1);
    assert(sit_dist(a[0].global_pos, b[0].global_pos) < 0.01);

    /* Sitting down is smooth: no jump between 5 mm steps. */
    double py = 0, pp = 0;
    for (int i = 0; i <= 160; i++) {
        double hip = 0.82 - i * 0.005, t = i / 160.0;
        pose(b, hip, 0.53 - 0.10 * t, 0.03, -30 * t); fix(b, 1);
        double y = b[0].global_pos[1], p = pitch_of(b);
        if (i) assert(fabs(y - py) < 0.02 && fabs(p - pp) < 4);
        py = y; pp = p;
    }
    /* Standing and lifting one leg, as in a kick or a march: the waist stays where it is. */
    for (int deg = 0; deg <= 110; deg += 5) {
        pose(a, 0.80, 0.50, 0.05, -20); lift(a, 1, deg); memcpy(b, a, sizeof(a)); fix(b, 1);
        assert(!memcmp(a, b, sizeof(a)));
    }
    /* Sitting and lifting both legs high within a third of a second, 90 times a second: no jump. */
    struct sit_fade fade = { 0 };
    double most = 0, last = 0;
    for (int i = 0; i < 360; i++) {
        double t = i < 90 ? 0 : i < 120 ? (i - 90) / 30.0 : 1;
        pose(a, 0.47, 0.43, 0.05, -30); lift(a, 0, 85 + 60 * t); lift(a, 1, 85 + 60 * t);
        memcpy(b, a, sizeof(a)); sit_fix_apply(b, 1, &fade, 1 + i * 11111111LL);
        if (i) most = fmax(most, fabs(moved(a, b) - last));
        last = moved(a, b);
    }
    printf("lifting both legs: waist moves at most %.1f mm a frame\n", 1000 * most);
    assert(most < 0.002);
    /* A seated waist that leans sideways and backwards keeps facing the same way. */
    for (int lean = -30; lean <= 30; lean += 5)
        for (int face = -180; face < 180; face += 45) {
            pose(a, 0.47, 0.43, 0.05, -40);
            double c = cos(lean * DEG / 2), n = sin(lean * DEG / 2), *q0 = a[0].global_quat, w = q0[0], x = q0[1];
            double r[4] = { c * w, c * x, n * x, n * w }; /* roll * pitch */
            double cy = cos(face * DEG / 2), sy = sin(face * DEG / 2);
            q0[0] = cy * r[0] - sy * r[2]; q0[1] = cy * r[1] + sy * r[3];
            q0[2] = cy * r[2] + sy * r[0]; q0[3] = cy * r[3] - sy * r[1];
            memcpy(b, a, sizeof(a)); fix(b, 1);
            double d = sit_heading(b[0].global_quat) - sit_heading(a[0].global_quat);
            assert(fabs(remainder(d, 2 * M_PI)) < 1e-9);
            assert(moved(a, b) > 0.05); /* it did correct the pose */
        }
    /* Garbage in does not become NaN out. */
    memset(b, 0, sizeof(b)); fix(b, 1); assert(b[0].global_pos[1] == 0);
    puts("test_sit_fix OK");
    return 0;
}
