/* SPDX-License-Identifier: MIT */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include "jump_fix.h"

#define HZ 85.0
#define N ((int)PICO4_BODY_NUM_JOINTS)
typedef struct pico4_body_joint body[PICO4_BODY_NUM_JOINTS];
static struct jump_fix f;
static double now;
static body in, out;

/* A standing body; trunk, legs and head each face their own way (degrees), all around the head. */
static void pose(body j, double trunk, double legs, double head) {
    static const double at[24][3] = {
        { 0, .9, .02 }, { -.08, .85, 0 }, { .08, .85, 0 }, { 0, 1.0, 0 }, { -.09, .47, .05 }, { .09, .47, .05 }, { 0, 1.15, 0 },
        { -.1, .08, 0 }, { .1, .08, 0 }, { 0, 1.25, 0 }, { -.1, .02, .1 }, { .1, .02, .1 }, { 0, 1.4, 0 }, { -.05, 1.38, 0 },
        { .05, 1.38, 0 }, { .02, 1.5, .03 }, { -.18, 1.35, 0 }, { .18, 1.35, 0 }, { -.2, 1.1, 0 }, { .2, 1.1, 0 }, { -.2, .9, .1 },
        { .2, .9, .1 }, { -.2, .8, .12 }, { .2, .8, .12 } };
    memset(j, 0, sizeof(body));
    for (int k = 0; k < N; k++) {
        memcpy(j[k].global_pos, at[k], sizeof(at[k]));
        j[k].global_quat[0] = cos(.1); j[k].global_quat[1] = sin(.1);
        double a = JUMP_DEG(k == 15 ? head : jump_is_leg(k) ? legs : trunk);
        jump_turn_around(j[k].global_pos, at[15], a);
        jump_turn_quat(j[k].global_quat, a);
    }
}
static double deg(int k) { return jump_heading(out[k].global_quat) / JUMP_DEG(1); }
static double off(double a, double b) { return fabs(remainder(a - b, 360)); }
static void step(double trunk, double legs, double head) {
    now += 1 / HZ;
    pose(in, trunk, legs, head);
    memcpy(out, in, sizeof(body));
    jump_fix_apply(&f, out, now);
    for (int k = 0; k < N; k++) {
        double n = 0;
        for (int a = 0; a < 4; a++) n += out[k].global_quat[a] * out[k].global_quat[a];
        assert(fabs(n - 1) < 1e-6);
        for (int a = 0; a < 3; a++) assert(fabs(out[k].global_pos[a]) < 3);
    }
}
static bool untouched(void) { return !memcmp(in, out, sizeof(body)); }
static void start(double relation) {
    memset(&f, 0, sizeof(f)); now = 100;
    for (int i = 0; i < 12 * HZ; i++) { step(relation, 0, 0); assert(untouched()); }
}

int main(void) {

    /* Real movement goes through to the last bit: walking, twisting, spinning at 600 degrees/s both ways. */
    start(-15);
    for (int i = 0; i < 20 * HZ; i++) {
        double t = i / HZ;
        step(-15 + 50 * sin(5 * t), 30 * sin(5 * t + .5), 80 * sin(6 * t));
        assert(untouched());
    }
    for (int way = -1; way <= 1; way += 2) {
        start(0);
        for (int i = 0; i < 6 * HZ; i++) { double a = way * 600 * i / HZ; step(a, a - 10, a + 20); assert(untouched()); }
    }
    assert(f.events == 0);

    /* The headset is recentred: everything turns with the head, which is right. */
    start(0);
    for (int i = 0; i < 5 * HZ; i++) { step(120, 120, 120); assert(untouched()); }
    /* Swift's first jumps after a calibration are right too. */
    memset(&f, 0, sizeof(f)); now = 200;
    for (int i = 0; i < 4 * HZ; i++) { double a = i < HZ ? 0 : 48; step(a, a, 0); assert(untouched()); }

    /* The recorded failure, in steps of 1 to 6 poses, both ways: the waist stays, then follows the feet. */
    for (int way = -1; way <= 1; way += 2)
        for (int parts = 1; parts <= 6; parts++) {
            start(-15);
            double w = deg(0), most = 0, foot = deg(10), foot_most = 0;
            for (int i = 0; i < 10 * HZ; i++) {
                double u = fmin(1, (i + 1.0) / parts), t = i / HZ;
                double legs = 33 + (80 - 33) * exp(-t / .25);
                step(-15 + way * 115 * u, way * legs * u, 0);
                most = fmax(most, off(deg(0), w)); w = deg(0);
                foot_most = fmax(foot_most, off(deg(10), foot)); foot = deg(10);
                if (t < 1.0 && i >= parts) assert(off(deg(0), -15) < 1);
            }
            printf("jump %+d in %d poses: largest step sent, waist %.0f, feet %.0f degrees; ends %.0f from the feet's side\n",
                   way * 115, parts, most, foot_most, off(deg(0), way * 33 - 15));
            assert(f.events == 1 && f.distrust);
            assert(off(deg(0), way * 33 - 15) < 14);
            assert(most < (parts < 4 ? 40 : 42) && off(deg(10), way * 33) < 2);
            /* Hips stay over the feet: the trunk turned as one piece, 8 cm at most from where it belongs. */
            body want; pose(want, deg(0), way * 33, 0);
            double d = 0;
            for (int a = 0; a < 3; a++) d += pow(want[0].global_pos[a] - out[0].global_pos[a], 2);
            assert(sqrt(d) < 0.01);

            /* The waist's own movement still goes through meanwhile. */
            double before = deg(0);
            for (int i = 0; i < 0.3 * HZ; i++) step(way * 115 - 15 + 30 * i / HZ / 0.3, way * 33, 0);
            assert(off(deg(0), before) > 12);

            /* Swift finds back by itself, in a jump: no jump is sent, and it is left alone again. */
            most = 0; w = deg(0);
            for (int i = 0; i < 25 * HZ; i++) { step(way * 33 - 15, way * 33, 0); most = fmax(most, off(deg(0), w)); w = deg(0); }
            printf("  Swift finds back: largest step sent %.1f, distrust %d jumped %d turn %.2f\n", most, f.distrust, f.jumped, f.turn / JUMP_DEG(1));
            assert(most < 3 && !f.distrust && !f.jumped && untouched());
        }

    /* A waist that crept round against both feet is brought back too, but not one crossing them briefly. */
    start(0);
    for (int i = 0; i < 1.5 * HZ; i++) { step(fmin(95, 200 * i / HZ), 0, 0); assert(untouched()); }
    for (int i = 0; i < 5 * HZ; i++) { step(fmax(0, 95 - 200 * i / HZ), 0, 0); assert(untouched()); }
    assert(f.events == 0);
    for (int i = 0; i < 9 * HZ; i++) step(fmin(95, 200 * i / HZ), 0, 0);
    assert(f.distrust && off(deg(0), f.relation / JUMP_DEG(1)) < 14);

    /* A break, as in a new calibration, forgets everything. */
    now += 3; step(70, 0, 0); assert(untouched());
    /* Garbage in does not become NaN out. */
    memset(out, 0, sizeof(body)); jump_fix_apply(&f, out, now + .01); assert(out[0].global_pos[1] == 0);
    puts("test_jump_fix OK");
    return 0;
}
