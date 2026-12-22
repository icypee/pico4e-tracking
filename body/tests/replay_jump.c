/* SPDX-License-Identifier: MIT */
/* Runs jump_fix.h over a recording of bodyrec.c: replay_jump <bodyrec.csv> > out.csv (waist, ankles; radians, metres) */
#include <stdio.h>
#include <stdlib.h>
#include "jump_fix.h"

int main(int argc, char **argv) {
    FILE *in = argc > 1 ? fopen(argv[1], "r") : NULL;
    if (!in) return 1;
    char line[2048];
    struct jump_fix f = { 0 };
    double offset = 0;
    int skip = 0;
    puts("time,raw,out,rawl,outl,rawr,outr,head,x,y,z,ox,oy,oz,distrust,events");
    while (fgets(line, sizeof(line), in)) {
        double v[64]; int n = 0;
        for (char *p = strtok(line, ","); p && n < 64; p = strtok(NULL, ","), n++)
            v[n] = n == 10 || n == 18 || n == 26 || n == 34 ? 0 : atof(p); /* those four are flags */
        if (n < 49 || v[2] != 1 || v[1] > 500) { skip++; continue; } /* only while calibrated */
        struct pico4_body_joint j[PICO4_BODY_NUM_JOINTS];
        memset(j, 0, sizeof(j));
        for (int k = 0; k < (int)PICO4_BODY_NUM_JOINTS; k++) j[k].global_quat[0] = 1;
        static const int id[] = { 0, 7, 8, 15 };
        for (int i = 0; i < 4; i++) {
            for (int a = 0; a < 3; a++) j[id[i]].global_pos[a] = v[11 + 8 * i + a];
            for (int a = 0; a < 4; a++) j[id[i]].global_quat[a] = v[14 + 8 * i + a];
        }
        struct pico4_body_joint o[PICO4_BODY_NUM_JOINTS];
        memcpy(o, j, sizeof(o));
        if (!offset) offset = v[0];
        jump_fix_apply(&f, o, v[0] - offset + 1);
        printf("%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%u\n", v[0],
               jump_heading(j[0].global_quat), jump_heading(o[0].global_quat), jump_heading(j[7].global_quat), jump_heading(o[7].global_quat),
               jump_heading(j[8].global_quat), jump_heading(o[8].global_quat), jump_heading(j[15].global_quat),
               j[0].global_pos[0], j[0].global_pos[1], j[0].global_pos[2], o[0].global_pos[0], o[0].global_pos[1], o[0].global_pos[2], f.distrust, f.events);
    }
    fprintf(stderr, "%d rows not calibrated, skipped\n", skip);
    return 0;
}
