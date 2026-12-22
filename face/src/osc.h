/* SPDX-License-Identifier: MIT */
#ifndef PICO4E_OSC_H
#define PICO4E_OSC_H

#include "pico4e_shm.h"
#include "tuning.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define VRC_FACE_V1_LEN 102

typedef struct {
    bool  send_eyes;          /* false when frameeyeosc owns eye OSC */
    bool  send_face;          /* true for 52 ARKit mouth/brow/cheek/tongue expressions */
    bool  send_vrc_native;    /* /tracking/eye/... and /tracking/face/v1 */
    bool  send_vrcft_float;   /* /avatar/parameters/FT/v2/... */
    bool  send_vrcft_binary;  /* /avatar/parameters/v2/... (binary bools + core floats) */
    bool  invert_gaze_x;
    bool  invert_gaze_y;
} pico4e_osc_opts_t;

typedef struct {
    float left_x, left_y;
    float right_x, right_y;
    float comb_x, comb_y;
    float open_l, open_r;         /* 0..1 */
    float lid_v2_l, lid_v2_r;     /* 0 closed, 0.75 neutral open, 1.0 wide */
    float pupil_dilation;         /* 0..1, 0.5 neutral */
    float pupil_mm_l, pupil_mm_r; /* mm (0 if unavailable) */
    bool  eye_active;
    bool  face_active;
    float bs[PICO_BS_COUNT];
    /* Refined directional expressions (VRCFTPicoModule rules) */
    float cheek_puff_l, cheek_puff_r;
    float lip_funnel_l, lip_funnel_r;
    float smile_pull_l, smile_pull_r;
    float smile_slant_l, smile_slant_r;
    float frown_l, frown_r;
    float brow_l, brow_r;
} pico4e_tracking_state_t;

/* OSC 1.0 message/bundle builder */
typedef struct {
    uint8_t buf[1400];
    size_t  len;
    int     msg_count;
} osc_bundle_t;

void osc_bundle_init(osc_bundle_t *b);
bool osc_bundle_add_float(osc_bundle_t *b, const char *addr, float v);
bool osc_bundle_add_bool(osc_bundle_t *b, const char *addr, bool v);
bool osc_bundle_add_floats(osc_bundle_t *b, const char *addr, const float *vals, int count);
bool osc_bundle_add_blob(osc_bundle_t *b, const char *addr, const uint8_t *data, size_t len);

/* Convert head-relative -Z forward gaze direction to normalized [-1, 1] (+/-45 deg) */
void pico4e_gaze_vec_to_angles(const float dir[3], bool inv_x, bool inv_y, float *out_x, float *out_y);

/* Build normalized state from latest ET + FT samples with optional tuning */
void pico4e_build_tracking_state_tuned(const pico4e_eye_sample_t *eye,
                                       const pico4e_face_sample_t *face,
                                       const pico4e_tuning_t *tuning,
                                       pico4e_tracking_state_t *out);

/* Convenience wrapper using unity gains (used by tests/CLI) */
void pico4e_build_tracking_state(const pico4e_eye_sample_t *eye,
                                 const pico4e_face_sample_t *face,
                                 bool invert_x,
                                 bool invert_y,
                                 pico4e_tracking_state_t *out);

/* Smooth tracking state at 60 Hz between ET/FT samples */
void pico4e_smooth_tracking_state(pico4e_tracking_state_t *cur,
                                  const pico4e_tracking_state_t *target,
                                  float eye_smoothing,
                                  float mouth_smoothing,
                                  bool reset);

/* Build VRChat /tracking/face/v1 102-byte Unified Expressions blob */
void pico4e_build_vrc_face_blob(const pico4e_tracking_state_t *st, uint8_t blob[VRC_FACE_V1_LEN]);

/* Delta-tracked OSC sender */
typedef struct {
    int   sock_fd;
    float last_vals[128];
    bool  last_valid[128];
    bool  last_eye_active;
    bool  last_face_active;
    uint64_t last_full_refresh_ms;
} pico4e_osc_sender_t;

void pico4e_osc_sender_init(pico4e_osc_sender_t *s);
void pico4e_osc_sender_reset_cache(pico4e_osc_sender_t *s);
int  pico4e_osc_send_frame(pico4e_osc_sender_t *s,
                           int sock_fd,
                           const pico4e_tracking_state_t *st,
                           const pico4e_osc_opts_t *opts,
                           uint64_t now_ms);

#endif /* PICO4E_OSC_H */
