/* SPDX-License-Identifier: MIT */
#ifndef PICO4E_TUNING_H
#define PICO4E_TUNING_H

#include "pico4e_shm.h"

#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>

#define PICO4E_DEFAULT_TUNING_PATH "/var/lib/pico4e/tuning.json"
#define PICO4E_DEFAULT_WEB_PORT    8180

typedef struct {
    /* Mouth / Face tuning */
    float jaw_open_gain;        /* 0.5 .. 2.5 (default 1.25) */
    float mouth_expr_gain;      /* 0.5 .. 2.5 (default 1.30) - smile/frown/lips/cheek/jawX */
    float mouth_close_gain;     /* 0.0 .. 1.5 (default 0.65) - lip-seal strength over jaw */
    float funnel_pucker_gain;   /* 0.5 .. 2.5 (default 1.35) */
    float tongue_threshold;     /* 0.02 .. 0.60 (default 0.18) - replaces stock 0.60 cliff */
    float tongue_gain;          /* 0.2 .. 5.0 (default 2.00) */
    float mouth_deadzone;       /* 0.0 .. 0.2 (default 0.02) */
    float mouth_smoothing;      /* 0.0 .. 0.85 (default 0.25) */
    bool  pico_refinements;     /* VRCFTPicoModule mouth refinements (default true) */

    /* Eye & Brow tuning */
    float gaze_scale_x;         /* 0.5 .. 2.0 (default 1.0) */
    float gaze_scale_y;         /* 0.5 .. 2.0 (default 1.0) */
    bool  invert_gaze_x;        /* default false */
    bool  invert_gaze_y;        /* default false */
    float eye_open_gain;        /* 0.5 .. 1.5 (default 1.0) */
    float eye_wide_gain;        /* 0.0 .. 1.5 (default 0.35) */
    float brow_gain;            /* 0.5 .. 2.0 (default 1.20) */
    float eye_smoothing;        /* 0.0 .. 0.85 (default 0.12) */

    /* Output toggles */
    bool  send_eyes;            /* default true (auto-yields if frameeyeosc running) */
    bool  send_face;            /* default true */
    bool  send_vrc_native;      /* /tracking/eye/... + /tracking/face/v1 */
    bool  send_vrcft_float;     /* /avatar/parameters/FT/v2/... */
    bool  send_vrcft_binary;    /* /avatar/parameters/v2/... */

    /* Optional neutral-face baseline offset (subtracted + renormalized on mouth/brow/nose) */
    bool  has_neutral_cal;
    float neutral_offset[PICO_BS_COUNT];
} pico4e_tuning_t;

typedef struct {
    bool     active;
    bool     ir_active;
    bool     worker_streaming;
    bool     frameeyeosc_detected;
    bool     eye_active;
    bool     face_active;
    char     osc_target[80];
    double   ipd_mm;
    double   et_hz;
    double   ft_hz;
    float    frame_mean[3];
    /* Live processed values for UI meters */
    float    left_x, left_y;
    float    right_x, right_y;
    float    open_l, open_r;
    float    jaw_open;
    float    mouth_close;
    float    smile_l, smile_r;
    float    frown_l, frown_r;
    float    funnel, pucker;
    float    cheek_puff_l, cheek_puff_r;
    float    raw_tongue;
    float    tongue_out;
    float    brow_l, brow_r;
    /* Latest raw PICO 52 blendshapes (used by 1-click Calibrate Neutral) */
    float    raw_bs[PICO_BS_COUNT];
    bool     raw_bs_valid;
} pico4e_live_snapshot_t;

typedef struct {
    pthread_mutex_t        mtx;
    pico4e_tuning_t        tuning;
    pico4e_live_snapshot_t snap;
    char                   config_path[256];
    int                    listen_fd;
    uint16_t               port;
    volatile bool          stop;
    pthread_t              thread;
    bool                   running;
} pico4e_web_ctx_t;

void pico4e_tuning_defaults(pico4e_tuning_t *t);
void pico4e_tuning_clamp(pico4e_tuning_t *t);
bool pico4e_tuning_load(pico4e_tuning_t *t, const char *path);
bool pico4e_tuning_save(const pico4e_tuning_t *t, const char *path);
void pico4e_tuning_calibrate_neutral(pico4e_tuning_t *t, const float raw_bs[PICO_BS_COUNT]);
void pico4e_tuning_clear_neutral(pico4e_tuning_t *t);

int  pico4e_web_start(pico4e_web_ctx_t *ctx, const char *config_path, uint16_t port);
void pico4e_web_stop(pico4e_web_ctx_t *ctx);
void pico4e_web_get_tuning(pico4e_web_ctx_t *ctx, pico4e_tuning_t *out);
void pico4e_web_update_snapshot(pico4e_web_ctx_t *ctx, const pico4e_live_snapshot_t *snap);

#endif /* PICO4E_TUNING_H */
