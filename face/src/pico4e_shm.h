/* SPDX-License-Identifier: MIT */
#ifndef PICO4E_SHM_H
#define PICO4E_SHM_H

#include <stddef.h>
#include <stdint.h>

#define PICO4E_SHM_PATH         "/dev/shm/pico4e-eyeface.shm"
#define PICO4E_SHM_MAGIC        0x50344546U /* "P4EF" */
#define PICO4E_SHM_VERSION      1U

/* Valve Steam Frame /dev/shm/eye-server.mmap ABI v5 (verified against frameeyeosc) */
#define STEAM_EYE_MMAP_PATH     "/dev/shm/eye-server.mmap"
#define STEAM_EYE_ABI_VERSION   5U
#define STEAM_EYE_MMAP_SIZE     0x4f21fU
#define STEAM_EYE_RECORD_OFFSET 0x157U

typedef struct {
    uint32_t version;               /* +0x00 = 5 */
    uint32_t initialized;           /* +0x04 = 1 */
    uint8_t  metadata_mutex[0x30];  /* +0x08: glibc pthread_mutex_t (48 bytes on aarch64) */
    uint32_t sequence;              /* +0x38: futex word incremented on each sample */
    uint32_t metadata_requested;    /* +0x3c: set to 1 by readers (Steam Link / frameeyeosc) */
} steam_eye_header_t;

typedef struct __attribute__((packed)) {
    uint32_t producer_state;        /* +0x00: 1 when valid eyes tracked, 0 otherwise */
    uint8_t  sample_flag;           /* +0x04: 1 */
    double   sample_time;           /* +0x05: monotonic seconds */
    float    gaze_direction[2][3];  /* +0x0d: [L, R], head-relative, -Z forward */
    float    gaze_cov_diag[2][3];   /* +0x25 */
    float    fixation_point[3];     /* +0x3d: head-relative, -Z forward, meters */
    float    pre_fusion_gaze[2][3]; /* +0x49 */
    float    pre_fusion_cov[2][3];  /* +0x61 */
    float    openness[2];           /* +0x79: [L, R], 0=closed .. 1=open */
    float    estimate_extra[8];     /* +0x81 */
    uint8_t  reserved[0xe1b];       /* +0xa1..0xebb */
} steam_eye_record_t;

_Static_assert(offsetof(steam_eye_header_t, metadata_mutex) == 0x08, "mutex offset");
_Static_assert(offsetof(steam_eye_header_t, sequence) == 0x38, "sequence offset");
_Static_assert(offsetof(steam_eye_header_t, metadata_requested) == 0x3c, "requested offset");
_Static_assert(offsetof(steam_eye_record_t, sample_time) == 0x05, "sample_time offset");
_Static_assert(offsetof(steam_eye_record_t, gaze_direction) == 0x0d, "gaze_direction offset");
_Static_assert(offsetof(steam_eye_record_t, fixation_point) == 0x3d, "fixation_point offset");
_Static_assert(offsetof(steam_eye_record_t, openness) == 0x79, "openness offset");
_Static_assert(sizeof(steam_eye_record_t) == 0xebc, "steam_eye_record_t size");

/* Exact PICO 4 Pro / Enterprise 72-float blendshape indices (verified in binary & SDK) */
enum pico_bs_idx {
    PICO_BS_EYE_LOOK_DOWN_L   = 0,
    PICO_BS_NOSE_SNEER_L      = 1,
    PICO_BS_EYE_LOOK_IN_L     = 2,
    PICO_BS_BROW_INNER_UP     = 3,
    PICO_BS_BROW_DOWN_R       = 4,
    PICO_BS_MOUTH_CLOSE       = 5,
    PICO_BS_MOUTH_LOWER_DOWN_R = 6,
    PICO_BS_JAW_OPEN          = 7,
    PICO_BS_MOUTH_UPPER_UP_R  = 8,
    PICO_BS_MOUTH_SHRUG_UPPER = 9,
    PICO_BS_MOUTH_FUNNEL      = 10,
    PICO_BS_EYE_LOOK_IN_R     = 11,
    PICO_BS_EYE_LOOK_DOWN_R   = 12,
    PICO_BS_NOSE_SNEER_R      = 13,
    PICO_BS_MOUTH_ROLL_UPPER  = 14,
    PICO_BS_JAW_RIGHT         = 15,
    PICO_BS_BROW_DOWN_L       = 16,
    PICO_BS_MOUTH_SHRUG_LOWER = 17,
    PICO_BS_MOUTH_ROLL_LOWER  = 18,
    PICO_BS_MOUTH_SMILE_L     = 19,
    PICO_BS_MOUTH_PRESS_L     = 20,
    PICO_BS_MOUTH_SMILE_R     = 21,
    PICO_BS_MOUTH_PRESS_R     = 22,
    PICO_BS_MOUTH_DIMPLE_R    = 23,
    PICO_BS_MOUTH_LEFT        = 24,
    PICO_BS_JAW_FORWARD       = 25,
    PICO_BS_EYE_SQUINT_L      = 26,
    PICO_BS_MOUTH_FROWN_L     = 27,
    PICO_BS_EYE_BLINK_L       = 28,
    PICO_BS_CHEEK_SQUINT_L    = 29,
    PICO_BS_BROW_OUTER_UP_L   = 30,
    PICO_BS_EYE_LOOK_UP_L     = 31,
    PICO_BS_JAW_LEFT          = 32,
    PICO_BS_MOUTH_STRETCH_L   = 33,
    PICO_BS_MOUTH_PUCKER      = 34,
    PICO_BS_EYE_LOOK_UP_R     = 35,
    PICO_BS_BROW_OUTER_UP_R   = 36,
    PICO_BS_CHEEK_SQUINT_R    = 37,
    PICO_BS_EYE_BLINK_R       = 38,
    PICO_BS_MOUTH_UPPER_UP_L  = 39,
    PICO_BS_MOUTH_FROWN_R     = 40,
    PICO_BS_EYE_SQUINT_R      = 41,
    PICO_BS_MOUTH_STRETCH_R   = 42,
    PICO_BS_CHEEK_PUFF        = 43,
    PICO_BS_EYE_LOOK_OUT_L    = 44,
    PICO_BS_EYE_LOOK_OUT_R    = 45,
    PICO_BS_EYE_WIDE_R        = 46,
    PICO_BS_EYE_WIDE_L        = 47,
    PICO_BS_MOUTH_RIGHT       = 48,
    PICO_BS_MOUTH_DIMPLE_L    = 49,
    PICO_BS_MOUTH_LOWER_DOWN_L = 50,
    PICO_BS_TONGUE_OUT        = 51,
    /* Unused PICO slot 52 carries unclamped mouth.pd raw TongueOut (before 0.60 cliff) */
    PICO_BS_RAW_TONGUE_OUT    = 52,
    PICO_BS_COUNT             = 72
};

/* Lock-free IPC shared between Bionic worker and glibc daemon */
typedef struct {
    uint8_t  openness_valid;
    uint8_t  gaze_dir_valid;
    uint8_t  gaze_pt_valid;
    uint8_t  pupil_diam_valid;
    float    openness;
    float    gaze_dir[3];
    float    gaze_pt[3];
    float    pupil_diam;
    float    pupil_pos[2];
} pico4e_eye_side_t;

typedef struct {
    int64_t           timestamp_ns;
    pico4e_eye_side_t left;
    pico4e_eye_side_t right;
    uint8_t           comb_gaze_dir_valid;
    uint8_t           comb_gaze_pt_valid;
    uint8_t           conv_dist_valid;
    uint8_t           ipd_valid;
    float             comb_gaze_dir[3];
    float             comb_gaze_pt[3];
    float             conv_dist;
    float             ipd;
} pico4e_eye_sample_t;

typedef struct {
    int64_t timestamp_ns;
    float   blendshapes[PICO_BS_COUNT];
    float   eyes_valid;
    float   mouth_valid;
} pico4e_face_sample_t;

typedef struct {
    uint32_t magic;
    uint32_t version;

    /* Written by host glibc daemon -> read by Bionic worker */
    volatile uint32_t capture_enable;     /* 1 = IR on + capture + track; 0 = idle/IR off */
    volatile uint32_t ipd_hundredths_mm;  /* e.g. 6350 for 63.50 mm */
    volatile uint32_t stop_requested;     /* 1 = clean exit */

    /* Worker telemetry */
    volatile uint32_t worker_ready;
    volatile uint32_t worker_streaming;
    volatile uint32_t ir_active;
    volatile uint64_t frames_captured;
    volatile uint64_t et_callbacks;
    volatile uint64_t ft_callbacks;
    float             frame_mean[3];      /* L, R, Mouth pixel mean (0..255) */

    /* Seqlock-protected latest eye sample (odd = write in progress, even = stable) */
    volatile uint32_t   eye_seq;
    pico4e_eye_sample_t eye;

    /* Seqlock-protected latest face sample */
    volatile uint32_t    face_seq;
    pico4e_face_sample_t face;
} pico4e_shm_t;

#endif /* PICO4E_SHM_H */
