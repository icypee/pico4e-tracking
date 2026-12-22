/*
 * Shared-memory ABI between host glibc pico4e-bodyd and Bionic pico4e-body-worker.
 * Plain C11 with fixed-size types so the exact same layout compiles cleanly under
 * both host glibc and Android Bionic (-nostdlib).
 */
#ifndef PICO4_BODY_SHM_H
#define PICO4_BODY_SHM_H

#include <stdint.h>

#define PICO4_BODY_SHM_PATH      "/dev/shm/pico4-body.mmap"
#define PICO4_BODY_SHM_MAGIC     0x003159444F423450ULL /* "P4BODY1\0" */
#define PICO4_BODY_SHM_VER       2u

#define PICO4_BODY_MAX_TRACKERS  3u
#define PICO4_BODY_NUM_JOINTS    24u
#define PICO4_BODY_SN_MAX        24u   /* Must stay < 23 chars for libc++ SSO */
#define PICO4_BODY_CALIB_FLOATS  112u

/* Calibration commands sent from daemon -> worker */
#define PICO4_CALIB_CMD_STOP     0
#define PICO4_CALIB_CMD_START    1
#define PICO4_CALIB_CMD_RESET    2
#define PICO4_CALIB_CMD_QUERY    3

/* Worker ready states */
#define PICO4_WORKER_INIT        0
#define PICO4_WORKER_READY       1
#define PICO4_WORKER_FATAL      -1

struct pico4_body_tracker_cfg {
    uint32_t active;           /* 1 = register & feed this tracker */
    uint32_t calib_valid;      /* 1 = pass calib_floats; 0 = use built-in Swift 2.0 defaults */
    uint32_t calib_count;      /* number of valid floats in calib_floats (e.g. 96) */
    uint32_t range_flag;       /* 0 = standard +/-2000 dps & +/-16g; 1 = 2x high range */
    char     sn[PICO4_BODY_SN_MAX];
    float    calib_floats[PICO4_BODY_CALIB_FLOATS];
};

struct pico4_body_joint {
    int32_t  bone_id;          /* XrBodyJointBD index 0..23 */
    uint32_t action;           /* alg_bone_info +328 action/tracking flags */
    int64_t  local_ts_ns;      /* alg_bone_info +8 */
    double   local_pos[3];     /* alg_bone_info +16..+39 */
    double   local_quat[4];    /* alg_bone_info +40..+71: (qw, qx, qy, qz) */
    int64_t  global_ts_ns;     /* alg_bone_info +120 */
    double   global_pos[3];    /* alg_bone_info +128..+151 */
    double   global_quat[4];   /* alg_bone_info +152..+183: (qw, qx, qy, qz) */
};

struct pico4_body_shm {
    uint64_t magic;
    uint32_t version;
    uint32_t reserved0;

    int32_t  daemon_pid;
    int32_t  worker_pid;
    int32_t  worker_ready;     /* PICO4_WORKER_* */
    uint32_t shutdown_req;     /* daemon sets 1 to stop worker cleanly */
    int64_t  worker_heartbeat_ns;

    /* Configuration (daemon writes fields, then bumps config_seq) */
    uint32_t config_seq;
    uint32_t config_ack;
    float    human_height_cm;  /* centimetres, e.g. 170.0f */
    int32_t  pelvis_mode;      /* 0 = back waist (behind), 1 = front waist (default) */
    int32_t  swift_mode;       /* 1 = full body */
    int32_t  tracker_mode;     /* 3 = 200Hz (or 2 = 200Hz-Mode2) */
    struct pico4_body_tracker_cfg trackers[PICO4_BODY_MAX_TRACKERS];

    /* Wear calibration command mailbox (daemon -> worker) */
    uint32_t calib_cmd_seq;
    uint32_t calib_cmd_ack;
    int32_t  calib_cmd;        /* PICO4_CALIB_CMD_* */
    int32_t  reserved1;

    /* Live wear calibration state (worker -> daemon) */
    int32_t  wear_calib_active;/* 1 while calibration run is active */
    int32_t  wear_calib_state; /* 0=uncalibrated, 1=calibrated, 2=calibrating, <0 or >2=err */
    int32_t  wear_calib_err;   /* raw code from getAlgorithmWearCalibResult */
    int32_t  wear_calib_cb_state;
    int32_t  wear_calib_cb_exc;
    uint32_t wear_calib_result_seq;
    int32_t  tracker_role[PICO4_BODY_MAX_TRACKERS]; /* role int per tracker, -1=unknown */
    int32_t  reserved2;

    /* Latest 24-joint skeleton (seqlock: odd=writing, even=stable) */
    uint64_t bones_seq;
    uint64_t bones_cb_count;
    int64_t  bones_update_ns;
    float    latency_ms;
    uint32_t reserved3;
    struct pico4_body_joint joints[PICO4_BODY_NUM_JOINTS];

    /* Diagnostics counters (worker -> daemon) */
    uint64_t head_poses_seen;
    uint64_t frames_fed;
    uint64_t tracker_frames_fed[PICO4_BODY_MAX_TRACKERS];
    uint64_t frames_skipped_tid0;
    uint64_t tracker_imu_fed[PICO4_BODY_MAX_TRACKERS];
    uint64_t tracker_quat_fed[PICO4_BODY_MAX_TRACKERS];
    uint64_t ble_recs_skipped;
    uint32_t last_rec_type[PICO4_BODY_MAX_TRACKERS];
    uint32_t last_rec_len[PICO4_BODY_MAX_TRACKERS];
};

#endif /* PICO4_BODY_SHM_H */
