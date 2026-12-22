/*
 * pico4e-body-worker: Bionic AArch64 worker running stock Swift 2.0 body tracking
 * (libpico_controller_tracking.pxr.so + libAlgSwiftBodyPose.so + libbytenn.so)
 * inside a private mount namespace via /var/lib/pico4e/pico4e-body-launch.
 *
 * Reads live 25 Hz 4-camera IR LED frames, SLAM head poses, and 200+ Hz ble_mcu
 * tracker IMU+quaternion packets from /dev/shm/pico4-swift.mmap, feeds Swift 2.0,
 * handles 2-second look-down wear calibration, and publishes 24-joint body poses
 * at up to 200 Hz to /dev/shm/pico4-body.mmap.
 *
 * Built with -nostdlib against Bionic libc.so + libdl.so (zero glibc deps).
 */
#include "pico4_swift_shm.h"
#include "pico4_body_shm.h"
#include "restart_fix.h"

#include <stddef.h>
#include <stdint.h>

/* ---- Minimal Bionic libc / libdl declarations (all @LIBC / @LIBC) ---- */
extern void *dlopen(const char *path, int flags);
extern void *dlsym(void *handle, const char *sym);
extern const char *dlerror(void);
extern int   open(const char *path, int flags, ...);
extern int   close(int fd);
extern int   dup(int oldfd);
extern int   dup2(int oldfd, int newfd);
extern int   ftruncate(int fd, long length);
extern void *mmap(void *addr, size_t len, int prot, int flags, int fd, long offset);
extern int   munmap(void *addr, size_t len);
extern int   dprintf(int fd, const char *fmt, ...);
extern int   snprintf(char *buf, size_t sz, const char *fmt, ...);
extern int   usleep(unsigned int usec);
extern int   getpid(void);
extern void *memcpy(void *dst, const void *src, size_t n);
extern void *memset(void *dst, int c, size_t n);
extern size_t strlen(const char *s);
extern int   strcmp(const char *a, const char *b);
extern void (*signal(int sig, void (*handler)(int)))(int);
extern void  _exit(int status);

struct timespec_bionic {
    long tv_sec;
    long tv_nsec;
};
extern int clock_gettime(int clk_id, struct timespec_bionic *tp);

/* Bionic __libc_init CRT entry */
extern void __libc_init(void *raw_args, void (*onexit)(void),
                        int (*slingshot)(int, char **, char **),
                        void *const *structors);

#define RTLD_NOW        0x00002
#define RTLD_GLOBAL     0x00100
#define O_RDONLY        0
#define O_WRONLY        1
#define O_RDWR          2
#define O_CREAT         0100
#define PROT_READ       1
#define PROT_WRITE      2
#define MAP_SHARED      1
#define MAP_FAILED      ((void *)-1)
#define CLOCK_MONOTONIC 1
#define SIGINT          2
#define SIGTERM         15

/* ---- Exact Swift 2.0 C ABI structures (verified from disassembly) ---- */

/* algo_result_t: 368 bytes (0x170) */
struct pxr_algo_result {
    int64_t timestamp_ns;   /* +0 */
    double  pos[3];         /* +8, +16, +24: metres in SLAM W (+x up) */
    double  quat[4];        /* +32=qw, +40=qx, +48=qy, +56=qz */
    uint8_t status0;        /* +64: 1 */
    uint8_t status1;        /* +65: 0 */
    uint8_t pad0[182];      /* +66..+247 */
    double  lin_vel[3];     /* +248..+271 */
    double  ang_vel[3];     /* +272..+295 */
    uint8_t pad1[29];       /* +296..+324 */
    uint8_t type;           /* +325 */
    uint8_t fps;            /* +326 */
    uint8_t pad2[41];       /* +327..+367 */
};
_Static_assert(sizeof(struct pxr_algo_result) == 368, "pxr_algo_result size");

/* frame_item_t: 72 bytes (0x48) */
struct pxr_frame_item {
    uint8_t  cam_id;        /* +0: 0..3 */
    uint8_t  pad0[3];       /* +1..+3 */
    int32_t  width;         /* +4: 640 */
    int32_t  height;        /* +8: 480 */
    uint32_t stride;        /* +12: 640 */
    uint32_t pad1;          /* +16 */
    uint32_t linecnt;       /* +20: < 7 marks short-exposure IR LED frame (2) */
    uint32_t gain;          /* +24: 1 */
    uint32_t pad2[3];       /* +28..+39 */
    int64_t  timestamp_ns;  /* +40 */
    uint64_t exposure_ns;   /* +48 */
    uint64_t pad3;          /* +56 */
    uint8_t *data;          /* +64: 640x480 CV_8UC1 buffer */
};
_Static_assert(sizeof(struct pxr_frame_item) == 72, "pxr_frame_item size");

/* std::__ndk1::vector<frame_item_t> */
struct pxr_frame_vec {
    struct pxr_frame_item *begin;
    struct pxr_frame_item *end;
    struct pxr_frame_item *cap;
};

/* six_dof: 112 bytes (0x70) */
struct pxr_six_dof {
    int64_t timestamp_ns;   /* +0 */
    double  pos[3];         /* +8, +16, +24 */
    double  quat[4];        /* +32=qw, +40=qx, +48=qy, +56=qz */
    uint8_t pad[48];        /* +64..+111 (flag byte at +82) */
};
_Static_assert(sizeof(struct pxr_six_dof) == 112, "pxr_six_dof size");

/* alg_bone_info: 344 bytes (0x158) */
struct pxr_alg_bone_info {
    int32_t  bone_id;       /* +0 */
    int32_t  pad0;          /* +4 */
    int64_t  local_ts_ns;   /* +8 */
    double   local_pos[3];  /* +16..+39 */
    double   local_quat[4]; /* +40..+71: (qw, qx, qy, qz) */
    uint8_t  pad1[48];      /* +72..+119 */
    int64_t  global_ts_ns;  /* +120 */
    double   global_pos[3]; /* +128..+151 */
    double   global_quat[4];/* +152..+183: (qw, qx, qy, qz) */
    uint8_t  pad2[144];     /* +184..+327 */
    uint32_t action;        /* +328 */
    float    latency_ms;    /* +332 */
    uint8_t  pad3[8];       /* +336..+343 */
};
_Static_assert(sizeof(struct pxr_alg_bone_info) == 344, "pxr_alg_bone_info size");

/* Exact libc++ std::__ndk1::map<std::__ndk1::string, int> layout (ARM64) */
struct libcxx_sso_string {
    uint8_t size_x2;        /* bit 0 == 0 -> short string, len = size_x2 >> 1 */
    char    data[23];       /* NUL-terminated ASCII (max 22 chars) */
};
_Static_assert(sizeof(struct libcxx_sso_string) == 24, "libcxx_sso_string size");

struct libcxx_map_node {
    struct libcxx_map_node  *left;      /* +0 */
    struct libcxx_map_node  *right;     /* +8 */
    void                    *parent;    /* +16 */
    uint8_t                  is_black;  /* +24 */
    uint8_t                  pad0[7];   /* +25..+31 */
    struct libcxx_sso_string key;       /* +32..+55 */
    int32_t                  value;     /* +56 */
    int32_t                  pad1;      /* +60 */
};
_Static_assert(sizeof(struct libcxx_map_node) == 64, "libcxx_map_node size");

struct libcxx_map_hdr {
    struct libcxx_map_node *begin_node; /* +0 */
    struct libcxx_map_node *end_left;   /* +8: &end_left is end() sentinel! */
    size_t                  size;       /* +16 */
};
_Static_assert(sizeof(struct libcxx_map_hdr) == 24, "libcxx_map_hdr size");

/* ---- Swift 2.0 function pointer typedefs ---- */
typedef int (*fn_alg_init_t)(int, int);
typedef int (*fn_alg_void_t)(void);
typedef int (*fn_alg_int_t)(int);
typedef int (*fn_alg_calib_sn_t)(float *, const char *, size_t);
typedef int (*fn_alg_set_tr_mode_t)(const char *, int, int, int);
typedef int (*fn_alg_set_height_t)(float, float, float);
typedef int (*fn_alg_reg_void_cb_t)(void (*)(void));
typedef int (*fn_alg_reg_state_cb_t)(void (*)(int, int));
typedef int (*fn_alg_reset_tr_t)(const char *);
typedef int (*fn_alg_upd_img_t)(const char *, struct pxr_frame_vec *,
                                struct pxr_algo_result, struct pxr_algo_result);
typedef int (*fn_alg_upd_imu_tr_t)(const char *, double *, int, int64_t,
                                   struct pxr_algo_result, struct pxr_algo_result);
typedef int (*fn_alg_get_bones_new_t)(struct pxr_six_dof, uint8_t,
                                      struct pxr_six_dof,
                                      struct pxr_alg_bone_info *);
typedef int (*fn_alg_get_wear_res_t)(struct libcxx_map_hdr *, int *);
typedef int (*fn_alg_enable_logs_t)(int);

struct swift_api {
    fn_alg_init_t          init;
    fn_alg_void_t          init_tracker;
    fn_alg_void_t          init_aicontainer;
    fn_alg_calib_sn_t      init_calib_sn;
    fn_alg_set_tr_mode_t   set_tracker_mode;
    fn_alg_int_t           set_swift_mode;
    fn_alg_set_height_t    set_human_height;
    fn_alg_int_t           set_bones_freq;
    fn_alg_reg_void_cb_t   reg_bones_cb;
    fn_alg_reg_void_cb_t   reg_wear_res_cb;
    fn_alg_reg_state_cb_t  reg_wear_state_cb;
    fn_alg_int_t           control_wearcalib;
    fn_alg_int_t           set_wearcalib_state;
    fn_alg_get_wear_res_t  get_wear_res;
    fn_alg_get_bones_new_t get_bones_new;
    fn_alg_upd_img_t       update_all_image;
    fn_alg_upd_imu_tr_t    update_imu_tracker;
    fn_alg_reset_tr_t      reset_tracker;
    fn_alg_void_t          release_aicontainer;
    fn_alg_void_t          release_tracker;
    fn_alg_void_t          stop;
    fn_alg_enable_logs_t   enable_adb_logs; /* optional */
};

/* ---- Globals ---- */
static struct swift_api g_api;
static struct pico4_swift_shm *g_swift = NULL;
static struct pico4_body_shm  *g_body  = NULL;
static volatile int g_stop = 0;
static volatile int g_wear_result_pending = 0;
static int g_standalone_test = 0;
static int g_log_fd = 2;

/* Registered tracker state inside worker */
static uint32_t g_tr_registered[PICO4_BODY_MAX_TRACKERS];
static uint32_t g_tr_calib_level[PICO4_BODY_MAX_TRACKERS];
static char     g_tr_sn[PICO4_BODY_MAX_TRACKERS][PICO4_BODY_SN_MAX];
static uint32_t g_tr_range_flag[PICO4_BODY_MAX_TRACKERS];
static int64_t  g_tr_last_ts[PICO4_BODY_MAX_TRACKERS];

/* Local copy of 4-camera LED pixels so we never hold seqlock during Swift processing */
static uint8_t g_frame_buf[4][PICO4_SWIFT_LED_PIXELS];

/* Head pose history ring (SLAM W +x up, metres, quat = qw,qx,qy,qz), sorted ascending by timestamp_ns */
#define HEAD_RING_SIZE 256u
static struct pxr_algo_result g_head_ring[HEAD_RING_SIZE];
static uint32_t g_head_count = 0;
static uint64_t g_last_head_xr_seq = 0;

/* Exact inverse of driver_monado.so (0x60c30): OpenXR (Y-up) -> SLAM-W (+x up, +y left, +z back) */
static void xr_to_slam_head(const float q_xr[4], const float p_xr[3],
                            double q_slam[4], double p_slam[3]) {
    /* q_slam = q_z(-90) * q_xr * q_z(+90) -> (+qy_xr, -qx_xr, +qz_xr, +qw_xr) */
    double qx =  (double)q_xr[1];
    double qy = -(double)q_xr[0];
    double qz =  (double)q_xr[2];
    double qw =  (double)q_xr[3];
    q_slam[0] = qx;
    q_slam[1] = qy;
    q_slam[2] = qz;
    q_slam[3] = qw;

    /* Subtract eye offset (-0.025, +0.052, +0.040) rotated into SLAM-W from R_z(-90) * p_xr */
    const double ex = -0.025, ey = 0.052, ez = 0.040;
    double tx = 2.0 * (qy * ez - qz * ey);
    double ty = 2.0 * (qz * ex - qx * ez);
    double tz = 2.0 * (qx * ey - qy * ex);
    double rx = ex + qw * tx + (qy * tz - qz * ty);
    double ry = ey + qw * ty + (qz * tx - qx * tz);
    double rz = ez + qw * tz + (qx * ty - qy * tx);
    p_slam[0] =  (double)p_xr[1] - rx;
    p_slam[1] = -(double)p_xr[0] - ry;
    p_slam[2] =  (double)p_xr[2] - rz;
}

static void on_signal(int sig) {
    (void)sig;
    g_stop = 1;
}

static inline int64_t mono_ns(void) {
    struct timespec_bionic ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + (int64_t)ts.tv_nsec;
}

static void head_ring_push(int64_t t_ns, const double q_xyzw[4], const double t_m[3],
                           const double *lin_vel, const double *ang_vel) {
    if (t_ns <= 0) return;

    /* Reject invalid/uninitialized quaternions */
    double qn2 = q_xyzw[0] * q_xyzw[0] + q_xyzw[1] * q_xyzw[1] +
                 q_xyzw[2] * q_xyzw[2] + q_xyzw[3] * q_xyzw[3];
    if (qn2 < 0.8 || qn2 > 1.2) return;

    struct pxr_algo_result item;
    memset(&item, 0, sizeof(item));
    item.timestamp_ns = t_ns;
    item.pos[0] = t_m[0];
    item.pos[1] = t_m[1];
    item.pos[2] = t_m[2];
    /* driver_monado stores Eigen quat (x,y,z,w); Swift 2.0 expects (w,x,y,z)! */
    item.quat[0] = q_xyzw[3];
    item.quat[1] = q_xyzw[0];
    item.quat[2] = q_xyzw[1];
    item.quat[3] = q_xyzw[2];
    if (lin_vel != NULL) {
        item.lin_vel[0] = lin_vel[0];
        item.lin_vel[1] = lin_vel[1];
        item.lin_vel[2] = lin_vel[2];
    } else if (g_head_count > 0) {
        /* Fallback finite-difference velocity when sample lacks SLAM velocity */
        const struct pxr_algo_result *prev = &g_head_ring[g_head_count - 1u];
        int64_t dt_ns = t_ns - prev->timestamp_ns;
        if (dt_ns >= 1000000LL && dt_ns <= 80000000LL) {
            double inv_dt = 1e9 / (double)dt_ns;
            for (int k = 0; k < 3; k++) {
                double v = (t_m[k] - prev->pos[k]) * inv_dt;
                if (v > 8.0) v = 8.0;
                if (v < -8.0) v = -8.0;
                item.lin_vel[k] = v;
            }
        }
    }
    if (ang_vel != NULL) {
        item.ang_vel[0] = ang_vel[0];
        item.ang_vel[1] = ang_vel[1];
        item.ang_vel[2] = ang_vel[2];
    }
    item.status0 = 1;
    item.status1 = 0;
    /* CRITICAL: CentaurEngine::AddImageData checks HeadData[+152] (copied from
     * algo_result_t.type at +325) and SKIPS all tracker pose predictors if != 0!
     * 0 = short-exposure controller/tracker IR LED image, 1 = long-exposure SLAM. */
    item.type = 0;
    item.fps = 90;

    /* Keep g_head_ring[0..g_head_count-1] sorted ascending by timestamp_ns.
     * Fast path: strictly newer than newest entry (99% of calls). */
    if (g_head_count == 0) {
        g_head_ring[0] = item;
        g_head_count = 1;
    } else if (t_ns > g_head_ring[g_head_count - 1u].timestamp_ns) {
        if (g_head_count == HEAD_RING_SIZE) {
            /* Drop oldest entry */
            for (uint32_t i = 1; i < HEAD_RING_SIZE; i++) {
                g_head_ring[i - 1u] = g_head_ring[i];
            }
            g_head_ring[HEAD_RING_SIZE - 1u] = item;
        } else {
            g_head_ring[g_head_count++] = item;
        }
    } else {
        /* Reject poses older than our window */
        if (t_ns <= g_head_ring[0].timestamp_ns) return;
        /* Find insertion index (duplicate timestamp -> overwrite in place) */
        uint32_t pos = g_head_count;
        while (pos > 0 && g_head_ring[pos - 1u].timestamp_ns > t_ns) {
            pos--;
        }
        if (pos > 0 && g_head_ring[pos - 1u].timestamp_ns == t_ns) {
            g_head_ring[pos - 1u] = item;
            return;
        }
        if (g_head_count == HEAD_RING_SIZE) {
            /* Shift [1..pos-1] left by 1, dropping oldest [0] */
            for (uint32_t i = 1; i < pos; i++) {
                g_head_ring[i - 1u] = g_head_ring[i];
            }
            g_head_ring[pos - 1u] = item;
        } else {
            for (uint32_t i = g_head_count; i > pos; i--) {
                g_head_ring[i] = g_head_ring[i - 1u];
            }
            g_head_ring[pos] = item;
            g_head_count++;
        }
    }

    if (g_body) {
        __atomic_fetch_add(&g_body->head_poses_seen, 1, __ATOMIC_RELAXED);
    }
}

/* Poll unpredicted OpenXR head poses from g_swift->head_xr when |at_ns - now| <= 8ms */
static void poll_head_xr_unpredicted(int64_t now_ns) {
    if (!g_swift) return;
    uint64_t s1 = __atomic_load_n(&g_swift->head_xr.seq, __ATOMIC_ACQUIRE);
    if (s1 == g_last_head_xr_seq || s1 == 0) return;

    int64_t at_ns = g_swift->head_xr.at_ns;
    uint32_t valid = g_swift->head_xr.valid;
    float ori[4], pos[3];
    memcpy(ori, g_swift->head_xr.ori, sizeof(ori));
    memcpy(pos, g_swift->head_xr.pos, sizeof(pos));
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    uint64_t s2 = __atomic_load_n(&g_swift->head_xr.seq, __ATOMIC_ACQUIRE);
    if (s1 != s2 || !valid) return;
    g_last_head_xr_seq = s1;

    int64_t dt = at_ns - now_ns;
    if (dt < 0) dt = -dt;
    if (dt > 8000000LL) return; /* skip future display-predicted (+30..60ms) poses */

    double q_slam[4], p_slam[3];
    xr_to_slam_head(ori, pos, q_slam, p_slam);
    head_ring_push(at_ns, q_slam, p_slam, NULL, NULL);
}

static int head_ring_match(int64_t target_ns,
                           struct pxr_algo_result *h0_out,
                           struct pxr_algo_result *h1_out) {
    if (g_head_count == 0) return 0;

    /* Clamp at boundaries instead of letting Swift's linear interpolation
     * extrapolate alpha > 1.0 past the newest 25 Hz head pose! */
    if (target_ns >= g_head_ring[g_head_count - 1u].timestamp_ns) {
        *h1_out = g_head_ring[g_head_count - 1u];
        *h0_out = *h1_out;
        h1_out->timestamp_ns = target_ns;
        h0_out->timestamp_ns = target_ns - 1000000LL;
        return 1;
    }
    if (target_ns <= g_head_ring[0].timestamp_ns) {
        *h1_out = g_head_ring[0];
        *h0_out = *h1_out;
        h1_out->timestamp_ns = target_ns;
        h0_out->timestamp_ns = target_ns - 1000000LL;
        return 1;
    }

    /* Scan backwards from newest: brackets h0.ts <= target_ns <= h1.ts (alpha in [0, 1]) */
    for (uint32_t i = g_head_count - 1u; i > 0; i--) {
        if (g_head_ring[i - 1u].timestamp_ns <= target_ns) {
            *h0_out = g_head_ring[i - 1u];
            *h1_out = g_head_ring[i];
            if (h1_out->timestamp_ns <= h0_out->timestamp_ns) {
                h0_out->timestamp_ns = h1_out->timestamp_ns - 1000000LL;
            }
            return 1;
        }
    }

    *h1_out = g_head_ring[0];
    *h0_out = *h1_out;
    h1_out->timestamp_ns = target_ns;
    h0_out->timestamp_ns = target_ns - 1000000LL;
    return 1;
}

/* ---- Swift 2.0 callbacks (invoked on Swift 2.0 internal threads) ---- */

static void on_bones_cb(void) {
    if (!g_body || !g_api.get_bones_new) return;

    struct pxr_six_dof pose_offset;
    struct pxr_six_dof origin_offset;
    memset(&pose_offset, 0, sizeof(pose_offset));
    memset(&origin_offset, 0, sizeof(origin_offset));
    pose_offset.quat[0] = 1.0;   /* qw = 1.0 identity */
    origin_offset.quat[0] = 1.0; /* qw = 1.0 identity */

    struct pxr_alg_bone_info bones[PICO4_BODY_NUM_JOINTS];
    memset(bones, 0, sizeof(bones));

    g_api.get_bones_new(pose_offset, 0, origin_offset, bones);

    int64_t now = mono_ns();
    uint64_t seq = __atomic_load_n(&g_body->bones_seq, __ATOMIC_RELAXED);
    __atomic_store_n(&g_body->bones_seq, seq + 1u, __ATOMIC_RELEASE); /* odd */

    g_body->bones_update_ns = now;
    g_body->latency_ms = bones[0].latency_ms;
    for (uint32_t i = 0; i < PICO4_BODY_NUM_JOINTS; i++) {
        struct pico4_body_joint *dst = &g_body->joints[i];
        dst->bone_id      = bones[i].bone_id;
        dst->action       = bones[i].action;
        dst->local_ts_ns  = bones[i].local_ts_ns;
        memcpy(dst->local_pos,  bones[i].local_pos,  sizeof(dst->local_pos));
        memcpy(dst->local_quat, bones[i].local_quat, sizeof(dst->local_quat));
        dst->global_ts_ns = bones[i].global_ts_ns;
        memcpy(dst->global_pos,  bones[i].global_pos,  sizeof(dst->global_pos));
        memcpy(dst->global_quat, bones[i].global_quat, sizeof(dst->global_quat));
    }

    __atomic_store_n(&g_body->bones_seq, seq + 2u, __ATOMIC_RELEASE); /* even */
    __atomic_fetch_add(&g_body->bones_cb_count, 1, __ATOMIC_RELAXED);
}

static void on_wear_calib_result_cb(void) {
    dprintf(g_log_fd, "[body-worker] wear_calib_result callback fired!\n");
    __atomic_store_n(&g_wear_result_pending, 1, __ATOMIC_RELEASE);
}

static void on_wear_calib_state_cb(int state, int exc) {
    dprintf(g_log_fd, "[body-worker] wear_calib_state_change state=%d exc=%d\n", state, exc);
    if (g_body) {
        __atomic_store_n(&g_body->wear_calib_cb_state, state, __ATOMIC_RELAXED);
        __atomic_store_n(&g_body->wear_calib_cb_exc, exc, __ATOMIC_RELAXED);
    }
}

/* Query getAlgorithmWearCalibResult using our exact libc++ RB-tree layout.
 * IMPORTANT: When 3 active trackers are passed in the map, Swift 2.0 calls
 * CentaurEngine::SetBodyPosePredictorIMUInputMode(0) (3-tracker hip+ankle mode)! */
static void query_wear_calib_result(void) {
    if (!g_api.get_wear_res || !g_body) return;

    struct libcxx_map_node nodes[PICO4_BODY_MAX_TRACKERS];
    int node_to_tr[PICO4_BODY_MAX_TRACKERS];
    memset(nodes, 0, sizeof(nodes));

    size_t count = 0;
    for (uint32_t t = 0; t < PICO4_BODY_MAX_TRACKERS; t++) {
        if (!g_tr_registered[t] || g_tr_sn[t][0] == '\0') continue;
        size_t len = strlen(g_tr_sn[t]);
        if (len > 22) len = 22;
        nodes[count].key.size_x2 = (uint8_t)(len << 1);
        memcpy(nodes[count].key.data, g_tr_sn[t], len);
        nodes[count].key.data[len] = '\0';
        nodes[count].value = -1;
        node_to_tr[count] = (int)t;
        count++;
    }
    if (count == 0) return;

    struct libcxx_map_hdr map;
    memset(&map, 0, sizeof(map));
    map.begin_node = &nodes[0];
    map.end_left   = &nodes[0];
    map.size       = count;

    /* Right-leaning chain: end_left -> nodes[0] -> right=nodes[1] -> right=nodes[2] */
    for (size_t i = 0; i < count; i++) {
        nodes[i].left   = NULL;
        nodes[i].right  = (i + 1 < count) ? &nodes[i + 1] : NULL;
        nodes[i].parent = (i == 0) ? (void *)&map.end_left : (void *)&nodes[i - 1];
        nodes[i].is_black = 1;
    }

    int err_code = -1;
    g_api.get_wear_res(&map, &err_code);

    dprintf(g_log_fd, "[body-worker] getAlgorithmWearCalibResult: count=%u err=%d",
            (unsigned)count, err_code);
    for (size_t i = 0; i < count; i++) {
        int tr = node_to_tr[i];
        __atomic_store_n(&g_body->tracker_role[tr], nodes[i].value, __ATOMIC_RELAXED);
        dprintf(g_log_fd, " tr%d_role=%d", tr, nodes[i].value);
    }
    dprintf(g_log_fd, "\n");

    __atomic_store_n(&g_body->wear_calib_err, err_code, __ATOMIC_RELAXED);
    if (err_code == 1) {
        __atomic_store_n(&g_body->wear_calib_state, 1, __ATOMIC_RELEASE);
        __atomic_store_n(&g_body->wear_calib_active, 0, __ATOMIC_RELEASE);
    } else if (err_code == 11) {
        /* Stage 1 (standing stillness / T-pose) succeeded; Stage 2 (optical LED
         * detection) is still running — keep wear_calib_active = 1. */
        __atomic_store_n(&g_body->wear_calib_state, 11, __ATOMIC_RELEASE);
    } else if (err_code != 0) {
        __atomic_store_n(&g_body->wear_calib_state, err_code, __ATOMIC_RELEASE);
        __atomic_store_n(&g_body->wear_calib_active, 0, __ATOMIC_RELEASE);
    }
    __atomic_fetch_add(&g_body->wear_calib_result_seq, 1, __ATOMIC_RELEASE);
}

/* ---- Dynamic symbol loader ---- */
static int load_swift_api(void) {
    /* Ensure real Bionic _Unwind_* provider is global */
    void *hu = dlopen("/system/lib64/libminiglog.so", RTLD_NOW | RTLD_GLOBAL);
    if (!hu) {
        dprintf(2, "[body-worker] WARN: dlopen libminiglog.so: %s\n", dlerror());
    }

    const char *lib_path = "/swift/lib64/libpico_controller_tracking.pxr.so";
    void *h = dlopen(lib_path, RTLD_NOW);
    if (!h) {
        dprintf(2, "[body-worker] FATAL: dlopen(%s) failed: %s\n", lib_path, dlerror());
        return -1;
    }

#define LOAD_SYM(field, name) do { \
    void *p = dlsym(h, name); \
    if (!p) { \
        dprintf(2, "[body-worker] FATAL: missing symbol %s\n", name); \
        return -1; \
    } \
    g_api.field = (__typeof__(g_api.field))p; \
} while (0)

    LOAD_SYM(init,                "alg_controller_init");
    LOAD_SYM(init_tracker,        "alg_controller_init_tracker");
    LOAD_SYM(init_aicontainer,    "alg_controller_init_aicontainer");
    LOAD_SYM(init_calib_sn,       "alg_controller_init_calibPara_tracker_with_sn");
    LOAD_SYM(set_tracker_mode,    "alg_set_Tracker_mode_with_PelvisMode");
    LOAD_SYM(set_swift_mode,      "alg_set_swift_mode");
    LOAD_SYM(set_human_height,    "alg_set_human_height");
    LOAD_SYM(set_bones_freq,      "alg_set_bones_callback_freq");
    LOAD_SYM(reg_bones_cb,        "AlgorithmBonesResultCallbackRegister");
    LOAD_SYM(reg_wear_res_cb,     "AlgorithmWearCalibResultCallbackRegister");
    LOAD_SYM(reg_wear_state_cb,   "AlgorithmWearCalibStateChangeRegister");
    LOAD_SYM(control_wearcalib,   "alg_controller_control_wearcalib");
    LOAD_SYM(set_wearcalib_state, "alg_controller_set_wearcalib_state");
    LOAD_SYM(get_wear_res,        "getAlgorithmWearCalibResult");
    LOAD_SYM(get_bones_new,       "getAlgorithmBonesResultNew");
    LOAD_SYM(update_all_image,    "alg_controller_update_all_image_with_head_with_sn");
    LOAD_SYM(update_imu_tracker,  "alg_controller_update_imu_tracker_with_head_length");
    LOAD_SYM(reset_tracker,       "alg_controller_reset_tracker");
    LOAD_SYM(release_aicontainer, "alg_controller_release_aicontainer");
    LOAD_SYM(release_tracker,     "alg_controller_release_tracker");
    LOAD_SYM(stop,                "alg_controller_stop");
#undef LOAD_SYM
    g_api.enable_adb_logs = (fn_alg_enable_logs_t)dlsym(h, "alg_enable_adb_logs");

    dprintf(g_log_fd, "[body-worker] loaded libpico_controller_tracking.pxr.so (21/21 syms)\n");
    return 0;
}

/* ---- Apply config & tracker registrations from pico4-body.mmap ---- */
static void apply_body_config(void) {
    if (!g_body) return;

    float h_cm = g_body->human_height_cm;
    if (h_cm < 100.0f || h_cm > 230.0f) h_cm = 170.0f;
    int32_t pelvis_mode = g_body->pelvis_mode;
    int32_t swift_mode  = g_body->swift_mode;
    if (swift_mode <= 0) swift_mode = 1;
    int32_t tr_mode = g_body->tracker_mode;
    if (tr_mode <= 0 || tr_mode > 4) tr_mode = 3; /* 3 = 200Hz */

    for (uint32_t t = 0; t < PICO4_BODY_MAX_TRACKERS; t++) {
        struct pico4_body_tracker_cfg *cfg = &g_body->trackers[t];
        if (!cfg->active) continue;
        if (cfg->sn[0] == '\0') continue;

        g_tr_range_flag[t] = cfg->range_flag;

        int need_register = (!g_tr_registered[t] ||
                             strcmp(g_tr_sn[t], cfg->sn) != 0 ||
                             (cfg->calib_valid > g_tr_calib_level[t]));
        if (need_register) {
            memcpy(g_tr_sn[t], cfg->sn, PICO4_BODY_SN_MAX);
            g_tr_sn[t][PICO4_BODY_SN_MAX - 1] = '\0';

            float *cptr = NULL;
            size_t ccnt = 0;
            if (cfg->calib_valid && cfg->calib_count > 0 && cfg->calib_count <= PICO4_BODY_CALIB_FLOATS) {
                cptr = cfg->calib_floats;
                ccnt = (size_t)cfg->calib_count;
            }
            int rc = g_api.init_calib_sn(cptr, g_tr_sn[t], ccnt);
            dprintf(g_log_fd, "[body-worker] init_calib_sn(tr%u, level=%u, calib_cnt=%u) -> %d\n",
                    t, (unsigned)cfg->calib_valid, (unsigned)ccnt, rc);
            g_tr_registered[t] = 1;
            g_tr_calib_level[t] = cfg->calib_valid;
        }

        /* iAppMode = 0 (body tracking, not standalone object mode) */
        g_api.set_tracker_mode(g_tr_sn[t], tr_mode, 0, pelvis_mode);
    }

    g_api.set_swift_mode(swift_mode);
    /* Stock libpvrtrackingservice.so passes (height_cm, -1.0f, -1.0f) */
    g_api.set_human_height(h_cm, -1.0f, -1.0f);
    dprintf(g_log_fd, "[body-worker] config applied: height=%.1fcm swift_mode=%d tr_mode=%d pelvis=%d\n",
            (double)h_cm, swift_mode, tr_mode, pelvis_mode);
}

/* ---- Parse and feed raw 200B ble_mcu packet (trackers IDs 3, 4, 5) ---- */
static inline int16_t rd_i16(const uint8_t *p) {
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}
static inline uint16_t rd_u16(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}
static inline uint32_t rd_u32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline uint64_t rd_u64(const uint8_t *p) {
    return (uint64_t)rd_u32(p) | ((uint64_t)rd_u32(p + 4) << 32);
}
static inline float rd_f32(const uint8_t *p) {
    uint32_t u = rd_u32(p);
    float f;
    memcpy(&f, &u, sizeof(f));
    return f;
}

static void process_ble_pkt(const struct pico4_swift_ble_pkt *pkt) {
    if (pkt->raw_len < 16 || pkt->raw[0] != 0x5A) return;

    uint64_t st_us = rd_u64(pkt->raw + 4);
    int64_t  qoff  = __atomic_load_n(&g_swift->qtimer_offset_ns, __ATOMIC_RELAXED);

    size_t rlen = pkt->raw[12];
    size_t end = (13u + rlen <= (size_t)pkt->raw_len) ? (13u + rlen) : (size_t)pkt->raw_len;
    size_t pos = 13u;

    while (pos + 3u <= end) {
        size_t len = pkt->raw[pos];
        if (len < 3u || pos + len > end) break;

        const uint8_t *rec = &pkt->raw[pos];
        uint8_t rec_type = rec[1];
        uint8_t hdr      = rec[2];
        uint8_t dev      = hdr & 0x3Fu;

        if (dev >= 3u && dev <= 5u) {
            uint32_t tid = (uint32_t)(dev - 3u);
            uint32_t dt_us = 0;
            size_t hdr_len = 3u;
            if (hdr & 0x80u) {
                if (hdr & 0x40u) {
                    if (len < 7u) { pos += len; continue; }
                    dt_us = rd_u32(rec + 3);
                    hdr_len = 7u;
                } else {
                    if (len < 5u) { pos += len; continue; }
                    dt_us = rd_u16(rec + 3);
                    hdr_len = 5u;
                }
            }

            size_t plen = len - hdr_len;
            if (g_body) {
                g_body->last_rec_type[tid] = rec_type;
                g_body->last_rec_len[tid]  = (uint32_t)plen;
            }

            /* Swift 2.0 trackerDataParserV2:
             *   mode_flag == 0: 26-byte 200 Hz raw IMU record (bytes 0..25)
             *   mode_flag == 1: 43-byte 1 Hz IMU + quaternion record (bytes 0..42) */
            if (plen >= 26u && g_tr_registered[tid]) {
                const uint8_t *p = rec + hdr_len;
                uint8_t seq_num   = p[20];
                uint8_t flag_a    = p[24];
                uint8_t mode_flag = p[25];

                /* Prefer hardware station QTimer timestamps (~0.01ms jitter) over
                 * SPI arrival_ns (~5ms OS scheduling jitter), sanity-checked within 100ms. */
                int64_t arr_ts = pkt->arrival_ns - (int64_t)dt_us * 1000LL;
                int64_t ts_ns  = arr_ts;
                if (st_us > (uint64_t)dt_us && qoff != 0) {
                    int64_t hw_ts = (int64_t)(st_us - (uint64_t)dt_us) * 1000LL + qoff;
                    int64_t diff  = hw_ts - arr_ts;
                    if (diff < 0) diff = -diff;
                    if (diff < 100000000LL) {
                        ts_ns = hw_ts;
                    }
                }
                /* Enforce monotonic timestamps on 200 Hz IMU samples only; 1 Hz
                 * quat packets (mode_flag == 1) share the same timestamp as their
                 * paired IMU sample and call CompensateHighPose instead. */
                if (mode_flag == 0u) {
                    if (ts_ns <= g_tr_last_ts[tid]) {
                        ts_ns = g_tr_last_ts[tid] + 100000LL; /* +0.1ms monotonic guard */
                    }
                    g_tr_last_ts[tid] = ts_ns;
                }

                struct pxr_algo_result h0, h1;
                if (head_ring_match(ts_ns, &h0, &h1)) {
                    double scale = g_tr_range_flag[tid] ? 2.0 : 1.0;
                    double gx = (double)rd_i16(p + 0)  * (0.001065264455974102 * scale);
                    double gy = (double)rd_i16(p + 2)  * (0.001065264455974102 * scale);
                    double gz = (double)rd_i16(p + 4)  * (0.001065264455974102 * scale);
                    double ax = (double)rd_i16(p + 6)  * (0.004790039267390966 * scale);
                    double ay = (double)rd_i16(p + 8)  * (0.004790039267390966 * scale);
                    double az = (double)rd_i16(p + 10) * (0.004790039267390966 * scale);

                    double m0 = (double)rd_u16(p + 12);
                    double m1 = (double)rd_u16(p + 14);
                    double m2 = (double)rd_u16(p + 16);
                    double mx = 0.0, my = 0.0, mz = 0.0;
                    if (m0 * m0 + m1 * m1 + m2 * m2 > 1e-5) {
                        mx = (m0 - 32768.0) / 10.24;
                        my = (m1 - 32768.0) / 10.24;
                        mz = (m2 - 32768.0) / 10.24;
                    }

                    double temp_c = (double)rd_i16(p + 18) / 132.48 + 25.0;

                    double buf[18];
                    buf[0]  = temp_c;
                    buf[1]  = gx; buf[2]  = gy; buf[3]  = gz;
                    buf[4]  = ax; buf[5]  = ay; buf[6]  = az;
                    buf[7]  = mx; buf[8]  = my; buf[9]  = mz;
                    buf[10] = (double)seq_num;
                    buf[11] = (double)flag_a;

                    if (mode_flag == 0u) {
                        g_api.update_imu_tracker(g_tr_sn[tid], buf, 12, ts_ns, h0, h1);
                        if (g_body) __atomic_fetch_add(&g_body->tracker_imu_fed[tid], 1, __ATOMIC_RELAXED);
                    } else if (mode_flag == 1u && plen >= 43u) {
                        uint8_t extra_flag = p[26];
                        buf[12] = (double)extra_flag;
                        buf[13] = (double)seq_num;
                        buf[14] = (double)rd_f32(p + 27); /* qw */
                        buf[15] = (double)rd_f32(p + 31); /* qx */
                        buf[16] = (double)rd_f32(p + 35); /* qy */
                        buf[17] = (double)rd_f32(p + 39); /* qz */
                        g_api.update_imu_tracker(g_tr_sn[tid], buf, 18, ts_ns, h0, h1);
                        if (g_body) __atomic_fetch_add(&g_body->tracker_quat_fed[tid], 1, __ATOMIC_RELAXED);
                    }
                    /* mode_flag == 2: tracker calib lost notification */
                }
            } else {
                if (g_body) __atomic_fetch_add(&g_body->ble_recs_skipped, 1, __ATOMIC_RELAXED);
            }
        }

        pos += len;
    }
}

/* ---- Read 4-cam short-exposure IR LED frames via seqlock ---- */
static void poll_led_frames(uint64_t *led_cursor) {
    uint64_t latest = __atomic_load_n(&g_swift->led_written, __ATOMIC_ACQUIRE);
    /* Drain without dropping time-multiplexed tracker slots unless > (SLOTS-1) behind */
    *led_cursor = ring_follow(*led_cursor, latest, PICO4_SWIFT_LED_SLOTS - 1u);

    while (*led_cursor < latest) {
        uint64_t idx = *led_cursor;
        (*led_cursor)++;
        const struct pico4_swift_led_slot *slot = &g_swift->led_slots[idx & (PICO4_SWIFT_LED_SLOTS - 1u)];

        int64_t  t_ns = 0;
        double   hq[4], ht[3];
        int32_t  w[4], h[4], st[4];
        uint8_t  tracker_id = 0;
        uint16_t linecnt = 2;
        uint16_t gain = 1;
        uint32_t meta_valid = 0;
        int ok = 0;

        for (int retry = 0; retry < 4; retry++) {
            uint64_t s1 = __atomic_load_n(&slot->seq, __ATOMIC_ACQUIRE);
            if (s1 & 1u) continue;
            t_ns       = slot->t_ns;
            tracker_id = slot->tracker_id;
            linecnt    = slot->linecnt;
            gain       = slot->gain;
            meta_valid = slot->meta_valid;
            memcpy(hq, slot->head_q, sizeof(hq));
            memcpy(ht, slot->head_t, sizeof(ht));
            for (int c = 0; c < 4; c++) {
                w[c]  = slot->width[c];
                h[c]  = slot->height[c];
                st[c] = slot->stride[c];
                if (w[c] == (int32_t)PICO4_SWIFT_LED_W && h[c] == (int32_t)PICO4_SWIFT_LED_H) {
                    memcpy(g_frame_buf[c], slot->pixels[c], PICO4_SWIFT_LED_PIXELS);
                }
            }
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            uint64_t s2 = __atomic_load_n(&slot->seq, __ATOMIC_ACQUIRE);
            if (s1 == s2) {
                ok = 1;
                break;
            }
        }

        if (!ok || t_ns <= 0) continue;

        head_ring_push(t_ns, hq, ht, NULL, NULL);

        struct pxr_algo_result h0, h1;
        if (!head_ring_match(t_ns, &h0, &h1)) continue;

        uint32_t use_lc   = (meta_valid && linecnt >= 1u && linecnt < 6u) ? (uint32_t)linecnt : 2u;
        uint32_t use_gain = (meta_valid && gain > 0u) ? (uint32_t)gain : 1u;
        uint64_t use_exp  = (uint64_t)use_lc * 19069ULL;

        struct pxr_frame_item items[4];
        memset(items, 0, sizeof(items));
        int dims_ok = 1;
        for (int c = 0; c < 4; c++) {
            if (w[c] != (int32_t)PICO4_SWIFT_LED_W || h[c] != (int32_t)PICO4_SWIFT_LED_H) {
                dims_ok = 0;
                break;
            }
            items[c].cam_id       = (uint8_t)c;
            items[c].width        = w[c];
            items[c].height       = h[c];
            items[c].stride       = (uint32_t)(st[c] > 0 ? st[c] : w[c]);
            items[c].linecnt      = use_lc;   /* < 6 marks short-exposure IR LED frame */
            items[c].gain         = use_gain;
            items[c].timestamp_ns = t_ns;
            items[c].exposure_ns  = use_exp;
            items[c].data         = g_frame_buf[c];
        }
        if (!dims_ok) continue;

        struct pxr_frame_vec vec;
        vec.begin = &items[0];
        vec.end   = &items[4];
        vec.cap   = &items[4];

        /* Stock AlgorithmManager::updateSlamImage routes each short-exposure frame ONLY
         * to the single tracker whose IR LEDs flashed on that frame (row0[81] >> 2 & 0xF,
         * 1..3 -> tracker 0..2). Passing all 3 trackers on every frame causes trackers to
         * steal each other's identical 8-LED constellations and corrupt PnP/wear-calib. */
        int dispatched = 0;
        if (meta_valid) {
            if (tracker_id >= 1u && tracker_id <= PICO4_BODY_MAX_TRACKERS) {
                uint32_t tid = (uint32_t)(tracker_id - 1u);
                if (g_tr_registered[tid] && g_tr_sn[tid][0] != '\0') {
                    g_api.update_all_image(g_tr_sn[tid], &vec, h0, h1);
                    dispatched = 1;
                    if (g_body) __atomic_fetch_add(&g_body->tracker_frames_fed[tid], 1, __ATOMIC_RELAXED);
                }
            } else {
                if (g_body) __atomic_fetch_add(&g_body->frames_skipped_tid0, 1, __ATOMIC_RELAXED);
            }
        } else {
            for (uint32_t t = 0; t < PICO4_BODY_MAX_TRACKERS; t++) {
                if (g_tr_registered[t] && g_tr_sn[t][0] != '\0') {
                    g_api.update_all_image(g_tr_sn[t], &vec, h0, h1);
                    dispatched = 1;
                    if (g_body) __atomic_fetch_add(&g_body->tracker_frames_fed[t], 1, __ATOMIC_RELAXED);
                }
            }
        }
        if (dispatched && g_body) {
            __atomic_fetch_add(&g_body->frames_fed, 1, __ATOMIC_RELAXED);
        }
    }
}

static void handle_calib_cmd(void) {
    if (!g_body) return;
    uint32_t seq = __atomic_load_n(&g_body->calib_cmd_seq, __ATOMIC_ACQUIRE);
    uint32_t ack = __atomic_load_n(&g_body->calib_cmd_ack, __ATOMIC_RELAXED);
    if (seq == ack) return;

    int32_t cmd = g_body->calib_cmd;
    dprintf(g_log_fd, "[body-worker] calib_cmd=%d (seq=%u)\n", cmd, seq);

    if (cmd == PICO4_CALIB_CMD_START) {
        __atomic_store_n(&g_body->wear_calib_err, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&g_body->wear_calib_active, 1, __ATOMIC_RELEASE);
        __atomic_store_n(&g_body->wear_calib_state, 2, __ATOMIC_RELEASE);
        g_api.control_wearcalib(1);
    } else if (cmd == PICO4_CALIB_CMD_STOP) {
        g_api.control_wearcalib(0);
        __atomic_store_n(&g_body->wear_calib_active, 0, __ATOMIC_RELEASE);
    } else if (cmd == PICO4_CALIB_CMD_RESET) {
        /* Do NOT call g_api.reset_tracker(): CentaurEngine::ResetTrackStatus()
         * invokes WearCalib::StopRun(), permanently disabling WearCalib until
         * full tracker re-initialization (subsequent calibrations fail err=2). */
        g_api.control_wearcalib(0);
        g_api.set_wearcalib_state(0);
        for (uint32_t t = 0; t < PICO4_BODY_MAX_TRACKERS; t++) {
            __atomic_store_n(&g_body->tracker_role[t], -1, __ATOMIC_RELAXED);
        }
        __atomic_store_n(&g_body->wear_calib_active, 0, __ATOMIC_RELEASE);
        __atomic_store_n(&g_body->wear_calib_state, 0, __ATOMIC_RELEASE);
        __atomic_store_n(&g_body->wear_calib_err, 0, __ATOMIC_RELAXED);
    } else if (cmd == PICO4_CALIB_CMD_QUERY) {
        query_wear_calib_result();
    }

    __atomic_store_n(&g_body->calib_cmd_ack, seq, __ATOMIC_RELEASE);
}

static __attribute__((used)) int worker_main(int argc, char **argv, char **envp) {
    (void)envp;
    int test_seconds = 0;
    int test_calib = 0;
    int verbose_vendor = 0;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--test") == 0) {
            g_standalone_test = 1;
            verbose_vendor = 1;
            test_seconds = 10;
        } else if (strcmp(argv[i], "--test-calib") == 0) {
            g_standalone_test = 1;
            verbose_vendor = 1;
            test_seconds = 15;
            test_calib = 1;
        } else if (strcmp(argv[i], "--verbose") == 0) {
            verbose_vendor = 1;
        }
    }

    /* Silence noisy 600 Hz vendor W/SENSOR + W/SWIFT2.0 stderr spam in daemon mode
     * while preserving clean [body-worker] logs on g_log_fd. */
    if (!verbose_vendor) {
        int saved = dup(2);
        if (saved >= 0) {
            g_log_fd = saved;
            int devnull = open("/dev/null", O_WRONLY);
            if (devnull >= 0) {
                dup2(devnull, 1);
                dup2(devnull, 2);
                close(devnull);
            }
        }
    }

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    dprintf(g_log_fd, "[body-worker] starting pid=%d standalone=%d\n", getpid(), g_standalone_test);

    /* 1. Map /dev/shm/pico4-swift.mmap (RO) */
    int sfd = open(PICO4_SWIFT_SHM_PATH, O_RDONLY);
    if (sfd < 0) {
        dprintf(2, "[body-worker] FATAL: cannot open %s\n", PICO4_SWIFT_SHM_PATH);
        return 1;
    }
    void *smem = mmap(NULL, sizeof(struct pico4_swift_shm), PROT_READ, MAP_SHARED, sfd, 0);
    close(sfd);
    if (smem == MAP_FAILED) {
        dprintf(2, "[body-worker] FATAL: mmap %s failed\n", PICO4_SWIFT_SHM_PATH);
        return 1;
    }
    g_swift = (struct pico4_swift_shm *)smem;
    if (__atomic_load_n(&g_swift->magic, __ATOMIC_ACQUIRE) != PICO4_SWIFT_SHM_MAGIC ||
        g_swift->version != PICO4_SWIFT_SHM_VER) {
        dprintf(g_log_fd, "[body-worker] FATAL: bad swift shm magic/ver (ver=%u want=%u)\n",
                g_swift->version, PICO4_SWIFT_SHM_VER);
        return 1;
    }

    /* 2. Map /dev/shm/pico4-body.mmap (RW, create if standalone test) */
    int bfd = open(PICO4_BODY_SHM_PATH, O_RDWR | O_CREAT, 0666);
    if (bfd < 0) {
        dprintf(2, "[body-worker] FATAL: cannot open %s\n", PICO4_BODY_SHM_PATH);
        return 1;
    }
    if (g_standalone_test) {
        (void)ftruncate(bfd, (long)sizeof(struct pico4_body_shm));
    }
    void *bmem = mmap(NULL, sizeof(struct pico4_body_shm), PROT_READ | PROT_WRITE, MAP_SHARED, bfd, 0);
    close(bfd);
    if (bmem == MAP_FAILED) {
        dprintf(2, "[body-worker] FATAL: mmap %s failed\n", PICO4_BODY_SHM_PATH);
        return 1;
    }
    g_body = (struct pico4_body_shm *)bmem;

    if (g_standalone_test) {
        memset(g_body, 0, sizeof(*g_body));
        g_body->magic = PICO4_BODY_SHM_MAGIC;
        g_body->version = PICO4_BODY_SHM_VER;
        g_body->human_height_cm = 170.0f;
        g_body->pelvis_mode = 1; /* 1 = front waist, 0 = back waist */
        g_body->swift_mode = 1;
        g_body->tracker_mode = 3;
        for (uint32_t t = 0; t < PICO4_BODY_MAX_TRACKERS; t++) {
            g_body->trackers[t].active = 1;
            g_body->trackers[t].calib_valid = 0; /* built-in Swift 2.0 table */
            g_body->trackers[t].range_flag = 1;  /* 2024 Swift 2.0: 2x range (+/-4000dps, +/-32g) */
            snprintf(g_body->trackers[t].sn, PICO4_BODY_SN_MAX, "PICO_TRK_%u", t);
            g_body->tracker_role[t] = -1;
        }
        g_body->config_seq = 1;
    }

    g_body->worker_pid = getpid();
    __atomic_store_n(&g_body->worker_ready, PICO4_WORKER_INIT, __ATOMIC_RELEASE);
    for (uint32_t t = 0; t < PICO4_BODY_MAX_TRACKERS; t++) {
        g_body->tracker_role[t] = -1;
    }

    /* 3. Load Swift 2.0 library */
    if (load_swift_api() != 0) {
        __atomic_store_n(&g_body->worker_ready, PICO4_WORKER_FATAL, __ATOMIC_RELEASE);
        return 2;
    }

    /* 4. Exact stock Swift 2.0 initialization sequence */
    dprintf(g_log_fd, "[body-worker] calling alg_controller_init(0, 0)...\n");
    int rc = g_api.init(0, 0);
    dprintf(g_log_fd, "[body-worker] alg_controller_init -> %d\n", rc);
    if (g_api.enable_adb_logs) {
        g_api.enable_adb_logs(verbose_vendor ? 1 : 0);
    }

    g_api.reg_bones_cb(on_bones_cb);
    g_api.reg_wear_res_cb(on_wear_calib_result_cb);
    g_api.reg_wear_state_cb(on_wear_calib_state_cb);

    dprintf(g_log_fd, "[body-worker] calling alg_controller_init_tracker()...\n");
    rc = g_api.init_tracker();
    dprintf(g_log_fd, "[body-worker] alg_controller_init_tracker -> %d\n", rc);

    dprintf(g_log_fd, "[body-worker] calling alg_controller_init_aicontainer()...\n");
    rc = g_api.init_aicontainer();
    dprintf(g_log_fd, "[body-worker] alg_controller_init_aicontainer -> %d\n", rc);

    /* Apply initial config if present */
    uint32_t cfg_seen = __atomic_load_n(&g_body->config_seq, __ATOMIC_ACQUIRE);
    if (cfg_seen > 0) {
        apply_body_config();
        __atomic_store_n(&g_body->config_ack, cfg_seen, __ATOMIC_RELEASE);
    }

    /* Start 200 Hz body pose prediction thread! */
    dprintf(g_log_fd, "[body-worker] calling alg_set_bones_callback_freq(200)...\n");
    rc = g_api.set_bones_freq(200);
    dprintf(g_log_fd, "[body-worker] alg_set_bones_callback_freq(200) -> %d\n", rc);

    __atomic_store_n(&g_body->worker_ready, PICO4_WORKER_READY, __ATOMIC_RELEASE);
    dprintf(g_log_fd, "[body-worker] READY! Entering sensor feed loop.\n");

    /* Start cursors at current live write positions (avoid stale history bursts) */
    uint64_t ble_cursor  = __atomic_load_n(&g_swift->ble_written, __ATOMIC_ACQUIRE);
    uint64_t cimu_cursor = __atomic_load_n(&g_swift->ctrl_imu_written, __ATOMIC_ACQUIRE);
    uint64_t led_cursor  = __atomic_load_n(&g_swift->led_written, __ATOMIC_ACQUIRE);

    int64_t start_ns     = mono_ns();
    int64_t last_log_ns  = start_ns;
    int test_calib_fired = 0;

    while (!g_stop && !__atomic_load_n(&g_body->shutdown_req, __ATOMIC_ACQUIRE)) {
        int64_t now = mono_ns();
        __atomic_store_n(&g_body->worker_heartbeat_ns, now, __ATOMIC_RELAXED);

        /* Check config updates from daemon */
        uint32_t cseq = __atomic_load_n(&g_body->config_seq, __ATOMIC_ACQUIRE);
        if (cseq != cfg_seen) {
            apply_body_config();
            cfg_seen = cseq;
            __atomic_store_n(&g_body->config_ack, cseq, __ATOMIC_RELEASE);
        }

        /* Handle wear calibration commands */
        handle_calib_cmd();

        /* Handle pending wear calibration result callback on main loop */
        if (__atomic_exchange_n(&g_wear_result_pending, 0, __ATOMIC_ACQ_REL)) {
            query_wear_calib_result();
        }

        /* 1. Drain controller IMU ring (and 500 Hz unpredicted head_slam pushes) */
        uint64_t cimu_w = __atomic_load_n(&g_swift->ctrl_imu_written, __ATOMIC_ACQUIRE);
        cimu_cursor = ring_follow(cimu_cursor, cimu_w, PICO4_SWIFT_IMU_RING);
        while (cimu_cursor < cimu_w) {
            const struct pico4_swift_ctrl_imu *ci =
                &g_swift->ctrl_imu_ring[cimu_cursor & (PICO4_SWIFT_IMU_RING - 1u)];
            if (ci->has_head) {
                const double *lv = ci->has_head_vel ? ci->head_lin_vel : NULL;
                const double *av = ci->has_head_vel ? ci->head_ang_vel : NULL;
                head_ring_push(ci->t_ns, ci->head_q, ci->head_t, lv, av);
            }
            cimu_cursor++;
        }

        /* 1b. Also ingest unpredicted head_xr poses directly (zero-restart 500 Hz fallback) */
        poll_head_xr_unpredicted(now);

        /* 2. Poll 25 Hz 4-camera short-exposure IR LED frames */
        poll_led_frames(&led_cursor);

        /* 3. Drain 200+ Hz ble_mcu packets (trackers 0, 1, 2) */
        uint64_t ble_w = __atomic_load_n(&g_swift->ble_written, __ATOMIC_ACQUIRE);
        ble_cursor = ring_follow(ble_cursor, ble_w, PICO4_SWIFT_BLE_RING);
        while (ble_cursor < ble_w) {
            const struct pico4_swift_ble_pkt *pkt =
                &g_swift->ble_ring[ble_cursor & (PICO4_SWIFT_BLE_RING - 1u)];
            process_ble_pkt(pkt);
            ble_cursor++;
        }

        /* Standalone test diagnostics & optional wear-calib trigger */
        if (g_standalone_test) {
            if (test_calib && !test_calib_fired && (now - start_ns) > 2000000000LL) {
                test_calib_fired = 1;
                dprintf(2, "[body-worker] TEST: triggering alg_controller_control_wearcalib(1)!\n");
                g_api.control_wearcalib(1);
            }
            if ((now - last_log_ns) >= 1000000000LL) {
                last_log_ns = now;
                dprintf(2, "[body-worker] t=%lds head=%llu frames=%llu imu=[%llu,%llu,%llu] "
                           "quat=[%llu,%llu,%llu] bones_cb=%llu lat=%.2fms wear=%d roles=[%d,%d,%d]\n",
                        (long)((now - start_ns) / 1000000000LL),
                        (unsigned long long)g_body->head_poses_seen,
                        (unsigned long long)g_body->frames_fed,
                        (unsigned long long)g_body->tracker_imu_fed[0],
                        (unsigned long long)g_body->tracker_imu_fed[1],
                        (unsigned long long)g_body->tracker_imu_fed[2],
                        (unsigned long long)g_body->tracker_quat_fed[0],
                        (unsigned long long)g_body->tracker_quat_fed[1],
                        (unsigned long long)g_body->tracker_quat_fed[2],
                        (unsigned long long)g_body->bones_cb_count,
                        (double)g_body->latency_ms,
                        g_body->wear_calib_state,
                        g_body->tracker_role[0],
                        g_body->tracker_role[1],
                        g_body->tracker_role[2]);

                if (g_body->bones_cb_count > 0) {
                    const struct pico4_body_joint *j0 = &g_body->joints[0];
                    const struct pico4_body_joint *j10 = &g_body->joints[10];
                    const struct pico4_body_joint *j15 = &g_body->joints[15];
                    dprintf(2, "  pelvis(id=%d act=0x%x) P1=(%.3f,%.3f,%.3f) q1=(%.3f,%.3f,%.3f,%.3f) "
                               "P2=(%.3f,%.3f,%.3f) q2=(%.3f,%.3f,%.3f,%.3f)\n",
                            j0->bone_id, j0->action,
                            j0->local_pos[0], j0->local_pos[1], j0->local_pos[2],
                            j0->local_quat[0], j0->local_quat[1], j0->local_quat[2], j0->local_quat[3],
                            j0->global_pos[0], j0->global_pos[1], j0->global_pos[2],
                            j0->global_quat[0], j0->global_quat[1], j0->global_quat[2], j0->global_quat[3]);
                    dprintf(2, "  head15(id=%d) P1=(%.3f,%.3f,%.3f) P2=(%.3f,%.3f,%.3f) q2=(%.3f,%.3f,%.3f,%.3f) "
                               "head_xr=(%.3f,%.3f,%.3f) qxr=(%.3f,%.3f,%.3f,%.3f)\n",
                            j15->bone_id,
                            j15->local_pos[0], j15->local_pos[1], j15->local_pos[2],
                            j15->global_pos[0], j15->global_pos[1], j15->global_pos[2],
                            j15->global_quat[0], j15->global_quat[1], j15->global_quat[2], j15->global_quat[3],
                            (double)g_swift->head_xr.pos[0],
                            (double)g_swift->head_xr.pos[1],
                            (double)g_swift->head_xr.pos[2],
                            (double)g_swift->head_xr.ori[0],
                            (double)g_swift->head_xr.ori[1],
                            (double)g_swift->head_xr.ori[2],
                            (double)g_swift->head_xr.ori[3]);
                    dprintf(2, "  lfoot(id=%d act=0x%x)  P1=(%.3f,%.3f,%.3f) P2=(%.3f,%.3f,%.3f)\n",
                            j10->bone_id, j10->action,
                            j10->local_pos[0], j10->local_pos[1], j10->local_pos[2],
                            j10->global_pos[0], j10->global_pos[1], j10->global_pos[2]);
                }
            }
            if ((now - start_ns) >= (int64_t)test_seconds * 1000000000LL) {
                break;
            }
        }

        usleep(1000); /* 1 ms poll cadence (~1000 Hz) */
    }

    dprintf(g_log_fd, "[body-worker] shutting down cleanly...\n");
    g_api.set_bones_freq(0);
    g_api.release_aicontainer();
    g_api.release_tracker();
    g_api.stop();
    munmap(g_body, sizeof(*g_body));
    munmap(g_swift, sizeof(*g_swift));
    /* Use _exit() to bypass static C++ destructors (~AutoEventReporter hangs ~60s). */
    _exit(0);
    return 0;
}

/* Bionic dynamic CRT entry point invoking __libc_init */
static __attribute__((used)) void *const g_empty_structors[4] = { NULL, NULL, NULL, NULL };

__asm__(
    ".text\n"
    ".global _start\n"
    ".type _start, %function\n"
    "_start:\n"
    "    mov x0, sp\n"
    "    mov x1, #0\n"
    "    adrp x2, worker_main\n"
    "    add x2, x2, :lo12:worker_main\n"
    "    adrp x3, g_empty_structors\n"
    "    add x3, x3, :lo12:g_empty_structors\n"
    "    b __libc_init\n"
    ".size _start, . - _start\n"
);
