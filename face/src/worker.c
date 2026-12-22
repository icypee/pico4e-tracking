/* SPDX-License-Identifier: MIT */
/* Clean-room Bionic eye & face tracking worker for PICO 4 Pro / Enterprise.
 *
 * Runs inside an unshare(CLONE_NEWNS) chroot sharing /usr/lib/pico4-stock-slam
 * and /usr/share/qcom/pico4/calibration/pvr. Links ONLY against Bionic libc.so
 * and libdl.so (zero glibc ABI leakage).
 */
#include "pico4e_shm.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <time.h>

/* Linux AArch64 UAPI headers (kernel ABI only) */
#include <linux/fcntl.h>
#include <linux/media.h>
#include <linux/poll.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>

/* Pure Bionic libc / libdl imports */
extern int *__errno(void);
#define ERRNO (*__errno())
extern int open(const char *path, int flags, ...);
extern int close(int fd);
extern long read(int fd, void *buf, size_t count);
extern long write(int fd, const void *buf, size_t count);
extern int ioctl(int fd, unsigned long req, ...);
extern void *mmap(void *addr, size_t len, int prot, int flags, int fd, long off);
extern int munmap(void *addr, size_t len);
extern int poll(struct pollfd *fds, unsigned long nfds, int timeout);
extern int clock_gettime(int clk_id, struct timespec *tp);
extern int usleep(unsigned int usec);
extern int getppid(void);
extern void *malloc(size_t size);
extern void *calloc(size_t nmemb, size_t size);
extern void free(void *ptr);
extern void *memcpy(void *dst, const void *src, size_t n);
extern void *memset(void *s, int c, size_t n);
extern int strcmp(const char *a, const char *b);
extern int strncmp(const char *a, const char *b, size_t n);
extern char *strstr(const char *hay, const char *needle);
extern char *strchr(const char *s, int c);
extern int snprintf(char *buf, size_t sz, const char *fmt, ...);
extern int dprintf(int fd, const char *fmt, ...);
extern int mkdir(const char *path, unsigned int mode);
extern char *getenv(const char *name);
extern int setenv(const char *name, const char *val, int overwrite);
extern void *dlopen(const char *filename, int flags);
extern void *dlsym(void *handle, const char *symbol);
extern char *dlerror(void);
extern int dlclose(void *handle);
typedef void (*sighandler_t)(int);
extern sighandler_t signal(int signum, sighandler_t handler);

#define BIONIC_RTLD_NOW   2
#define BIONIC_PROT_RW    3
#define BIONIC_MAP_SHARED 1
#define BIONIC_MAP_FAILED ((void *)-1)
#define BIONIC_CLK_BOOT   7
#define BIONIC_EINTR      4
#define BIONIC_SIGINT     2
#define BIONIC_SIGTERM    15

#define V4L_MBUS_Y8_1X8   0x2001U
#define OV680_W           400U
#define OV680_H           1600U
#define TILE_W            400U
#define TILE_H            400U
#define NUM_V4L_BUFS      4

/* Bionic CRT entry */
struct bionic_structors {
    void (*preinit)(void);
    void (*init)(void);
    void (*fini)(void);
};
extern void __libc_init(void *raw_args, void (*onexit)(void),
                        int (*slingshot)(int, char **, char **),
                        const struct bionic_structors *structors);
int main(int argc, char **argv, char **envp);
void _start_main(void *raw_args)
{
    static const struct bionic_structors none = { 0, 0, 0 };
    __libc_init(raw_args, NULL, main, &none);
}
__asm__(".globl _start\n"
        "_start:\n"
        "  mov x0, sp\n"
        "  b _start_main\n");

/* Exact libpxreyetracking.phoenix.so ABI structs (verified from binary) */
typedef struct {
    int64_t  timestamp_ns;     /* +0x00 */
    int64_t  sys_ts_ns;        /* +0x08 */
    int64_t  frame_number;     /* +0x10 */
    uint32_t width;            /* +0x18 */
    uint32_t height;           /* +0x1c */
    uint32_t format;           /* +0x20 */
    uint32_t size;             /* +0x24 */
    int64_t  exposure_ns;      /* +0x28 */
    uint32_t gain_or_flags;    /* +0x30 */
    uint8_t  exp_low;          /* +0x34 */
    uint8_t  reserved53;       /* +0x35 */
    uint8_t  cam_id;           /* +0x36: 4=eyeL, 5=eyeR, 6=mouth */
    uint8_t  pad55;            /* +0x37 */
    uint8_t *data;             /* +0x38 */
    uint8_t  ft_flag;          /* +0x40: 1 for FT */
    uint8_t  pad[63];
} eye_frame_item_t;
_Static_assert(sizeof(eye_frame_item_t) == 128, "eye_frame_item_t size");
_Static_assert(offsetof(eye_frame_item_t, data) == 56, "data offset");
_Static_assert(offsetof(eye_frame_item_t, ft_flag) == 64, "ft_flag offset");

typedef struct {
    uint8_t pupil_pos_valid;   /* +0 */
    uint8_t _p0[3];
    float   pupil_pos[2];      /* +4 */
    uint8_t pos_guide_valid;   /* +12 */
    uint8_t _p1[3];
    float   pos_guide[2];      /* +16 */
    uint8_t pupil_diam_valid;  /* +24 */
    uint8_t _p2[3];
    float   pupil_diam;        /* +28 */
    uint8_t gaze_pt_valid;     /* +32 */
    uint8_t _p3[3];
    float   gaze_pt[3];        /* +36 */
    uint8_t gaze_dir_valid;    /* +48 */
    uint8_t _p4[3];
    float   gaze_dir[3];       /* +52 */
    uint8_t openness_valid;    /* +64 */
    uint8_t _p5[3];
    float   openness;          /* +68 */
    uint8_t _tail[40];         /* +72..+111 */
} pico_single_eye_t;
_Static_assert(sizeof(pico_single_eye_t) == 112, "pico_single_eye_t size");

typedef struct {
    int64_t           timestamp;           /* +0 */
    pico_single_eye_t left;                /* +8 */
    pico_single_eye_t right;               /* +120 */
    uint8_t           comb_gaze_pt_valid;  /* +232 */
    uint8_t           _p6[3];
    float             comb_gaze_pt[3];     /* +236 */
    uint8_t           comb_gaze_dir_valid; /* +248 */
    uint8_t           _p7[3];
    float             comb_gaze_dir[3];    /* +252 */
    uint8_t           conv_dist_valid;     /* +264 */
    uint8_t           _p8[3];
    float             conv_dist;           /* +268 */
    uint8_t           ipd_valid;           /* +272 */
    uint8_t           _p9[3];
    float             ipd;                 /* +276 */
    float             fov_gaze[3];         /* +280 */
    int32_t           fov_gaze_valid;      /* +292 */
    uint8_t           _tail[128];
} eye_algo_result_t;
_Static_assert(offsetof(eye_algo_result_t, right) == 120, "right offset");
_Static_assert(offsetof(eye_algo_result_t, comb_gaze_dir) == 252, "comb_gaze_dir offset");

typedef struct {
    int64_t timestamp;             /* +0 */
    float   blendshapes[72];       /* +8 .. +295 */
    float   eyes_valid;            /* +296 */
    float   mouth_valid;           /* +300 */
    uint8_t _rest[588];            /* +304 .. +891 */
    uint8_t mode;                  /* +892 */
    uint8_t _pad[3];
} pico_ft_info_t;
_Static_assert(sizeof(pico_ft_info_t) == 896, "pico_ft_info_t size");
_Static_assert(offsetof(pico_ft_info_t, eyes_valid) == 296, "eyes_valid offset");

typedef void *(*fn_create_t)(const char *cfg);
typedef void  (*fn_destroy_t)(void *h);
typedef int   (*fn_start_t)(void *h, const char *mode);
typedef int   (*fn_stop_t)(void *h, const char *mode);
typedef int   (*fn_update_t)(void *h, const eye_frame_item_t *frames, int count);
typedef int   (*fn_set_param_t)(void *h, const char *key, const char *val);
typedef int   (*fn_reg_et_t)(void *h, void (*cb)(eye_algo_result_t *));
typedef int   (*fn_reg_ft_t)(void *h, void (*cb)(pico_ft_info_t *));
typedef float (*fn_raw_tongue_t)(void);

static pico4e_shm_t    *g_shm = NULL;
static volatile int     g_sig_stop = 0;
static fn_raw_tongue_t  g_get_raw_tongue = NULL;

static void on_signal(int sig)
{
    (void)sig;
    g_sig_stop = 1;
}

static int64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(BIONIC_CLK_BOOT, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + (int64_t)ts.tv_nsec;
}

static int xioctl(int fd, unsigned long req, void *arg)
{
    int r;
    do {
        r = ioctl(fd, req, arg);
    } while (r < 0 && ERRNO == BIONIC_EINTR);
    return r;
}

static void set_ir(int brightness)
{
    int fd = open("/sys/class/leds/pico4e:ir:eye/brightness", O_WRONLY);
    if (fd >= 0) {
        char buf[16];
        int n = snprintf(buf, sizeof(buf), "%d\n", brightness);
        if (n > 0) (void)write(fd, buf, (size_t)n);
        close(fd);
    }
    if (g_shm)
        g_shm->ir_active = (brightness > 0) ? 1U : 0U;
}

static void copy_eye_side(pico4e_eye_side_t *dst, const pico_single_eye_t *src)
{
    dst->openness_valid   = src->openness_valid;
    dst->gaze_dir_valid   = src->gaze_dir_valid;
    dst->gaze_pt_valid    = src->gaze_pt_valid;
    dst->pupil_diam_valid = src->pupil_diam_valid;
    dst->openness         = src->openness;
    memcpy(dst->gaze_dir, src->gaze_dir, sizeof(dst->gaze_dir));
    memcpy(dst->gaze_pt, src->gaze_pt, sizeof(dst->gaze_pt));
    dst->pupil_diam       = src->pupil_diam;
    memcpy(dst->pupil_pos, src->pupil_pos, sizeof(dst->pupil_pos));
}

static void on_eye_cb(eye_algo_result_t *r)
{
    if (!r || !g_shm) return;
    uint32_t seq = g_shm->eye_seq;
    g_shm->eye_seq = seq + 1U;
    __sync_synchronize();

    g_shm->eye.timestamp_ns        = r->timestamp;
    copy_eye_side(&g_shm->eye.left, &r->left);
    copy_eye_side(&g_shm->eye.right, &r->right);
    g_shm->eye.comb_gaze_dir_valid = r->comb_gaze_dir_valid;
    g_shm->eye.comb_gaze_pt_valid  = r->comb_gaze_pt_valid;
    g_shm->eye.conv_dist_valid     = r->conv_dist_valid;
    g_shm->eye.ipd_valid           = r->ipd_valid;
    memcpy(g_shm->eye.comb_gaze_dir, r->comb_gaze_dir, sizeof(g_shm->eye.comb_gaze_dir));
    memcpy(g_shm->eye.comb_gaze_pt, r->comb_gaze_pt, sizeof(g_shm->eye.comb_gaze_pt));
    g_shm->eye.conv_dist           = r->conv_dist;
    g_shm->eye.ipd                 = r->ipd;

    __sync_synchronize();
    g_shm->eye_seq = seq + 2U;
    g_shm->et_callbacks++;
}

static void on_face_cb(pico_ft_info_t *f)
{
    if (!f || !g_shm) return;
    uint32_t seq = g_shm->face_seq;
    g_shm->face_seq = seq + 1U;
    __sync_synchronize();

    g_shm->face.timestamp_ns = f->timestamp;
    memcpy(g_shm->face.blendshapes, f->blendshapes, sizeof(g_shm->face.blendshapes));
    if (g_get_raw_tongue) {
        float rt = g_get_raw_tongue();
        g_shm->face.blendshapes[PICO_BS_RAW_TONGUE_OUT] = (rt >= 0.0f) ? rt : 0.0f;
    }
    g_shm->face.eyes_valid   = f->eyes_valid;
    g_shm->face.mouth_valid  = f->mouth_valid;

    __sync_synchronize();
    g_shm->face_seq = seq + 2U;
    g_shm->ft_callbacks++;
}

/* ---- Minimal Bionic CAMSS + V4L2 OV680 capture ---- */
static int find_devnode(uint32_t maj, uint32_t min, char *out, size_t out_sz)
{
    char sys[96];
    snprintf(sys, sizeof(sys), "/sys/dev/char/%u:%u/uevent", maj, min);
    int fd = open(sys, O_RDONLY);
    if (fd < 0) return -1;
    char buf[512];
    long n = read(fd, buf, sizeof(buf) - 1);
    close(fd);
    if (n <= 0) return -1;
    buf[n] = '\0';
    char *p = strstr(buf, "DEVNAME=");
    if (!p) return -1;
    p += 8;
    char *nl = strchr(p, '\n');
    if (nl) *nl = '\0';
    snprintf(out, out_sz, "/dev/%.100s", p);
    return 0;
}

static int find_entity(int mfd, const char *name, bool exact, struct media_entity_desc *out)
{
    struct media_entity_desc ent;
    memset(&ent, 0, sizeof(ent));
    ent.id = MEDIA_ENT_ID_FLAG_NEXT;
    while (xioctl(mfd, MEDIA_IOC_ENUM_ENTITIES, &ent) == 0) {
        bool match = exact ? (strcmp(ent.name, name) == 0)
                           : (strstr(ent.name, name) != NULL);
        if (match) {
            *out = ent;
            return 0;
        }
        ent.id |= MEDIA_ENT_ID_FLAG_NEXT;
    }
    return -1;
}

static int enable_link(int mfd, uint32_t src_ent, uint16_t src_pad, uint32_t dst_ent, uint16_t dst_pad)
{
    struct media_link_desc lk;
    memset(&lk, 0, sizeof(lk));
    lk.source.entity = src_ent;
    lk.source.index  = src_pad;
    lk.source.flags  = MEDIA_PAD_FL_SOURCE;
    lk.sink.entity   = dst_ent;
    lk.sink.index    = dst_pad;
    lk.sink.flags    = MEDIA_PAD_FL_SINK;
    lk.flags         = MEDIA_LNK_FL_ENABLED;
    return xioctl(mfd, MEDIA_IOC_SETUP_LINK, &lk);
}

static int set_subdev_fmt(const struct media_entity_desc *ent, uint32_t pad)
{
    char dev[128];
    if (find_devnode(ent->dev.major, ent->dev.minor, dev, sizeof(dev)) < 0)
        return -1;
    int fd = open(dev, O_RDWR);
    if (fd < 0) return -1;
    struct v4l2_subdev_format fmt;
    memset(&fmt, 0, sizeof(fmt));
    fmt.which             = V4L2_SUBDEV_FORMAT_ACTIVE;
    fmt.pad               = pad;
    fmt.format.width      = OV680_W;
    fmt.format.height     = OV680_H;
    fmt.format.code       = V4L_MBUS_Y8_1X8;
    fmt.format.field      = V4L2_FIELD_NONE;
    fmt.format.colorspace = V4L2_COLORSPACE_RAW;
    int r = xioctl(fd, VIDIOC_SUBDEV_S_FMT, &fmt);
    close(fd);
    return r;
}

typedef struct {
    int    vfd;
    void  *bufs[NUM_V4L_BUFS];
    size_t blens[NUM_V4L_BUFS];
    int    stride;
} ov680_cap_t;

static void ov680_close(ov680_cap_t *c)
{
    if (c->vfd >= 0) {
        enum v4l2_buf_type bt = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        xioctl(c->vfd, VIDIOC_STREAMOFF, &bt);
        for (int i = 0; i < NUM_V4L_BUFS; i++) {
            if (c->bufs[i] && c->bufs[i] != BIONIC_MAP_FAILED)
                munmap(c->bufs[i], c->blens[i]);
            c->bufs[i] = NULL;
            c->blens[i] = 0;
        }
        close(c->vfd);
        c->vfd = -1;
    }
}

static int ov680_open(ov680_cap_t *c)
{
    memset(c, 0, sizeof(*c));
    c->vfd = -1;

    int mfd = -1;
    for (int i = 0; i < 8; i++) {
        char path[32];
        snprintf(path, sizeof(path), "/dev/media%d", i);
        int fd = open(path, O_RDWR);
        if (fd < 0) continue;
        struct media_device_info info;
        memset(&info, 0, sizeof(info));
        if (xioctl(fd, MEDIA_IOC_DEVICE_INFO, &info) == 0 && strstr(info.driver, "qcom-camss")) {
            mfd = fd;
            break;
        }
        close(fd);
    }
    if (mfd < 0) {
        dprintf(2, "pico4e-worker: qcom-camss media device not found\n");
        return -1;
    }

    struct media_entity_desc ent_sensor, ent_phy, ent_csid, ent_rdi, ent_vid;
    if ((find_entity(mfd, "pico4e-ov680", false, &ent_sensor) < 0 &&
         find_entity(mfd, "ov680", false, &ent_sensor) < 0) ||
        find_entity(mfd, "msm_csiphy2", true, &ent_phy) < 0 ||
        find_entity(mfd, "msm_csid5", true, &ent_csid) < 0 ||
        find_entity(mfd, "msm_vfe5_rdi0", true, &ent_rdi) < 0 ||
        find_entity(mfd, "msm_vfe5_video0", true, &ent_vid) < 0) {
        dprintf(2, "pico4e-worker: CAMSS OV680 entities missing\n");
        close(mfd);
        return -1;
    }

    if (enable_link(mfd, ent_phy.id, 1, ent_csid.id, 0) < 0 ||
        enable_link(mfd, ent_csid.id, 1, ent_rdi.id, 0) < 0) {
        dprintf(2, "pico4e-worker: SETUP_LINK failed errno=%d\n", ERRNO);
        close(mfd);
        return -1;
    }
    close(mfd);

    if (set_subdev_fmt(&ent_sensor, 0) < 0 ||
        set_subdev_fmt(&ent_phy, 0) < 0 || set_subdev_fmt(&ent_phy, 1) < 0 ||
        set_subdev_fmt(&ent_csid, 0) < 0 || set_subdev_fmt(&ent_csid, 1) < 0 ||
        set_subdev_fmt(&ent_rdi, 0) < 0 || set_subdev_fmt(&ent_rdi, 1) < 0) {
        dprintf(2, "pico4e-worker: SUBDEV_S_FMT failed\n");
        return -1;
    }

    char vdev[128];
    if (find_devnode(ent_vid.dev.major, ent_vid.dev.minor, vdev, sizeof(vdev)) < 0)
        return -1;

    c->vfd = open(vdev, O_RDWR | O_NONBLOCK);
    if (c->vfd < 0) {
        dprintf(2, "pico4e-worker: open(%s) failed errno=%d\n", vdev, ERRNO);
        return -1;
    }

    struct v4l2_format fmt;
    memset(&fmt, 0, sizeof(fmt));
    fmt.type                = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    fmt.fmt.pix_mp.width    = OV680_W;
    fmt.fmt.pix_mp.height   = OV680_H;
    fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_GREY;
    fmt.fmt.pix_mp.field    = V4L2_FIELD_NONE;
    fmt.fmt.pix_mp.num_planes = 1;
    if (xioctl(c->vfd, VIDIOC_S_FMT, &fmt) < 0) {
        dprintf(2, "pico4e-worker: VIDIOC_S_FMT failed errno=%d\n", ERRNO);
        ov680_close(c);
        return -1;
    }
    c->stride = (int)fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
    if (c->stride < (int)OV680_W) c->stride = (int)OV680_W;

    struct v4l2_requestbuffers req;
    memset(&req, 0, sizeof(req));
    req.count  = NUM_V4L_BUFS;
    req.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    req.memory = V4L2_MEMORY_MMAP;
    if (xioctl(c->vfd, VIDIOC_REQBUFS, &req) < 0 || req.count < 2) {
        ov680_close(c);
        return -1;
    }

    for (unsigned i = 0; i < req.count && i < NUM_V4L_BUFS; i++) {
        struct v4l2_buffer b;
        struct v4l2_plane p[1];
        memset(&b, 0, sizeof(b));
        memset(p, 0, sizeof(p));
        b.type     = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        b.memory   = V4L2_MEMORY_MMAP;
        b.index    = i;
        b.m.planes = p;
        b.length   = 1;
        if (xioctl(c->vfd, VIDIOC_QUERYBUF, &b) < 0) {
            ov680_close(c);
            return -1;
        }
        c->blens[i] = p[0].length;
        c->bufs[i]  = mmap(NULL, c->blens[i], BIONIC_PROT_RW, BIONIC_MAP_SHARED,
                           c->vfd, (long)p[0].m.mem_offset);
        if (c->bufs[i] == BIONIC_MAP_FAILED || xioctl(c->vfd, VIDIOC_QBUF, &b) < 0) {
            ov680_close(c);
            return -1;
        }
    }

    enum v4l2_buf_type bt = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (xioctl(c->vfd, VIDIOC_STREAMON, &bt) < 0) {
        dprintf(2, "pico4e-worker: VIDIOC_STREAMON failed errno=%d\n", ERRNO);
        ov680_close(c);
        return -1;
    }
    dprintf(1, "pico4e-worker: streaming %s (stride=%d)\n", vdev, c->stride);
    return 0;
}

int main(int argc, char **argv, char **envp)
{
    (void)argc;
    (void)argv;
    (void)envp;

    signal(BIONIC_SIGINT, on_signal);
    signal(BIONIC_SIGTERM, on_signal);

    int shm_fd = open(PICO4E_SHM_PATH, O_RDWR);
    if (shm_fd < 0) {
        dprintf(2, "pico4e-worker: open(%s) failed errno=%d\n", PICO4E_SHM_PATH, ERRNO);
        return 1;
    }
    g_shm = (pico4e_shm_t *)mmap(NULL, sizeof(pico4e_shm_t), BIONIC_PROT_RW, BIONIC_MAP_SHARED, shm_fd, 0);
    close(shm_fd);
    if (g_shm == BIONIC_MAP_FAILED) {
        dprintf(2, "pico4e-worker: mmap shm failed\n");
        return 1;
    }

    mkdir("/data/misc", 0755);
    mkdir("/data/misc/pxr", 0755);
    mkdir("/data/misc/pxr/avatar", 0755);
    mkdir("/data/misc/pxr/eyecalib", 0755);
    setenv("ADSP_LIBRARY_PATH", "/system/lib64;/vendor/lib/rfsa/adsp;/vendor/dsp/cdsp;/pico4e", 1);

    void *shim = dlopen("/pico4e/libpico4e-snpe-shim.so", BIONIC_RTLD_NOW);
    if (shim)
        g_get_raw_tongue = (fn_raw_tongue_t)dlsym(shim, "pico4e_snpe_get_raw_tongue");

    void *lib = dlopen("/pico4e/libpxreyetracking.phoenix.so", BIONIC_RTLD_NOW);
    if (!lib) {
        dprintf(2, "pico4e-worker: dlopen libpxreyetracking.phoenix.so: %s\n", dlerror());
        return 1;
    }

    fn_create_t    et_create    = (fn_create_t)dlsym(lib, "createHandle");
    fn_destroy_t   et_destroy   = (fn_destroy_t)dlsym(lib, "destroyHandle");
    fn_start_t     et_start     = (fn_start_t)dlsym(lib, "startAlgorithm");
    fn_stop_t      et_stop      = (fn_stop_t)dlsym(lib, "stopAlgorithm");
    fn_update_t    et_update    = (fn_update_t)dlsym(lib, "updateImage");
    fn_set_param_t et_set_param = (fn_set_param_t)dlsym(lib, "setAlgorithmParameters");
    fn_reg_et_t    et_reg       = (fn_reg_et_t)dlsym(lib, "AlgoResultCallbackRegister");

    fn_create_t    ft_create    = (fn_create_t)dlsym(lib, "pico_ft_createHandle");
    fn_destroy_t   ft_destroy   = (fn_destroy_t)dlsym(lib, "pico_ft_destroyHandle");
    fn_start_t     ft_start     = (fn_start_t)dlsym(lib, "pico_ft_startAlgorithm");
    fn_stop_t      ft_stop      = (fn_stop_t)dlsym(lib, "pico_ft_stopAlgorithm");
    fn_update_t    ft_update    = (fn_update_t)dlsym(lib, "pico_ft_updateImage");
    fn_reg_ft_t    ft_reg       = (fn_reg_ft_t)dlsym(lib, "pico_ft_algoResultCallbackRegister");

    if (!et_create || !et_start || !et_update || !et_reg ||
        !ft_create || !ft_start || !ft_update || !ft_reg) {
        dprintf(2, "pico4e-worker: missing required libpxreyetracking symbols\n");
        dlclose(lib);
        return 1;
    }

    uint8_t *ch_buf[3];
    for (int c = 0; c < 3; c++)
        ch_buf[c] = (uint8_t *)malloc(TILE_W * TILE_H);
    uint8_t *zero_buf = (uint8_t *)calloc(1, TILE_W * TILE_H);

    void *et = NULL;
    void *ft = NULL;
    bool algos_init = false;
    uint32_t applied_ipd = 6350;

    ov680_cap_t cap;
    memset(&cap, 0, sizeof(cap));
    cap.vfd = -1;

    int init_ppid = getppid();
    g_shm->worker_ready = 1U;
    dprintf(1, "pico4e-worker: ready (ppid=%d)\n", init_ppid);

    int64_t last_ir_kick_ns = 0;
    int64_t last_frame_ns   = 0;
    int64_t last_ft_ns      = 0;
    uint64_t frame_no       = 0;

    /* Pace CPU face-tracking (mouth.pd) to PICO4E_FT_MAX_HZ (default 20 Hz)
     * to cut big-core heat and keep CPU headroom for Steam Link / compositor,
     * while CDSP eye tracking continues at full 60 FPS. */
    int ft_max_hz = 20;
    const char *ft_env = getenv("PICO4E_FT_MAX_HZ");
    if (ft_env && ft_env[0] >= '1' && ft_env[0] <= '9') {
        int v = 0;
        for (int i = 0; ft_env[i] >= '0' && ft_env[i] <= '9' && i < 3; i++)
            v = v * 10 + (ft_env[i] - '0');
        if (v >= 5 && v <= 60)
            ft_max_hz = v;
    }
    int64_t ft_min_interval_ns = 1000000000LL / (int64_t)ft_max_hz;

    while (!g_sig_stop && !g_shm->stop_requested && getppid() == init_ppid) {
        if (!g_shm->capture_enable) {
            if (cap.vfd >= 0) {
                set_ir(0);
                ov680_close(&cap);
                g_shm->worker_streaming = 0U;
                dprintf(1, "pico4e-worker: idle (IR off, camera closed)\n");
            }
            usleep(100000);
            continue;
        }

        /* Lazy-init SNPE ET & FT engines on first active session */
        if (!algos_init) {
            uint32_t ipd = g_shm->ipd_hundredths_mm;
            if (ipd < 5500 || ipd > 7500) ipd = 6350;
            applied_ipd = ipd;

            char et_cfg[512];
            snprintf(et_cfg, sizeof(et_cfg),
                "data_path:/pico4e/avatar;"
                "lib_path:/system/lib64;"
                "cam_path:/mnt/vendor/persist/pvr/mav0;"
                "save_path:/data/misc/pxr/avatar;"
                "calib_path:/data/misc/pxr/eyecalib;"
                "et_mode:tob;ipd_position:%u;cam_path:/mnt/vendor/persist/pvr/mav0;",
                ipd);
            const char *ft_cfg =
                "data_path:/pico4e/avatar;"
                "lib_path:/system/lib64;"
                "cam_path:/mnt/vendor/persist/pvr/mav0;"
                "save_path:/data/misc/pxr/avatar;"
                "calib_path:/data/misc/pxr/eyecalib;";

            et = et_create(et_cfg);
            if (et) {
                et_reg(et, on_eye_cb);
                et_start(et, "et");
            }
            ft = ft_create(ft_cfg);
            if (ft) {
                ft_reg(ft, on_face_cb);
                ft_start(ft, "ft");
            }
            algos_init = true;
            dprintf(1, "pico4e-worker: engines started (et=%p ft=%p ipd=%u)\n", et, ft, ipd);
        }

        if (cap.vfd < 0) {
            if (ov680_open(&cap) < 0) {
                set_ir(0);
                usleep(1000000);
                continue;
            }
            set_ir(255);
            last_ir_kick_ns = now_ns();
            last_frame_ns   = last_ir_kick_ns;
            g_shm->worker_streaming = 1U;
        }

        int64_t tnow = now_ns();
        if (tnow - last_ir_kick_ns >= 1500000000LL) {
            set_ir(255);
            last_ir_kick_ns = tnow;
        }

        /* Update IPD dynamically if changed */
        uint32_t want_ipd = g_shm->ipd_hundredths_mm;
        if (et && et_set_param && want_ipd >= 5500 && want_ipd <= 7500 && want_ipd != applied_ipd) {
            char ibuf[16];
            snprintf(ibuf, sizeof(ibuf), "%u", want_ipd);
            et_set_param(et, "ipd_position", ibuf);
            applied_ipd = want_ipd;
        }

        struct pollfd pfd = { .fd = cap.vfd, .events = POLLIN };
        int pr = poll(&pfd, 1, 200);

        struct v4l2_buffer b;
        struct v4l2_plane p[1];
        memset(&b, 0, sizeof(b));
        memset(p, 0, sizeof(p));
        b.type     = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        b.memory   = V4L2_MEMORY_MMAP;
        b.m.planes = p;
        b.length   = 1;
        /* On a camera error poll() returns at once and no frame can be taken. That used to loop here at
         * full speed and never reach the reopen below. */
        bool got_frame = pr > 0 && xioctl(cap.vfd, VIDIOC_DQBUF, &b) == 0;
        if (!got_frame) {
            if (pr > 0) usleep(5000);
            if (now_ns() - last_frame_ns > 3000000000LL) {
                dprintf(2, "pico4e-worker: OV680 stream stall >3s, reopening\n");
                set_ir(0);
                ov680_close(&cap);
                g_shm->worker_streaming = 0U;
                usleep(1500000);
            }
            continue;
        }

        const uint8_t *raw = (const uint8_t *)cap.bufs[b.index];
        int stride = cap.stride;
        bool calc_mean = ((frame_no % 30) == 0);
        uint64_t sum[3] = { 0, 0, 0 };

        for (int y = 0; y < (int)TILE_H; y++) {
            const uint8_t *r0 = raw + (size_t)(y * 4 + 0) * (size_t)stride;
            const uint8_t *r1 = raw + (size_t)(y * 4 + 1) * (size_t)stride;
            const uint8_t *r2 = raw + (size_t)(y * 4 + 2) * (size_t)stride;
            memcpy(ch_buf[0] + (size_t)y * TILE_W, r0, TILE_W);
            memcpy(ch_buf[1] + (size_t)y * TILE_W, r1, TILE_W);
            memcpy(ch_buf[2] + (size_t)y * TILE_W, r2, TILE_W);
            if (calc_mean) {
                for (int x = 0; x < (int)TILE_W; x += 4) {
                    sum[0] += r0[x];
                    sum[1] += r1[x];
                    sum[2] += r2[x];
                }
            }
        }
        xioctl(cap.vfd, VIDIOC_QBUF, &b);

        last_frame_ns = now_ns();
        frame_no++;
        g_shm->frames_captured = frame_no;
        if (calc_mean) {
            g_shm->frame_mean[0] = (float)sum[0] / 40000.0f;
            g_shm->frame_mean[1] = (float)sum[1] / 40000.0f;
            g_shm->frame_mean[2] = (float)sum[2] / 40000.0f;
        }

        eye_frame_item_t items[3];
        memset(items, 0, sizeof(items));
        for (int c = 0; c < 3; c++) {
            items[c].timestamp_ns = last_frame_ns;
            items[c].sys_ts_ns    = last_frame_ns;
            items[c].frame_number = (int64_t)frame_no;
            items[c].width        = TILE_W;
            items[c].height       = TILE_H;
            items[c].size         = TILE_W * TILE_H;
            items[c].exposure_ns  = 2000000;
            items[c].cam_id       = (uint8_t)(4 + c);
            items[c].data         = ch_buf[c];
        }

        if (et) {
            /* Submit synchronized stereo pair matching ET updateImage's L/R brightness selector */
            eye_frame_item_t pair[2];
            pair[0] = items[0];
            pair[1] = items[1];
            pair[1].data = zero_buf;
            et_update(et, pair, 2);

            pair[0] = items[0];
            pair[0].data = zero_buf;
            pair[1] = items[1];
            et_update(et, pair, 2);
        }

        if (ft && (last_frame_ns - last_ft_ns) >= ft_min_interval_ns) {
            last_ft_ns = last_frame_ns;
            items[0].ft_flag = 1;
            items[1].ft_flag = 1;
            items[2].ft_flag = 1;
            ft_update(ft, items, 3);
        }
    }

    set_ir(0);
    ov680_close(&cap);
    g_shm->worker_streaming = 0U;
    g_shm->worker_ready = 0U;

    if (et) { et_stop(et, "et"); et_destroy(et); }
    if (ft) { ft_stop(ft, "ft"); ft_destroy(ft); }

    for (int c = 0; c < 3; c++) free(ch_buf[c]);
    free(zero_buf);
    dlclose(lib);
    munmap(g_shm, sizeof(pico4e_shm_t));
    dprintf(1, "pico4e-worker: clean exit\n");
    return 0;
}
