/*
 * Non-destructive proxy driver_monado.so for PICO 4 / PICO 4 Enterprise.
 *
 * Loads the stock SteamOS /usr/share/steamvr-monado/bin/linuxarm64/driver_monado.so,
 * dynamically locates its R_AARCH64_GLOB_DAT GOT slots (zero hardcoded offsets),
 * and taps:
 *   1. pico4_blemcu_parse     -> raw 200B radio packets (controllers + trackers ID 3..5)
 *   2. Tracker::process_frame -> 25 Hz 4-camera IR LED frames + SLAM head pose
 *   3. Tracker::add_imu       -> 500 Hz controller calibrated SI IMUs + SLAM head pose
 *   4. pico4_slam_get_head_pose -> latest OpenXR (Y-up) head pose
 *   5. ioctl (spidev0.0 only) -> A5 02/03/05 tracker connect frames + allowlisted SPI mailbox
 *
 * All data is published lock-free to /dev/shm/pico4-swift.mmap.
 * Safety: bootloader, OTA, flash, and controller-pairing SPI commands are hard-blocked.
 */
#define _GNU_SOURCE
#include "pico4_swift_shm.h"
#include "eye_bridge.h"

#include <dlfcn.h>
#include <elf.h>
#include <errno.h>
#include <fcntl.h>
#include <link.h>
#include <linux/spi/spidev.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#define REAL_DRIVER_PATH "/usr/share/steamvr-monado/bin/linuxarm64/driver_monado.so"

/* Mirror of pico4::ctrack::Pose (Eigen::Quaterniond [x,y,z,w] + Eigen::Vector3d [x,y,z]) */
struct ctrack_pose {
    double q[4];
    double t[3];
};

/* Mirror of pico4::ctrack::ImageView */
struct ctrack_image_view {
    const uint8_t *data;
    int32_t width;
    int32_t height;
    int32_t stride;
};

/* Mirror of pico4::ctrack::ImuSample */
struct ctrack_imu_sample {
    int64_t t_ns;
    double  gyro[3];
    double  accel[3];
    double  temperature;
    uint8_t status;
    uint8_t pad[7];
};

/* Mirror of Monado xrt_space_relation (verified from driver_monado.so 0x60dc4..0x60dfc:
 * relation_flags at +0 (0x3f = all 6 bits), ori at +4, pos at +20, lin_vel at +32, ang_vel at +44) */
struct monado_space_relation {
    uint32_t relation_flags;
    float    ori[4];     /* +4..+19: x, y, z, w */
    float    pos[3];     /* +20..+31: x, y, z */
    float    lin_vel[3]; /* +32..+43: x, y, z (m/s, OpenXR world) */
    float    ang_vel[3]; /* +44..+55: x, y, z (rad/s, OpenXR world) */
};

/* Mirror of pico4_cam_next output struct (verified from driver_monado.so 0x75230..0x752e0
 * and frame handler 0x64904..0x64980: row 0 is 640 uint16_t words at +56, stride at +52). */
struct pico4_cam_frame {
    uint32_t        cam_id;      /* +0: 0..3 tracking cams, 4 RGB */
    uint32_t        pad0;        /* +4 */
    uint64_t        frame_seq;   /* +8 */
    int64_t         t_mono_ns;   /* +16 */
    int64_t         t_raw_ns;    /* +24 */
    int64_t         t_qtimer_ns; /* +32 */
    uint32_t        width;       /* +40: 640 */
    uint32_t        height;      /* +44: 480 */
    uint32_t        format;      /* +48 */
    uint32_t        stride;      /* +52: 1280 */
    const uint16_t *raw_row0;    /* +56: 640 uint16_t embedded metadata row 0 */
    const uint16_t *img_row1;    /* +64: raw_row0 + 640 (first image row) */
    uint64_t        size;        /* +72: 0x96500 */
    uint32_t        slot_idx;    /* +80 */
    uint32_t        pad1;        /* +84 */
};
_Static_assert(offsetof(struct pico4_cam_frame, stride) == 52, "cam_frame stride offset");
_Static_assert(offsetof(struct pico4_cam_frame, raw_row0) == 56, "cam_frame raw_row0 offset");

typedef void *(*fn_hmd_driver_factory)(const char *iface_name, int *return_code);
typedef bool (*fn_blemcu_parse)(const uint8_t *data, size_t size, void *out);
typedef void (*fn_process_frame)(void *this_ptr, int64_t t_ns, const struct ctrack_pose *head, const struct ctrack_image_view imgs[4]);
typedef void (*fn_add_imu)(void *this_ptr, int hand, const struct ctrack_imu_sample *sample, const struct ctrack_pose *head);
typedef bool (*fn_get_head_pose)(void *slam, int64_t at_ns, struct monado_space_relation *out);
typedef int  (*fn_ioctl)(int fd, unsigned long req, ...);
typedef int  (*fn_cam_next)(void *cam, struct pico4_cam_frame *out, int timeout_ms);
typedef void (*fn_ctrack_push_frames)(void *ctrack, int64_t t_ns, const uint8_t *const ptrs[4], int stride);

static void *g_real_handle = NULL;
static fn_hmd_driver_factory g_real_factory = NULL;
static fn_blemcu_parse       g_real_blemcu_parse = NULL;
static fn_process_frame      g_real_process_frame = NULL;
static fn_add_imu            g_real_add_imu = NULL;
static fn_get_head_pose      g_real_get_head_pose = NULL;
static fn_ioctl              g_real_ioctl = NULL;
static fn_cam_next           g_real_cam_next = NULL;
static fn_ctrack_push_frames g_real_ctrack_push_frames = NULL;

static struct pico4_swift_shm *g_shm = NULL;
static pthread_once_t g_init_once = PTHREAD_ONCE_INIT;

/* Station SPI fd tracking & mailbox state (accessed only on station poll thread) */
static int g_spidev_fd = -1;
static int g_spi_inflight = 0;
static uint32_t g_spi_inflight_seq = 0;
static int64_t g_spi_inflight_deadline_ns = 0;
static uint8_t g_spi_expect_target = 0;
static uint8_t g_spi_expect_cmd = 0;
static uint8_t g_spi_expect_sub = 0;
static uint8_t g_spi_expect_sub_mask = 0;
static uint8_t g_spi_last_rx[40];

static inline int64_t mono_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

static inline uint64_t read_qtimer(void) {
#if defined(__aarch64__)
    uint64_t v;
    __asm__ volatile("mrs %0, cntvct_el0" : "=r"(v));
    return v;
#else
    return 0;
#endif
}

static uint8_t station_crc8(const uint8_t *buf, size_t len) {
    uint8_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        crc ^= buf[i];
        for (int b = 0; b < 8; b++) {
            if (crc & 1u) {
                crc = (uint8_t)((crc >> 1) ^ 0x8Cu);
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

/*
 * Strict hardware-safety allowlist for station SPI mailbox injection.
 * NEVER permits bootloader, OTA, flash, poweroff/shipmode, or controller-pairing commands.
 */
static bool spi_frame_allowlisted(const uint8_t tx[40]) {
    if (tx[0] != 0xAA) return false;
    if (station_crc8(tx, 39) != tx[39]) return false;

    uint8_t target = tx[1];
    uint8_t cmd    = tx[2];

    /* Tracker targets 0x04..0x06 (trackers 0, 1, 2):
     *   0x02: read calibration chunk (1..20)
     *   0x03: read tracker info
     *   0x12: read battery status
     *   0x13: set tracker cali state (0/1)
     *   0x14: read tracker SN / devinfo
     *   0x15: set alg integration upload
     *   0x29: read tracker fw version
     *   0x2F: set IR LED gear (1..10)
     */
    if (target == 0x04 || target == 0x05 || target == 0x06) {
        if (cmd == 0x02) return tx[3] >= 1 && tx[3] <= 20;
        if (cmd == 0x03 || cmd == 0x12 || cmd == 0x14 || cmd == 0x15 || cmd == 0x29) return true;
        if (cmd == 0x13) return tx[3] <= 2;
        if (cmd == 0x2F) return tx[3] >= 1 && tx[3] <= 10;
        return false;
    }
    /* Station target 0x01 strictly scoped to trackers & read-only diagnostics:
     *   0x07: _SetImuStreaming (ONLY tracker roles >= 2, NEVER controllers 0/1)
     *   0x1F: AP_SPI_CMD_SET_LOG_UPLOAD (0=fatal only, 1=info/warn diagnostic)
     *   0x22: get (sub=1) or set (sub=0) tracker work mode
     *   0x27: set tracker RF antenna (tid 0..2, ant 0..1)
     *   0x2B: _SetCaliSuccess (ONLY tracker bits 0x04|0x08|0x10)
     *   0x2C: read-only discovery/radio state query (sub=0xFF ONLY)
     *   0x2D: station_reduce query (sub=2) or off/set (sub=0/1)
     *   0x30: read-only whitelist query
     *   0x38: SetTrackerAutoStart (0/1)
     */
    if (target == 0x01) {
        if (cmd == 0x07 && tx[3] >= 2 && tx[3] <= 5 && tx[4] <= 1) return true;
        if (cmd == 0x1F && tx[3] <= 1) return true;
        if (cmd == 0x22 && (tx[3] == 0x00 || tx[3] == 0x01)) return true;
        if (cmd == 0x27 && tx[3] <= 2 && tx[4] <= 1) return true;
        if (cmd == 0x2B && (tx[3] & ~0x1Cu) == 0 && tx[3] != 0 && tx[4] <= 1) return true;
        if (cmd == 0x2C && tx[3] == 0xFF) return true;
        if (cmd == 0x2D && tx[3] <= 2) return true;
        if (cmd == 0x30) return true;
        if (cmd == 0x38 && tx[3] <= 1) return true;
    }
    return false;
}

/* Check whether fd points to /dev/spidev0.0 */
static bool is_spidev_fd(int fd) {
    if (fd < 0) return false;
    if (fd == g_spidev_fd) return true;
    char link_path[64], target[256];
    snprintf(link_path, sizeof(link_path), "/proc/self/fd/%d", fd);
    ssize_t n = readlink(link_path, target, sizeof(target) - 1);
    if (n > 0) {
        target[n] = '\0';
        if (strstr(target, "spidev0.0") != NULL) {
            g_spidev_fd = fd;
            return true;
        }
    }
    return false;
}

/* ---- Hook 1: pico4_blemcu_parse ---- */
static bool hook_blemcu_parse(const uint8_t *data, size_t size, void *out) {
    if (g_shm != NULL && data != NULL && size >= 13 && data[0] == 0x5A) {
        int64_t now = mono_ns();
        uint64_t qt = read_qtimer();
        /* Update qtimer offset: qtimer is 19.2 MHz -> ns = qt * 1000 / 19.2 = qt * 125 / 2.4 */
        int64_t qt_ns = (int64_t)(((__uint128_t)qt * 1000000000ULL) / 19200000ULL);
        __atomic_store_n(&g_shm->qtimer_offset_ns, now - qt_ns, __ATOMIC_RELAXED);
        __atomic_store_n(&g_shm->tap_heartbeat_ns, now, __ATOMIC_RELAXED);

        /* Quick scan for record device counters */
        size_t rlen = data[12];
        size_t end = (13 + rlen <= size) ? (13 + rlen) : size;
        size_t pos = 13;
        while (pos + 3 <= end) {
            size_t len = data[pos];
            if (len < 3 || pos + len > end) break;
            uint8_t dev = data[pos + 2] & 0x3Fu;
            if (dev == 1 || dev == 2) {
                __atomic_fetch_add(&g_shm->blemcu_ctrl_recs[dev - 1], 1, __ATOMIC_RELAXED);
            } else if (dev >= 3 && dev <= 5) {
                __atomic_fetch_add(&g_shm->blemcu_tracker_recs[dev - 3], 1, __ATOMIC_RELAXED);
            }
            pos += len;
        }

        uint64_t idx = __atomic_load_n(&g_shm->ble_written, __ATOMIC_RELAXED);
        struct pico4_swift_ble_pkt *slot = &g_shm->ble_ring[idx & (PICO4_SWIFT_BLE_RING - 1u)];
        slot->arrival_ns = now;
        slot->qtimer_ticks = qt;
        size_t copy_n = size > sizeof(slot->raw) ? sizeof(slot->raw) : size;
        slot->raw_len = (uint16_t)copy_n;
        slot->flags = 0;
        slot->seq = (uint32_t)(idx + 1u);
        memcpy(slot->raw, data, copy_n);
        __atomic_store_n(&g_shm->ble_written, idx + 1u, __ATOMIC_RELEASE);
        __atomic_fetch_add(&g_shm->blemcu_pkts_total, 1, __ATOMIC_RELAXED);
    }
    return g_real_blemcu_parse(data, size, out);
}

/* ---- Row-0 IR LED metadata tracking (camera thread -> Runner thread via exact t_ns) ---- */
struct cam_led_meta {
    int64_t  seen_ns;
    uint16_t linecnt;
    uint16_t gain;
    uint8_t  tracker_id;
    uint8_t  frame_type;
    uint8_t  raw81;
    uint8_t  raw82;
    uint8_t  valid;
};

struct frame_meta_entry {
    int64_t  t_ns;
    uint16_t linecnt;
    uint16_t gain;
    uint8_t  tracker_id;
    uint8_t  frame_type;
    uint8_t  raw81;
    uint8_t  raw82;
    uint8_t  valid;
};

#define FRAME_META_RING 16u
static struct cam_led_meta     g_cam_led_meta[4];
static struct frame_meta_entry g_frame_meta_ring[FRAME_META_RING];
static uint32_t                g_frame_meta_w = 0;
static volatile int            g_frame_meta_lock = 0;
static uint32_t                g_meta_log_count = 0;

/* ---- Hook 6: pico4_cam_next ----
 * Captures OV7251 embedded row-0 metadata (row0[81] = tracker_id, row0[82] = frame_type,
 * row0[6..7] = linecnt, row0[4] = gain) before driver_monado strips row 0. */
static int hook_cam_next(void *cam, struct pico4_cam_frame *out, int timeout_ms) {
    int ret = g_real_cam_next(cam, out, timeout_ms);
    if (ret == 0 && g_shm != NULL && out != NULL &&
        out->cam_id < 4u && out->raw_row0 != NULL && out->stride >= 166u) {
        const uint16_t *r0 = out->raw_row0;
        uint16_t r4  = r0[4];
        uint16_t r6  = r0[6];
        uint16_t r7  = r0[7];
        uint16_t r81 = r0[81];
        uint16_t r82 = r0[82];
        if (((r4 | r6 | r7 | r82) <= 0x3FFu)) {
            uint8_t ftype = (uint8_t)((r82 >> 2) & 0xFu);
            if (ftype == 2u) {
                struct cam_led_meta *m = &g_cam_led_meta[out->cam_id];
                m->seen_ns    = mono_ns();
                m->tracker_id = (uint8_t)((r81 >> 2) & 0xFu);
                m->frame_type = ftype;
                m->raw81      = (uint8_t)((r81 >> 2) & 0xFFu);
                m->raw82      = (uint8_t)((r82 >> 2) & 0xFFu);
                m->linecnt    = (uint16_t)((((r6 >> 2) & 0xFu) << 8) | ((r7 >> 2) & 0xFFu));
                m->gain       = (uint16_t)((r4 >> 2) & 0xFFu);
                m->valid      = 1u;
                __atomic_fetch_add(&g_shm->cam_next_led_frames, 1, __ATOMIC_RELAXED);
            }
        }
    }
    return ret;
}

/* ---- Hook 7: pico4_ctrack_push_frames ----
 * Invoked synchronously on the camera thread as soon as all 4 cameras for a short-exp
 * frame arrive, with the EXACT t_ns later passed to Tracker::process_frame. */
static void hook_ctrack_push_frames(void *ctrack, int64_t t_ns,
                                    const uint8_t *const ptrs[4], int stride) {
    if (g_shm != NULL) {
        int64_t now = mono_ns();
        uint8_t votes[16] = {0};
        uint8_t best_tid = 0;
        uint8_t best_votes = 0;
        uint16_t best_linecnt = 2;
        uint16_t best_gain = 1;
        uint8_t best_raw81 = 0, best_raw82 = 0;
        int found = 0;

        for (int c = 0; c < 4; c++) {
            const struct cam_led_meta *m = &g_cam_led_meta[c];
            if (!m->valid) continue;
            if ((now - m->seen_ns) > 25000000LL) continue; /* stale (>25 ms) */
            if (!found) {
                best_linecnt = m->linecnt;
                best_gain    = m->gain;
                best_raw81   = m->raw81;
                best_raw82   = m->raw82;
                found = 1;
            }
            uint8_t tid = m->tracker_id & 0xFu;
            votes[tid]++;
            if (votes[tid] > best_votes || (votes[tid] == best_votes && tid != 0 && best_tid == 0)) {
                best_votes   = votes[tid];
                best_tid     = tid;
                best_linecnt = m->linecnt;
                best_gain    = m->gain;
                best_raw81   = m->raw81;
                best_raw82   = m->raw82;
            }
        }

        if (found) {
            while (__atomic_exchange_n(&g_frame_meta_lock, 1, __ATOMIC_ACQUIRE)) {}
            struct frame_meta_entry *e = &g_frame_meta_ring[g_frame_meta_w & (FRAME_META_RING - 1u)];
            e->t_ns       = t_ns;
            e->linecnt    = best_linecnt;
            e->gain       = best_gain;
            e->tracker_id = best_tid;
            e->frame_type = 2u;
            e->raw81      = best_raw81;
            e->raw82      = best_raw82;
            e->valid      = 1u;
            g_frame_meta_w++;
            __atomic_store_n(&g_frame_meta_lock, 0, __ATOMIC_RELEASE);

            if (g_meta_log_count < 12u) {
                g_meta_log_count++;
                fprintf(stderr,
                        "pico4-swift-tap: led_meta #%u t_ns=%lld tid=%u raw81=0x%02x raw82=0x%02x linecnt=%u gain=%u\n",
                        g_meta_log_count, (long long)t_ns, (unsigned)best_tid,
                        (unsigned)best_raw81, (unsigned)best_raw82,
                        (unsigned)best_linecnt, (unsigned)best_gain);
            }
        }
    }
    g_real_ctrack_push_frames(ctrack, t_ns, ptrs, stride);
}

/* ---- Hook 2: pico4::ctrack::Tracker::process_frame ---- */
static void hook_process_frame(void *this_ptr, int64_t t_ns,
                               const struct ctrack_pose *head,
                               const struct ctrack_image_view imgs[4]) {
    if (g_shm != NULL && head != NULL && imgs != NULL) {
        struct frame_meta_entry meta;
        memset(&meta, 0, sizeof(meta));
        while (__atomic_exchange_n(&g_frame_meta_lock, 1, __ATOMIC_ACQUIRE)) {}
        /* Exact t_ns match first, else closest within 4 ms */
        int matched = 0;
        int64_t best_diff = 4000000LL;
        for (uint32_t k = 0; k < FRAME_META_RING; k++) {
            uint32_t idx = (g_frame_meta_w - 1u - k) & (FRAME_META_RING - 1u);
            const struct frame_meta_entry *e = &g_frame_meta_ring[idx];
            if (!e->valid) continue;
            if (e->t_ns == t_ns) {
                meta = *e;
                matched = 1;
                break;
            }
            int64_t d = e->t_ns - t_ns;
            if (d < 0) d = -d;
            if (d < best_diff) {
                best_diff = d;
                meta = *e;
                matched = 1;
            }
        }
        __atomic_store_n(&g_frame_meta_lock, 0, __ATOMIC_RELEASE);

        uint64_t cur = __atomic_load_n(&g_shm->led_written, __ATOMIC_RELAXED);
        struct pico4_swift_led_slot *slot = &g_shm->led_slots[cur & (PICO4_SWIFT_LED_SLOTS - 1u)];
        uint64_t s = __atomic_load_n(&slot->seq, __ATOMIC_RELAXED);
        __atomic_store_n(&slot->seq, s + 1u, __ATOMIC_RELEASE); /* odd = writing */

        slot->t_ns = t_ns;
        memcpy(slot->head_q, head->q, sizeof(slot->head_q));
        memcpy(slot->head_t, head->t, sizeof(slot->head_t));
        slot->tracker_id = matched ? meta.tracker_id : 0u;
        slot->frame_type = matched ? meta.frame_type : 0u;
        slot->raw81      = matched ? meta.raw81 : 0u;
        slot->raw82      = matched ? meta.raw82 : 0u;
        slot->linecnt    = matched ? meta.linecnt : 2u;
        slot->gain       = matched ? meta.gain : 1u;
        slot->meta_valid = matched ? 1u : 0u;

        for (int c = 0; c < 4; c++) {
            int w = imgs[c].width;
            int h = imgs[c].height;
            int st = imgs[c].stride;
            if (w < 0) w = 0;
            if (h < 0) h = 0;
            if (w > (int)PICO4_SWIFT_LED_W) w = (int)PICO4_SWIFT_LED_W;
            if (h > (int)PICO4_SWIFT_LED_H) h = (int)PICO4_SWIFT_LED_H;
            slot->width[c] = w;
            slot->height[c] = h;
            slot->stride[c] = w;
            if (imgs[c].data != NULL && w > 0 && h > 0 && st >= w) {
                if (st == w) {
                    memcpy(slot->pixels[c], imgs[c].data, (size_t)w * (size_t)h);
                } else {
                    for (int r = 0; r < h; r++) {
                        memcpy(slot->pixels[c] + (size_t)r * (size_t)w,
                               imgs[c].data + (size_t)r * (size_t)st, (size_t)w);
                    }
                }
            }
        }

        __atomic_store_n(&slot->seq, s + 2u, __ATOMIC_RELEASE); /* even = stable */
        __atomic_store_n(&g_shm->led_written, cur + 1u, __ATOMIC_RELEASE);
        __atomic_fetch_add(&g_shm->led_frames_total, 1, __ATOMIC_RELAXED);
        if (matched) {
            __atomic_fetch_add(&g_shm->led_tid_counts[meta.tracker_id & 7u], 1, __ATOMIC_RELAXED);
        }
    }
    g_real_process_frame(this_ptr, t_ns, head, imgs);
}

/* ---- Hook 3: pico4::ctrack::Tracker::add_imu ---- */
static volatile int g_ctrl_imu_lock = 0;
static volatile int g_head_unpred_lock = 0;

static void push_ctrl_imu_head_slam(int64_t t_ns, const struct monado_space_relation *rel) {
    /* Exact inverse of driver_monado.so (0x60c30..0x60dfc): OpenXR Y-up -> SLAM-W (+x up) */
    const float *q_xr = rel->ori;
    const float *p_xr = rel->pos;
    double qx =  (double)q_xr[1];
    double qy = -(double)q_xr[0];
    double qz =  (double)q_xr[2];
    double qw =  (double)q_xr[3];
    const double ex = -0.025, ey = 0.052, ez = 0.040;
    double tx = 2.0 * (qy * ez - qz * ey);
    double ty = 2.0 * (qz * ex - qx * ez);
    double tz = 2.0 * (qx * ey - qy * ex);
    double rx = ex + qw * tx + (qy * tz - qz * ty);
    double ry = ey + qw * ty + (qz * tx - qx * tz);
    double rz = ez + qw * tz + (qx * ty - qy * tx);

    /* Publish unpredicted 'now' OpenXR head pose for 0-ms-skew PICO-Motion-Bridge UDP */
    if (!__atomic_exchange_n(&g_head_unpred_lock, 1, __ATOMIC_ACQUIRE)) {
        uint64_t s = __atomic_load_n(&g_shm->head_unpred.seq, __ATOMIC_RELAXED) & ~1ULL;
        __atomic_store_n(&g_shm->head_unpred.seq, s + 1u, __ATOMIC_RELEASE);
        g_shm->head_unpred.at_ns = t_ns;
        memcpy(g_shm->head_unpred.ori, rel->ori, sizeof(g_shm->head_unpred.ori));
        memcpy(g_shm->head_unpred.pos, rel->pos, sizeof(g_shm->head_unpred.pos));
        memcpy(g_shm->head_unpred.lin_vel, rel->lin_vel, sizeof(g_shm->head_unpred.lin_vel));
        memcpy(g_shm->head_unpred.ang_vel, rel->ang_vel, sizeof(g_shm->head_unpred.ang_vel));
        g_shm->head_unpred.has_vel = ((rel->relation_flags & 0x0Cu) == 0x0Cu) ? 1u : 0u;
        g_shm->head_unpred.valid = 1u;
        __atomic_store_n(&g_shm->head_unpred.seq, s + 2u, __ATOMIC_RELEASE);
        __atomic_store_n(&g_head_unpred_lock, 0, __ATOMIC_RELEASE);
    }

    while (__atomic_exchange_n(&g_ctrl_imu_lock, 1, __ATOMIC_ACQUIRE)) {}
    uint64_t idx = __atomic_load_n(&g_shm->ctrl_imu_written, __ATOMIC_RELAXED);
    struct pico4_swift_ctrl_imu *slot = &g_shm->ctrl_imu_ring[idx & (PICO4_SWIFT_IMU_RING - 1u)];
    slot->t_ns = t_ns;
    slot->hand = -1; /* synthetic 500 Hz unpredicted head_slam sample */
    slot->has_head = 1u;
    slot->head_q[0] = qx;
    slot->head_q[1] = qy;
    slot->head_q[2] = qz;
    slot->head_q[3] = qw;
    slot->head_t[0] =  (double)p_xr[1] - rx;
    slot->head_t[1] = -(double)p_xr[0] - ry;
    slot->head_t[2] =  (double)p_xr[2] - rz;
    /* Exact inverse of 0x60d6c..0x60d9c: R_z(-90) * xr_vel */
    slot->head_lin_vel[0] =  (double)rel->lin_vel[1];
    slot->head_lin_vel[1] = -(double)rel->lin_vel[0];
    slot->head_lin_vel[2] =  (double)rel->lin_vel[2];
    slot->head_ang_vel[0] =  (double)rel->ang_vel[1];
    slot->head_ang_vel[1] = -(double)rel->ang_vel[0];
    slot->head_ang_vel[2] =  (double)rel->ang_vel[2];
    slot->has_head_vel = ((rel->relation_flags & 0x04u) != 0u) ? 1u : 0u;
    __atomic_store_n(&g_shm->ctrl_imu_written, idx + 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&g_ctrl_imu_lock, 0, __ATOMIC_RELEASE);
}

static void hook_add_imu(void *this_ptr, int hand,
                         const struct ctrack_imu_sample *sample,
                         const struct ctrack_pose *head) {
    if (g_shm != NULL && sample != NULL) {
        while (__atomic_exchange_n(&g_ctrl_imu_lock, 1, __ATOMIC_ACQUIRE)) {}
        uint64_t idx = __atomic_load_n(&g_shm->ctrl_imu_written, __ATOMIC_RELAXED);
        struct pico4_swift_ctrl_imu *slot = &g_shm->ctrl_imu_ring[idx & (PICO4_SWIFT_IMU_RING - 1u)];
        slot->t_ns = sample->t_ns;
        slot->hand = hand;
        memcpy(slot->gyro, sample->gyro, sizeof(slot->gyro));
        memcpy(slot->accel, sample->accel, sizeof(slot->accel));
        slot->temperature = sample->temperature;
        slot->has_head_vel = 0u;
        if (head != NULL) {
            slot->has_head = 1u;
            memcpy(slot->head_q, head->q, sizeof(slot->head_q));
            memcpy(slot->head_t, head->t, sizeof(slot->head_t));
        } else {
            slot->has_head = 0u;
        }
        __atomic_store_n(&g_shm->ctrl_imu_written, idx + 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&g_ctrl_imu_lock, 0, __ATOMIC_RELEASE);
        __atomic_fetch_add(&g_shm->ctrl_imu_total, 1, __ATOMIC_RELAXED);
    }
    g_real_add_imu(this_ptr, hand, sample, head);
}

/* ---- Hook 4: pico4_slam_get_head_pose ---- */
static volatile int g_head_xr_lock = 0;
static int64_t g_last_unpred_head_ns = 0;

static bool hook_get_head_pose(void *slam, int64_t at_ns, struct monado_space_relation *out) {
    bool ok = g_real_get_head_pose(slam, at_ns, out);
    if (ok && g_shm != NULL && out != NULL) {
        int want_unpred = 0;
        int64_t now = mono_ns();
        if (!__atomic_exchange_n(&g_head_xr_lock, 1, __ATOMIC_ACQUIRE)) {
            uint64_t s = __atomic_load_n(&g_shm->head_xr.seq, __ATOMIC_RELAXED) & ~1ULL;
            __atomic_store_n(&g_shm->head_xr.seq, s + 1u, __ATOMIC_RELEASE);
            g_shm->head_xr.at_ns = at_ns;
            memcpy(g_shm->head_xr.ori, out->ori, sizeof(g_shm->head_xr.ori));
            memcpy(g_shm->head_xr.pos, out->pos, sizeof(g_shm->head_xr.pos));
            memcpy(g_shm->head_xr.lin_vel, out->lin_vel, sizeof(g_shm->head_xr.lin_vel));
            memcpy(g_shm->head_xr.ang_vel, out->ang_vel, sizeof(g_shm->head_xr.ang_vel));
            g_shm->head_xr.has_vel = ((out->relation_flags & 0x0Cu) == 0x0Cu) ? 1u : 0u;
            g_shm->head_xr.valid = 1u;
            __atomic_store_n(&g_shm->head_xr.seq, s + 2u, __ATOMIC_RELEASE);
            /* Every 2 ms (500 Hz), also feed unpredicted SLAM head pose + velocity to Swift 2.0 */
            if (at_ns > now - 1000000000LL && at_ns < now + 1000000000LL &&
                (now - g_last_unpred_head_ns) >= 2000000LL) {
                g_last_unpred_head_ns = now;
                want_unpred = 1;
            }
            __atomic_store_n(&g_head_xr_lock, 0, __ATOMIC_RELEASE);
        }
        if (want_unpred) {
            int64_t lead = at_ns - now;
            if (lead < 0) lead = -lead;
            if (lead < 2000000LL) {
                push_ctrl_imu_head_slam(at_ns, out);
            } else {
                struct monado_space_relation rel_now;
                memset(&rel_now, 0, sizeof(rel_now));
                if (g_real_get_head_pose(slam, now, &rel_now)) {
                    push_ctrl_imu_head_slam(now, &rel_now);
                }
            }
        }
    }
    return ok;
}

/* ---- Hook 5: ioctl (spidev0.0 only) ---- */
static int hook_ioctl(int fd, unsigned long req, ...) {
    va_list ap;
    va_start(ap, req);
    void *arg = va_arg(ap, void *);
    va_end(ap);

    if (g_shm == NULL || req != SPI_IOC_MESSAGE(1) || arg == NULL || !is_spidev_fd(fd)) {
        return g_real_ioctl(fd, req, arg);
    }

    struct spi_ioc_transfer *tr = (struct spi_ioc_transfer *)arg;
    if (tr->len != 40 || tr->tx_buf == 0 || tr->rx_buf == 0) {
        return g_real_ioctl(fd, req, arg);
    }

    const uint8_t *tx = (const uint8_t *)(uintptr_t)tr->tx_buf;
    uint8_t *rx = (uint8_t *)(uintptr_t)tr->rx_buf;

    /* Check if this is an idle zero-poll and a safe mailbox command is waiting.
     * NOTE: driver_monado's idle buffer is `static const` in .rodata, so NEVER
     * write into `tx`; swap tr->tx_buf to our local stack buffer instead! */
    uint8_t cmd_tx[40];
    __u64 orig_tx_buf = tr->tx_buf;
    bool injected = false;
    bool is_idle_poll = (tx[0] == 0x00 && tx[1] == 0x00 && tx[2] == 0x00);

    if (g_spi_inflight && mono_ns() > g_spi_inflight_deadline_ns) {
        g_shm->spi.status = -2; /* timeout */
        __atomic_store_n(&g_shm->spi.ack_seq, g_spi_inflight_seq, __ATOMIC_RELEASE);
        g_spi_inflight = 0;
    }

    if (is_idle_poll && !g_spi_inflight) {
        uint32_t rseq = __atomic_load_n(&g_shm->spi.req_seq, __ATOMIC_ACQUIRE);
        uint32_t aseq = __atomic_load_n(&g_shm->spi.ack_seq, __ATOMIC_RELAXED);
        if (rseq != aseq) {
            memcpy(cmd_tx, g_shm->spi.tx, 40);
            if (!spi_frame_allowlisted(cmd_tx)) {
                g_shm->spi.status = -1; /* rejected by safety allowlist */
                __atomic_store_n(&g_shm->spi.ack_seq, rseq, __ATOMIC_RELEASE);
            } else {
                tr->tx_buf = (__u64)(uintptr_t)cmd_tx;
                injected = true;
                g_spi_inflight = 1;
                g_spi_inflight_seq = rseq;
                g_spi_expect_target = g_shm->spi.expect_target;
                g_spi_expect_cmd    = g_shm->spi.expect_cmd;
                g_spi_expect_sub    = g_shm->spi.expect_sub;
                g_spi_expect_sub_mask = g_shm->spi.expect_sub_mask;
                g_spi_inflight_deadline_ns = mono_ns() + 1000000000LL; /* 1000 ms */
                __atomic_fetch_add(&g_shm->spi_cmds_injected, 1, __ATOMIC_RELAXED);
            }
        }
    }

    int ret = g_real_ioctl(fd, req, arg);

    if (injected) {
        tr->tx_buf = orig_tx_buf;
    }
    if (ret < 0) {
        return ret;
    }

    __atomic_fetch_add(&g_shm->spi_frames_seen, 1, __ATOMIC_RELAXED);

    /* Validate CRC on received station frame before parsing */
    if ((rx[0] == 0xA5 || rx[0] == 0xBB) && station_crc8(rx, 39) == rx[39]) {
        /* Record every unique non-duplicate A5/BB frame in spi_rx_ring */
        if (memcmp(rx, g_spi_last_rx, 40) != 0) {
            memcpy(g_spi_last_rx, rx, 40);
            uint64_t ridx = __atomic_load_n(&g_shm->spi_rx_written, __ATOMIC_RELAXED);
            struct pico4_swift_spi_rx *rslot = &g_shm->spi_rx_ring[ridx & (PICO4_SWIFT_SPI_RING - 1u)];
            rslot->rx_ns = mono_ns();
            memcpy(rslot->frame, rx, 40);
            __atomic_store_n(&g_shm->spi_rx_written, ridx + 1u, __ATOMIC_RELEASE);
        }

        /* Capture tracker connect / disconnect / unbond notifications (IDs 3, 4, 5) */
        if (rx[0] == 0xA5 && (rx[1] == 0x02 || rx[1] == 0x03 || rx[1] == 0x05)) {
            uint8_t dev = rx[2];
            if (dev >= 3 && dev <= 5) {
                struct pico4_swift_tracker_conn *tc = &g_shm->trackers[dev - 3];
                tc->last_event_ns = mono_ns();
                if (rx[1] == 0x02) {
                    memcpy(tc->connect_frame, rx, 40);
                    tc->connected = 1;
                } else {
                    tc->connected = 0;
                }
                __atomic_fetch_add(&tc->seq, 1, __ATOMIC_RELEASE);
            }
        }

        /* Capture reply for our in-flight mailbox command.
         * IMPORTANT: Do NOT zero out rx — driver_monado's read_one() automatically
         * sends the required 0xFA ACK for every BB frame and safely ignores unknown
         * station/tracker BB replies! */
        if (g_spi_inflight && rx[0] == 0xBB &&
            rx[1] == g_spi_expect_target && rx[2] == g_spi_expect_cmd) {
            bool sub_ok = true;
            if (g_spi_expect_sub_mask) {
                sub_ok = (rx[3] == g_spi_expect_sub || rx[3] == 0xFF || rx[3] == 0xEE);
            }
            if (sub_ok) {
                memcpy(g_shm->spi.rx, rx, 40);
                g_shm->spi.status = 0;
                __atomic_store_n(&g_shm->spi.ack_seq, g_spi_inflight_seq, __ATOMIC_RELEASE);
                g_spi_inflight = 0;
            }
        }
    }

    return ret;
}

/* ---- Dynamic GOT patching for driver_monado.so (zero hardcoded offsets) ---- */
struct got_patch_entry {
    const char *sym_name;
    void       *hook_fn;
    void      **orig_out;
    uint32_t    flag_bit;
    int         patched;
};

static struct got_patch_entry g_patches[] = {
    { "pico4_blemcu_parse", (void *)hook_blemcu_parse, (void **)&g_real_blemcu_parse, 1u, 0 },
    { "_ZN5pico46ctrack7Tracker13process_frameElRKNS0_4PoseERKSt5arrayINS0_9ImageViewELm4EE",
      (void *)hook_process_frame, (void **)&g_real_process_frame, 2u, 0 },
    { "_ZN5pico46ctrack7Tracker7add_imuENS0_4HandERKNS0_9ImuSampleEPKNS0_4PoseE",
      (void *)hook_add_imu, (void **)&g_real_add_imu, 4u, 0 },
    { "pico4_slam_get_head_pose", (void *)hook_get_head_pose, (void **)&g_real_get_head_pose, 8u, 0 },
    { "ioctl", (void *)hook_ioctl, (void **)&g_real_ioctl, 16u, 0 },
    { "pico4_cam_next", (void *)hook_cam_next, (void **)&g_real_cam_next, 32u, 0 },
    { "pico4_ctrack_push_frames", (void *)hook_ctrack_push_frames, (void **)&g_real_ctrack_push_frames, 64u, 0 },
};

static bool write_got_slot(void **slot, void *new_val) {
    long pgsz = sysconf(_SC_PAGESIZE);
    if (pgsz <= 0) pgsz = 4096;
    uintptr_t page = (uintptr_t)slot & ~((uintptr_t)pgsz - 1u);
    if (mprotect((void *)page, (size_t)pgsz, PROT_READ | PROT_WRITE) != 0) {
        return false;
    }
    *slot = new_val;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    return true;
}

struct phdr_patch_ctx {
    uintptr_t target_base;
    uint32_t  mask_out;
};

static inline uintptr_t dyn_ptr(uintptr_t base, Elf64_Addr p) {
    return ((uintptr_t)p < base) ? (base + (uintptr_t)p) : (uintptr_t)p;
}

static int patch_driver_phdr_cb(struct dl_phdr_info *info, size_t size, void *data) {
    (void)size;
    struct phdr_patch_ctx *ctx = (struct phdr_patch_ctx *)data;
    uintptr_t base = (uintptr_t)info->dlpi_addr;
    if (base != ctx->target_base) {
        return 0;
    }

    const Elf64_Dyn *dyn = NULL;
    for (int i = 0; i < info->dlpi_phnum; i++) {
        if (info->dlpi_phdr[i].p_type == PT_DYNAMIC) {
            dyn = (const Elf64_Dyn *)(base + info->dlpi_phdr[i].p_vaddr);
            break;
        }
    }
    if (!dyn) return 1;

    const Elf64_Sym  *symtab = NULL;
    const char       *strtab = NULL;
    const Elf64_Rela *rela   = NULL;
    size_t            relasz = 0;
    const Elf64_Rela *jmprel = NULL;
    size_t            jmpsz  = 0;

    for (const Elf64_Dyn *d = dyn; d->d_tag != DT_NULL; d++) {
        switch (d->d_tag) {
            case DT_SYMTAB:   symtab = (const Elf64_Sym *)dyn_ptr(base, d->d_un.d_ptr); break;
            case DT_STRTAB:   strtab = (const char *)dyn_ptr(base, d->d_un.d_ptr); break;
            case DT_RELA:     rela   = (const Elf64_Rela *)dyn_ptr(base, d->d_un.d_ptr); break;
            case DT_RELASZ:   relasz = (size_t)d->d_un.d_val; break;
            case DT_JMPREL:   jmprel = (const Elf64_Rela *)dyn_ptr(base, d->d_un.d_ptr); break;
            case DT_PLTRELSZ: jmpsz  = (size_t)d->d_un.d_val; break;
            default: break;
        }
    }
    if (!symtab || !strtab) return 1;

    const Elf64_Rela *tables[2] = { rela, jmprel };
    size_t counts[2] = { relasz / sizeof(Elf64_Rela), jmpsz / sizeof(Elf64_Rela) };

    for (int t = 0; t < 2; t++) {
        if (!tables[t]) continue;
        for (size_t i = 0; i < counts[t]; i++) {
            uint32_t rtype = ELF64_R_TYPE(tables[t][i].r_info);
            if (rtype != R_AARCH64_GLOB_DAT && rtype != R_AARCH64_JUMP_SLOT) continue;
            uint32_t sidx = ELF64_R_SYM(tables[t][i].r_info);
            const char *sname = strtab + symtab[sidx].st_name;

            for (size_t p = 0; p < sizeof(g_patches) / sizeof(g_patches[0]); p++) {
                if (strcmp(sname, g_patches[p].sym_name) == 0) {
                    void **slot = (void **)(base + tables[t][i].r_offset);
                    if (*g_patches[p].orig_out == NULL) {
                        *g_patches[p].orig_out = *slot;
                    }
                    if (*g_patches[p].orig_out != NULL && write_got_slot(slot, g_patches[p].hook_fn)) {
                        g_patches[p].patched++;
                        ctx->mask_out |= g_patches[p].flag_bit;
                    }
                }
            }
        }
    }
    return 1;
}

static void init_shm(void) {
    mode_t old_umask = umask(0);
    int fd = open(PICO4_SWIFT_SHM_PATH, O_RDWR | O_CREAT, 0666);
    umask(old_umask);
    if (fd < 0) {
        fprintf(stderr, "pico4-swift-tap: open %s failed: %s\n", PICO4_SWIFT_SHM_PATH, strerror(errno));
        return;
    }
    (void)fchmod(fd, 0666);
    if (ftruncate(fd, (off_t)sizeof(struct pico4_swift_shm)) != 0) {
        fprintf(stderr, "pico4-swift-tap: ftruncate failed: %s\n", strerror(errno));
        close(fd);
        return;
    }
    void *mem = mmap(NULL, sizeof(struct pico4_swift_shm), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (mem == MAP_FAILED) {
        fprintf(stderr, "pico4-swift-tap: mmap failed: %s\n", strerror(errno));
        return;
    }
    struct pico4_swift_shm *shm = (struct pico4_swift_shm *)mem;
    uint32_t prev_gen = (shm->magic == PICO4_SWIFT_SHM_MAGIC) ? shm->generation : 0;
    memset(shm, 0, sizeof(*shm));
    shm->version = PICO4_SWIFT_SHM_VER;
    shm->generation = prev_gen + 1u;
    shm->tap_pid = (int32_t)getpid();
    shm->tap_heartbeat_ns = mono_ns();
    __atomic_store_n(&shm->magic, PICO4_SWIFT_SHM_MAGIC, __ATOMIC_RELEASE);
    g_shm = shm;
}

static void init_tap(void) {
    init_shm();
    g_real_handle = dlopen(REAL_DRIVER_PATH, RTLD_NOW | RTLD_LOCAL);
    if (!g_real_handle) {
        fprintf(stderr, "pico4-swift-tap: dlopen(%s) failed: %s\n", REAL_DRIVER_PATH, dlerror());
        return;
    }
    g_real_factory = (fn_hmd_driver_factory)dlsym(g_real_handle, "HmdDriverFactory");
    if (!g_real_factory) {
        fprintf(stderr, "pico4-swift-tap: dlsym(HmdDriverFactory) failed: %s\n", dlerror());
        return;
    }
    Dl_info dli;
    struct phdr_patch_ctx ctx = { 0, 0 };
    if (dladdr((void *)g_real_factory, &dli) != 0 && dli.dli_fbase != NULL) {
        ctx.target_base = (uintptr_t)dli.dli_fbase;
        dl_iterate_phdr(patch_driver_phdr_cb, &ctx);
    }
    if (g_shm) {
        __atomic_store_n(&g_shm->hooks_installed, ctx.mask_out, __ATOMIC_RELEASE);
    }
    fprintf(stderr, "pico4-swift-tap: loaded %s (base=%p), hooks_mask=0x%x (gen=%u)\n",
            REAL_DRIVER_PATH, (void *)ctx.target_base, ctx.mask_out,
            g_shm ? g_shm->generation : 0u);
}

/* ---- IServerTrackedDeviceProvider_004 proxy (hooks Init/Cleanup for eye bridge) ---- */
typedef int                 (*fn_prov_init)(void *self, void *ctx);
typedef void                (*fn_prov_void)(void *self);
typedef const char *const * (*fn_prov_vers)(void *self);
typedef bool                (*fn_prov_bool)(void *self);

struct provider_proxy {
    void **vtable;
    void  *real;
};

static int prov_proxy_init(struct provider_proxy *p, void *ctx) {
    void **rvt = *(void ***)p->real;
    int rc = ((fn_prov_init)rvt[0])(p->real, ctx);
    if (rc == 0) {
        pico4e_eye_bridge_start(ctx);
    }
    return rc;
}

static void prov_proxy_cleanup(struct provider_proxy *p) {
    pico4e_eye_bridge_stop();
    void **rvt = *(void ***)p->real;
    ((fn_prov_void)rvt[1])(p->real);
}

static const char *const *prov_proxy_versions(struct provider_proxy *p) {
    void **rvt = *(void ***)p->real;
    return ((fn_prov_vers)rvt[2])(p->real);
}

static void prov_proxy_run_frame(struct provider_proxy *p) {
    void **rvt = *(void ***)p->real;
    ((fn_prov_void)rvt[3])(p->real);
}

static bool prov_proxy_block_standby(struct provider_proxy *p) {
    void **rvt = *(void ***)p->real;
    return ((fn_prov_bool)rvt[4])(p->real);
}

static void prov_proxy_enter_standby(struct provider_proxy *p) {
    void **rvt = *(void ***)p->real;
    ((fn_prov_void)rvt[5])(p->real);
}

static void prov_proxy_leave_standby(struct provider_proxy *p) {
    void **rvt = *(void ***)p->real;
    ((fn_prov_void)rvt[6])(p->real);
}

static void *g_provider_proxy_vtable[7] = {
    (void *)prov_proxy_init,
    (void *)prov_proxy_cleanup,
    (void *)prov_proxy_versions,
    (void *)prov_proxy_run_frame,
    (void *)prov_proxy_block_standby,
    (void *)prov_proxy_enter_standby,
    (void *)prov_proxy_leave_standby,
};

static struct provider_proxy g_provider_proxy = {
    .vtable = g_provider_proxy_vtable,
    .real   = NULL,
};

__attribute__((visibility("default")))
void *HmdDriverFactory(const char *interface_name, int *return_code) {
    pthread_once(&g_init_once, init_tap);
    if (!g_real_factory) {
        if (return_code) *return_code = 1; /* VRInitError_Init_InterfaceNotFound */
        return NULL;
    }
    void *iface = g_real_factory(interface_name, return_code);
    if (iface != NULL && interface_name != NULL &&
        strcmp(interface_name, "IServerTrackedDeviceProvider_004") == 0) {
        g_provider_proxy.real = iface;
        return &g_provider_proxy;
    }
    return iface;
}
