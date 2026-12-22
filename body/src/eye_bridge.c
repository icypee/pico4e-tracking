/* SPDX-License-Identifier: MIT */
/* Native SteamVR eye-tracking bridge for PICO 4 Enterprise. */
#define _GNU_SOURCE
#include "eye_bridge.h"
#include "../../face/src/pico4e_shm.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/futex.h>
#include <math.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

/* OpenVR C++ virtual call typedefs (AArch64 SysV ABI) */
typedef void *(*fn_ctx_get_iface)(void *this_ptr, const char *iface_ver, int *err);
typedef void  (*fn_svr_set_eye_data)(void *this_ptr, const struct vr_internal_eye_data *data);
typedef int   (*fn_input_create_eye)(void *this_ptr, uint64_t container, const char *name, uint64_t *out_handle);
typedef int   (*fn_input_update_eye)(void *this_ptr, uint64_t handle, const struct vr_driver_eye_tracking_data *data, double time_offset);
typedef uint64_t (*fn_props_dev_to_container)(void *this_ptr, uint32_t device_index);

#define SVR_INTERNAL_SET_EYE_SLOT  35 /* offset 0x118 = 280 in IVRServerInternal_XXX */
#define DRIVER_INPUT_CREATE_EYE    9  /* offset 0x48  = 72  in IVRDriverInput_004 */
#define DRIVER_INPUT_UPDATE_EYE    10 /* offset 0x50  = 80  in IVRDriverInput_004 */
#define VRPROPS_DEV_TO_CONTAINER   3  /* offset 0x18  = 24  in IVRProperties_001 */

static pthread_t g_eye_thread;
static int       g_eye_thread_running = 0;
static volatile int g_eye_stop = 0;

static void *g_svr_internal = NULL;
static void *g_driver_input = NULL;
static void *g_vr_props     = NULL;

static uint64_t raw_mono_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC_RAW, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static bool vec3_valid(const float v[3]) {
    if (!isfinite(v[0]) || !isfinite(v[1]) || !isfinite(v[2])) return false;
    float len2 = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    return len2 > 1e-4f && len2 < 1e4f;
}

static void normalize3(const float in[3], float out[3]) {
    float len = sqrtf(in[0] * in[0] + in[1] * in[1] + in[2] * in[2]);
    if (len > 1e-5f && isfinite(len)) {
        out[0] = in[0] / len;
        out[1] = in[1] / len;
        out[2] = in[2] / len;
    } else {
        out[0] = 0.0f;
        out[1] = 0.0f;
        out[2] = -1.0f;
    }
}

static void push_eye_sample(const steam_eye_record_t *rec,
                            uint64_t *driver_input_handle,
                            int *driver_input_tried,
                            int *logged_first) {
    float g0[3], g1[3], fix[3];
    memcpy(g0, rec->gaze_direction[0], sizeof(g0));
    memcpy(g1, rec->gaze_direction[1], sizeof(g1));
    memcpy(fix, rec->fixation_point, sizeof(fix));
    bool ok = (rec->producer_state != 0u) && vec3_valid(fix);

    struct vr_internal_eye_data idata;
    memset(&idata, 0, sizeof(idata));
    idata.timestamp_raw_ns = raw_mono_ns();
    idata.left_origin[0]   = -0.032f;
    idata.right_origin[0]  =  0.032f;

    if (ok) {
        normalize3(g0, idata.left_dir);
        normalize3(g1, idata.right_dir);
        idata.gaze_point[0] = fix[0];
        idata.gaze_point[1] = fix[1];
        idata.gaze_point[2] = fix[2];
        /* Ensure forward (-Z) gaze depth is reasonable for foveated projection */
        if (idata.gaze_point[2] > -0.1f) {
            idata.gaze_point[0] = 0.5f * (idata.left_dir[0] + idata.right_dir[0]) * 2.0f;
            idata.gaze_point[1] = 0.5f * (idata.left_dir[1] + idata.right_dir[1]) * 2.0f;
            idata.gaze_point[2] = -2.0f;
        }
        idata.valid = 1u;
    } else {
        idata.left_dir[2]   = -1.0f;
        idata.right_dir[2]  = -1.0f;
        idata.gaze_point[2] = -2.0f;
        idata.valid         = 0u;
    }

    if (g_svr_internal != NULL) {
        void **vt = *(void ***)g_svr_internal;
        fn_svr_set_eye_data set_fn = (fn_svr_set_eye_data)vt[SVR_INTERNAL_SET_EYE_SLOT];
        set_fn(g_svr_internal, &idata);
    }

    /* Optional OpenVR IVRDriverInput_004 component for OpenXR / IVRInput_011 apps */
    if (g_driver_input != NULL && g_vr_props != NULL && *driver_input_handle == 0 && !*driver_input_tried) {
        *driver_input_tried = 1;
        void **pvt = *(void ***)g_vr_props;
        fn_props_dev_to_container dev_to_c = (fn_props_dev_to_container)pvt[VRPROPS_DEV_TO_CONTAINER];
        uint64_t hmd_container = dev_to_c(g_vr_props, 0u);
        if (hmd_container != 0) {
            void **ivt = *(void ***)g_driver_input;
            fn_input_create_eye create_fn = (fn_input_create_eye)ivt[DRIVER_INPUT_CREATE_EYE];
            uint64_t h = 0;
            int rc = create_fn(g_driver_input, hmd_container, "/eyetracking", &h);
            if (rc == 0 && h != 0) {
                *driver_input_handle = h;
                fprintf(stderr, "pico4e-eye-bridge: created IVRDriverInput_004 /eyetracking handle=0x%llx\n",
                        (unsigned long long)h);
            } else {
                fprintf(stderr, "pico4e-eye-bridge: CreateEyeTrackingComponent(/eyetracking) rc=%d (vrlink foveation unaffected)\n", rc);
            }
        }
    }

    if (g_driver_input != NULL && *driver_input_handle != 0) {
        struct vr_driver_eye_tracking_data ed;
        memset(&ed, 0, sizeof(ed));
        ed.active  = ok ? 1u : 0u;
        ed.valid   = ok ? 1u : 0u;
        ed.tracked = ok ? 1u : 0u;
        ed.gaze_target[0] = idata.gaze_point[0];
        ed.gaze_target[1] = idata.gaze_point[1];
        ed.gaze_target[2] = idata.gaze_point[2];
        void **ivt = *(void ***)g_driver_input;
        fn_input_update_eye upd_fn = (fn_input_update_eye)ivt[DRIVER_INPUT_UPDATE_EYE];
        (void)upd_fn(g_driver_input, *driver_input_handle, &ed, 0.0);
    }

    if (ok && !*logged_first) {
        *logged_first = 1;
        fprintf(stderr, "pico4e-eye-bridge: streaming live gaze to vrserver (fixation=%.3f, %.3f, %.3f)\n",
                idata.gaze_point[0], idata.gaze_point[1], idata.gaze_point[2]);
    }
}

static void *eye_bridge_main(void *arg) {
    (void)arg;
    void *map = MAP_FAILED;
    uint32_t last_seq = 0;
    uint64_t driver_input_handle = 0;
    int driver_input_tried = 0;
    int logged_first = 0;
    bool was_active = false;

    while (!g_eye_stop) {
        if (map == MAP_FAILED) {
            int fd = open(STEAM_EYE_MMAP_PATH, O_RDONLY | O_CLOEXEC);
            if (fd < 0) {
                usleep(500000);
                continue;
            }
            struct stat st;
            if (fstat(fd, &st) != 0 || st.st_size < STEAM_EYE_MMAP_SIZE) {
                close(fd);
                usleep(500000);
                continue;
            }
            map = mmap(NULL, STEAM_EYE_MMAP_SIZE, PROT_READ, MAP_SHARED, fd, 0);
            close(fd);
            if (map == MAP_FAILED) {
                usleep(500000);
                continue;
            }
            const steam_eye_header_t *hdr = (const steam_eye_header_t *)map;
            last_seq = __atomic_load_n(&hdr->sequence, __ATOMIC_ACQUIRE);
            fprintf(stderr, "pico4e-eye-bridge: attached to %s (abi_v=%u, seq=%u)\n",
                    STEAM_EYE_MMAP_PATH, hdr->version, last_seq);
        }

        const steam_eye_header_t *hdr = (const steam_eye_header_t *)map;
        uint32_t seq = __atomic_load_n(&hdr->sequence, __ATOMIC_ACQUIRE);
        if (seq == last_seq) {
            struct timespec ts = { .tv_sec = 0, .tv_nsec = 100000000L }; /* 100 ms */
            (void)syscall(SYS_futex, (uint32_t *)&hdr->sequence, FUTEX_WAIT, seq, &ts, NULL, 0);
            continue;
        }

        /* Lock-free consistent snapshot of the eye record */
        steam_eye_record_t rec;
        for (int tries = 0; tries < 3; tries++) {
            uint32_t s1 = __atomic_load_n(&hdr->sequence, __ATOMIC_ACQUIRE);
            memcpy(&rec, (const uint8_t *)map + STEAM_EYE_RECORD_OFFSET, sizeof(rec));
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            uint32_t s2 = __atomic_load_n(&hdr->sequence, __ATOMIC_ACQUIRE);
            if (s1 == s2) {
                seq = s2;
                break;
            }
        }
        last_seq = seq;

        bool active = (rec.producer_state != 0u);
        if (active || was_active) {
            push_eye_sample(&rec, &driver_input_handle, &driver_input_tried, &logged_first);
            was_active = active;
        }
    }

    if (map != MAP_FAILED) {
        munmap(map, STEAM_EYE_MMAP_SIZE);
    }
    return NULL;
}

void pico4e_eye_bridge_start(void *vr_driver_context) {
    if (g_eye_thread_running || vr_driver_context == NULL) return;

    void **cvt = *(void ***)vr_driver_context;
    fn_ctx_get_iface get_iface = (fn_ctx_get_iface)cvt[0];

    int err = 0;
    g_svr_internal = get_iface(vr_driver_context, "IVRServerInternal_XXX", &err);
    int err2 = 0;
    g_driver_input = get_iface(vr_driver_context, "IVRDriverInput_004", &err2);
    int err3 = 0;
    g_vr_props = get_iface(vr_driver_context, "IVRProperties_001", &err3);

    fprintf(stderr, "pico4e-eye-bridge: init svr_internal=%p(err=%d) driver_input=%p(err=%d) props=%p(err=%d)\n",
            g_svr_internal, err, g_driver_input, err2, g_vr_props, err3);

    if (g_svr_internal == NULL && g_driver_input == NULL) {
        fprintf(stderr, "pico4e-eye-bridge: no usable SteamVR eye-tracking interface, skipping\n");
        return;
    }

    g_eye_stop = 0;
    if (pthread_create(&g_eye_thread, NULL, eye_bridge_main, NULL) == 0) {
        pthread_setname_np(g_eye_thread, "pico4e-eyebrdg");
        g_eye_thread_running = 1;
    }
}

void pico4e_eye_bridge_stop(void) {
    if (!g_eye_thread_running) return;
    g_eye_stop = 1;
    pthread_join(g_eye_thread, NULL);
    g_eye_thread_running = 0;
    g_svr_internal = NULL;
    g_driver_input = NULL;
    g_vr_props = NULL;
}
