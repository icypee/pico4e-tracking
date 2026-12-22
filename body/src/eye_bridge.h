/* SPDX-License-Identifier: MIT */
/* Native SteamVR eye-tracking bridge for PICO 4 Enterprise.
 *
 * Reads live 60 FPS eye gaze from Valve's /dev/shm/eye-server.mmap (published
 * by pico4e-eyefaced) and feeds it into vrserver's:
 *   1. IVRServerInternal_XXX::SetEyeTrackingData (vtable slot 35, 72-byte
 *      ring buffer in SharedState+0x7307c) -> consumed by vrlink for
 *      eye-tracked foveated streaming AND vrcompositor gaze-aware reprojection.
 *   2. IVRDriverInput_004::CreateEyeTrackingComponent / UpdateEyeTrackingComponent
 *      (vtable slots 9 & 10, 28-byte EyeTrackingData_t) -> consumed by
 *      IVRInput_011::GetEyeTrackingDataAtTime & OpenXR XR_EXT_eye_gaze_interaction.
 */
#ifndef PICO4E_EYE_BRIDGE_H
#define PICO4E_EYE_BRIDGE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Exact 72-byte struct consumed by vrserver IVRServerInternal_XXX slot 35
 * (0xd41b8) and read by vrlink via IVRClientInternal_XXX slot 42 (0x1b1ba8). */
struct vr_internal_eye_data {
    uint64_t timestamp_raw_ns; /* +0: CLOCK_MONOTONIC_RAW nanoseconds */
    float    left_origin[3];   /* +8: left eye origin in HMD space (meters) */
    float    left_dir[3];      /* +20: left eye unit gaze dir (-Z forward) */
    float    right_origin[3];  /* +32: right eye origin in HMD space (meters) */
    float    right_dir[3];     /* +44: right eye unit gaze dir (-Z forward) */
    float    gaze_point[3];    /* +56: combined gaze point in HMD space (m) */
    uint8_t  valid;            /* +68: 1 when gaze is valid */
    uint8_t  pad[3];           /* +69..+71 */
};

_Static_assert(sizeof(struct vr_internal_eye_data) == 72, "vr_internal_eye_data must be 72 bytes");
_Static_assert(offsetof(struct vr_internal_eye_data, gaze_point) == 56, "gaze_point must be at +56");
_Static_assert(offsetof(struct vr_internal_eye_data, valid) == 68, "valid must be at +68");

/* Exact 28-byte struct consumed by vrserver IVRDriverInput_004::UpdateEyeTrackingComponent
 * (slot 10, 0x998a8) and vrclient.so IVRInput_011::GetEyeTrackingDataAtTime (0x1d6f48). */
struct vr_driver_eye_tracking_data {
    uint8_t active;         /* +0 */
    uint8_t valid;          /* +1: XR_*_VALID_BIT */
    uint8_t tracked;        /* +2: XR_*_TRACKED_BIT */
    uint8_t pad;            /* +3 */
    float   gaze_origin[3]; /* +4..+15: HMD space origin (meters) */
    float   gaze_target[3]; /* +16..+27: HMD space target point (meters) */
};

_Static_assert(sizeof(struct vr_driver_eye_tracking_data) == 28, "vr_driver_eye_tracking_data must be 28 bytes");
_Static_assert(offsetof(struct vr_driver_eye_tracking_data, gaze_origin) == 4, "gaze_origin must be at +4");
_Static_assert(offsetof(struct vr_driver_eye_tracking_data, gaze_target) == 16, "gaze_target must be at +16");

/* Start the background eye-tracking bridge using vrserver's IVRDriverContext*. */
void pico4e_eye_bridge_start(void *vr_driver_context);

/* Stop the background eye-tracking bridge cleanly (called from Provider::Cleanup). */
void pico4e_eye_bridge_stop(void);

#ifdef __cplusplus
}
#endif

#endif /* PICO4E_EYE_BRIDGE_H */
