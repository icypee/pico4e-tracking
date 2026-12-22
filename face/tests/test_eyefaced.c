/* SPDX-License-Identifier: MIT */
#include "osc.h"
#include "pico4e_shm.h"
#include "tuning.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

static void test_steam_mmap_abi(void)
{
    assert(STEAM_EYE_ABI_VERSION == 5);
    assert(STEAM_EYE_MMAP_SIZE == 0x4f21f);
    assert(STEAM_EYE_RECORD_OFFSET == 0x157);
    assert(sizeof(steam_eye_record_t) == 0xebc);
    assert(offsetof(steam_eye_header_t, metadata_mutex) == 0x08);
    assert(offsetof(steam_eye_header_t, sequence) == 0x38);
    assert(offsetof(steam_eye_header_t, metadata_requested) == 0x3c);
    assert(offsetof(steam_eye_record_t, sample_time) == 0x05);
    assert(offsetof(steam_eye_record_t, gaze_direction) == 0x0d);
    assert(offsetof(steam_eye_record_t, fixation_point) == 0x3d);
    assert(offsetof(steam_eye_record_t, openness) == 0x79);
}

static void test_gaze_angles(void)
{
    float x = 0, y = 0;
    float fwd[3] = { 0.0f, 0.0f, -1.0f };
    pico4e_gaze_vec_to_angles(fwd, false, false, &x, &y);
    assert(fabsf(x) < 1e-4f && fabsf(y) < 1e-4f);

    float right45[3] = { 0.70710678f, 0.0f, -0.70710678f };
    pico4e_gaze_vec_to_angles(right45, false, false, &x, &y);
    assert(fabsf(x - 1.0f) < 1e-3f && fabsf(y) < 1e-4f);

    float up45[3] = { 0.0f, 0.70710678f, -0.70710678f };
    pico4e_gaze_vec_to_angles(up45, false, false, &x, &y);
    assert(fabsf(x) < 1e-4f && fabsf(y - 1.0f) < 1e-3f);
}

static void test_vrc_face_blob(void)
{
    pico4e_eye_sample_t eye;
    pico4e_face_sample_t face;
    memset(&eye, 0, sizeof(eye));
    memset(&face, 0, sizeof(face));

    eye.left.gaze_dir_valid = 1;
    eye.left.gaze_dir[0] = -0.5f;
    eye.left.gaze_dir[1] = 0.0f;
    eye.left.gaze_dir[2] = -0.8660254f;
    eye.left.openness_valid = 1;
    eye.left.openness = 0.0f;

    eye.right.gaze_dir_valid = 1;
    eye.right.gaze_dir[0] = 0.0f;
    eye.right.gaze_dir[1] = 0.0f;
    eye.right.gaze_dir[2] = -1.0f;
    eye.right.openness_valid = 1;
    eye.right.openness = 1.0f;

    face.eyes_valid = 1.0f;
    face.mouth_valid = 1.0f;
    face.blendshapes[PICO_BS_JAW_OPEN] = 1.0f;
    face.blendshapes[PICO_BS_TONGUE_OUT] = 0.5f;
    face.blendshapes[PICO_BS_EYE_WIDE_R] = 1.0f;
    face.blendshapes[PICO_BS_MOUTH_SMILE_L] = 0.8f;

    pico4e_tracking_state_t st;
    pico4e_build_tracking_state(&eye, &face, false, false, &st);
    assert(st.eye_active && st.face_active);
    assert(fabsf(st.lid_v2_l - 0.0f) < 1e-3f);
    assert(fabsf(st.lid_v2_r - 1.0f) < 1e-3f);

    uint8_t blob[VRC_FACE_V1_LEN];
    pico4e_build_vrc_face_blob(&st, blob);
    assert(blob[4] > 160 && blob[5] == 0);
    assert(blob[8] == 0 && blob[9] == 255);
    assert(blob[14 + 2] == 255);
    assert(blob[14 + 22] == 255);
    assert(blob[14 + 57] >= 203 && blob[14 + 57] <= 205);
    assert(blob[14 + 72] == 128);
}

static void test_pico_refinements_and_tuning(void)
{
    pico4e_tuning_t t;
    pico4e_tuning_defaults(&t);
    t.jaw_open_gain = 1.0f;
    t.mouth_expr_gain = 1.0f;
    t.funnel_pucker_gain = 1.0f;
    t.mouth_deadzone = 0.0f;

    pico4e_face_sample_t face;
    memset(&face, 0, sizeof(face));
    face.mouth_valid = 1.0f;
    /* Pucker > 0.3 && Press < 0.2 -> LipFunnel borrows Pucker */
    face.blendshapes[PICO_BS_MOUTH_PUCKER] = 0.6f;
    face.blendshapes[PICO_BS_MOUTH_FUNNEL] = 0.05f;
    face.blendshapes[PICO_BS_MOUTH_PRESS_L] = 0.05f;
    face.blendshapes[PICO_BS_MOUTH_PRESS_R] = 0.5f;
    /* Directional cheek puff */
    face.blendshapes[PICO_BS_CHEEK_PUFF] = 0.4f;
    face.blendshapes[PICO_BS_MOUTH_LEFT] = 0.3f;
    face.blendshapes[PICO_BS_MOUTH_RIGHT] = 0.0f;
    /* Frown suppressed on JawOpen > 0.1 */
    face.blendshapes[PICO_BS_JAW_OPEN] = 0.5f;
    face.blendshapes[PICO_BS_MOUTH_FROWN_L] = 0.4f;

    pico4e_tracking_state_t st;
    pico4e_build_tracking_state_tuned(NULL, &face, &t, &st);
    assert(fabsf(st.lip_funnel_l - 0.6f) < 1e-3f);
    assert(fabsf(st.lip_funnel_r - 0.05f) < 1e-3f);
    assert(st.cheek_puff_r > st.cheek_puff_l + 0.2f);
    assert(fabsf(st.frown_l - 0.2f) < 1e-3f);

    /* Verify raw tongue slot 52 bypasses PICO's 0.60 hard cliff cleanly */
    t.tongue_threshold = 0.18f;
    t.tongue_gain = 1.5f;
    face.blendshapes[PICO_BS_TONGUE_OUT] = 0.0f;
    face.blendshapes[PICO_BS_RAW_TONGUE_OUT] = 0.10f; /* below threshold -> 0 */
    pico4e_build_tracking_state_tuned(NULL, &face, &t, &st);
    assert(st.bs[PICO_BS_TONGUE_OUT] == 0.0f);
    face.blendshapes[PICO_BS_RAW_TONGUE_OUT] = 0.42f; /* below PICO 0.60 cliff, above 0.18 threshold */
    pico4e_build_tracking_state_tuned(NULL, &face, &t, &st);
    assert(st.bs[PICO_BS_TONGUE_OUT] > 0.70f && st.bs[PICO_BS_TONGUE_OUT] <= 1.0f);

    /* Neutral calibration + JSON save/load round-trip */
    float rest[PICO_BS_COUNT] = { 0 };
    rest[PICO_BS_NOSE_SNEER_L] = 0.5f;
    rest[PICO_BS_MOUTH_SMILE_L] = 0.3f;
    pico4e_tuning_calibrate_neutral(&t, rest);
    assert(t.has_neutral_cal);
    assert(fabsf(t.neutral_offset[PICO_BS_NOSE_SNEER_L] - 0.5f) < 1e-3f);

    const char *tmp = "/tmp/pico4e_tuning_test.json";
    assert(pico4e_tuning_save(&t, tmp));
    pico4e_tuning_t t2;
    assert(pico4e_tuning_load(&t2, tmp));
    unlink(tmp);
    assert(t2.has_neutral_cal);
    assert(fabsf(t2.tongue_threshold - 0.18f) < 1e-3f);
    assert(fabsf(t2.tongue_gain - 1.5f) < 1e-3f);
    assert(fabsf(t2.neutral_offset[PICO_BS_NOSE_SNEER_L] - 0.5f) < 1e-2f);
    assert(fabsf(t2.neutral_offset[PICO_BS_MOUTH_SMILE_L] - 0.3f) < 1e-2f);

    /* Verify smoothing converges */
    pico4e_tracking_state_t cur, tgt;
    memset(&cur, 0, sizeof(cur));
    memset(&tgt, 0, sizeof(tgt));
    tgt.bs[PICO_BS_JAW_OPEN] = 1.0f;
    pico4e_smooth_tracking_state(&cur, &tgt, 0.1f, 0.25f, false);
    assert(cur.bs[PICO_BS_JAW_OPEN] > 0.4f && cur.bs[PICO_BS_JAW_OPEN] < 0.8f);
}

static void test_osc_bundle(void)
{
    osc_bundle_t b;
    osc_bundle_init(&b);
    assert(b.len == 16 && memcmp(b.buf, "#bundle\0", 8) == 0);
    assert(osc_bundle_add_float(&b, "/avatar/parameters/FT/v2/JawOpen", 0.5f));
    assert(osc_bundle_add_bool(&b, "/avatar/parameters/EyeTrackingActive", true));
    uint8_t blob[VRC_FACE_V1_LEN];
    memset(blob, 0x42, sizeof(blob));
    assert(osc_bundle_add_blob(&b, "/tracking/face/v1", blob, sizeof(blob)));
    assert(b.msg_count == 3);
    assert((b.len % 4) == 0);
}

int main(void)
{
    test_steam_mmap_abi();
    test_gaze_angles();
    test_vrc_face_blob();
    test_pico_refinements_and_tuning();
    test_osc_bundle();
    printf("ALL PICO4E-EYEFACED UNIT TESTS PASSED!\n");
    return 0;
}
