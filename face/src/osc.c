/* SPDX-License-Identifier: MIT */
#include "osc.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static inline float clampf(float v, float lo, float hi)
{
    if (!isfinite(v)) return lo;
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline float lerpf(float a, float b, float t)
{
    return a + (b - a) * t;
}

static inline uint8_t norm_byte(float v)
{
    float c = clampf(v, 0.0f, 1.0f);
    return (uint8_t)lroundf(c * 255.0f);
}

static inline void put_be32(uint8_t *dst, uint32_t v)
{
    dst[0] = (uint8_t)(v >> 24);
    dst[1] = (uint8_t)(v >> 16);
    dst[2] = (uint8_t)(v >> 8);
    dst[3] = (uint8_t)(v);
}

static inline void put_be_f32(uint8_t *dst, float f)
{
    uint32_t u;
    memcpy(&u, &f, 4);
    put_be32(dst, u);
}

static inline size_t pad4(size_t n)
{
    return (n + 3U) & ~3U;
}

void osc_bundle_init(osc_bundle_t *b)
{
    static const uint8_t hdr[16] = {
        '#', 'b', 'u', 'n', 'd', 'l', 'e', 0,
        0, 0, 0, 0, 0, 0, 0, 1 /* immediate timetag */
    };
    memcpy(b->buf, hdr, 16);
    b->len = 16;
    b->msg_count = 0;
}

static bool bundle_append_msg(osc_bundle_t *b, const uint8_t *msg, size_t msg_len)
{
    if (b->len + 4 + msg_len > sizeof(b->buf))
        return false;
    put_be32(b->buf + b->len, (uint32_t)msg_len);
    memcpy(b->buf + b->len + 4, msg, msg_len);
    b->len += 4 + msg_len;
    b->msg_count++;
    return true;
}

bool osc_bundle_add_float(osc_bundle_t *b, const char *addr, float v)
{
    return osc_bundle_add_floats(b, addr, &v, 1);
}

bool osc_bundle_add_bool(osc_bundle_t *b, const char *addr, bool v)
{
    uint8_t msg[256];
    size_t alen = strlen(addr) + 1;
    size_t apad = pad4(alen);
    if (apad + 4 > sizeof(msg)) return false;
    memset(msg, 0, apad + 4);
    memcpy(msg, addr, alen);
    msg[apad] = ',';
    msg[apad + 1] = v ? 'T' : 'F';
    return bundle_append_msg(b, msg, apad + 4);
}

bool osc_bundle_add_floats(osc_bundle_t *b, const char *addr, const float *vals, int count)
{
    uint8_t msg[256];
    if (count <= 0 || count > 16) return false;
    size_t alen = strlen(addr) + 1;
    size_t apad = pad4(alen);
    size_t tlen = (size_t)count + 2; /* ',' + count*'f' + '\0' */
    size_t tpad = pad4(tlen);
    size_t total = apad + tpad + (size_t)count * 4;
    if (total > sizeof(msg)) return false;
    memset(msg, 0, total);
    memcpy(msg, addr, alen);
    msg[apad] = ',';
    for (int i = 0; i < count; i++)
        msg[apad + 1 + i] = 'f';
    for (int i = 0; i < count; i++)
        put_be_f32(msg + apad + tpad + (size_t)i * 4, vals[i]);
    return bundle_append_msg(b, msg, total);
}

bool osc_bundle_add_blob(osc_bundle_t *b, const char *addr, const uint8_t *data, size_t len)
{
    uint8_t msg[512];
    size_t alen = strlen(addr) + 1;
    size_t apad = pad4(alen);
    size_t bpad = pad4(len);
    size_t total = apad + 4 + 4 + bpad;
    if (total > sizeof(msg)) return false;
    memset(msg, 0, total);
    memcpy(msg, addr, alen);
    msg[apad] = ',';
    msg[apad + 1] = 'b';
    put_be32(msg + apad + 4, (uint32_t)len);
    memcpy(msg + apad + 8, data, len);
    return bundle_append_msg(b, msg, total);
}

void pico4e_gaze_vec_to_angles(const float dir[3], bool inv_x, bool inv_y, float *out_x, float *out_y)
{
    /* Head-relative -Z forward: +/-45 deg maps to +/-1.0 (matches Steam Link & VRCFT) */
    float x = dir[0];
    float y = dir[1];
    float z = dir[2];
    float fwd = -z;
    if (fwd < 1e-4f) fwd = 1e-4f;
    const float scale = (float)(4.0 / M_PI);
    float ax = clampf(atan2f(x, fwd) * scale, -1.0f, 1.0f);
    float ay = clampf(atan2f(y, fwd) * scale, -1.0f, 1.0f);
    if (inv_x) ax = -ax;
    if (inv_y) ay = -ay;
    *out_x = ax;
    *out_y = ay;
}

static float apply_gain_dz(float v, float dz, float gain)
{
    if (v <= dz) return 0.0f;
    float denom = 1.0f - dz;
    if (denom < 0.1f) denom = 0.1f;
    return clampf(((v - dz) / denom) * gain, 0.0f, 1.0f);
}

static bool is_eye_or_brow_bs(int i)
{
    switch (i) {
    case PICO_BS_EYE_LOOK_DOWN_L:
    case PICO_BS_EYE_LOOK_IN_L:
    case PICO_BS_EYE_LOOK_UP_L:
    case PICO_BS_EYE_LOOK_OUT_L:
    case PICO_BS_EYE_LOOK_DOWN_R:
    case PICO_BS_EYE_LOOK_IN_R:
    case PICO_BS_EYE_LOOK_UP_R:
    case PICO_BS_EYE_LOOK_OUT_R:
    case PICO_BS_EYE_BLINK_L:
    case PICO_BS_EYE_BLINK_R:
    case PICO_BS_EYE_SQUINT_L:
    case PICO_BS_EYE_SQUINT_R:
    case PICO_BS_EYE_WIDE_L:
    case PICO_BS_EYE_WIDE_R:
    case PICO_BS_BROW_INNER_UP:
    case PICO_BS_BROW_DOWN_L:
    case PICO_BS_BROW_DOWN_R:
    case PICO_BS_BROW_OUTER_UP_L:
    case PICO_BS_BROW_OUTER_UP_R:
        return true;
    default:
        return false;
    }
}

void pico4e_build_tracking_state_tuned(const pico4e_eye_sample_t *eye,
                                       const pico4e_face_sample_t *face,
                                       const pico4e_tuning_t *tuning,
                                       pico4e_tracking_state_t *out)
{
    pico4e_tuning_t def_t;
    if (!tuning) {
        pico4e_tuning_defaults(&def_t);
        /* Keep unity gains & raw mapping when called with NULL (unit test / raw mode) */
        def_t.jaw_open_gain      = 1.0f;
        def_t.mouth_expr_gain    = 1.0f;
        def_t.mouth_close_gain   = 1.0f;
        def_t.funnel_pucker_gain = 1.0f;
        def_t.tongue_threshold   = 0.18f;
        def_t.tongue_gain        = 1.0f;
        def_t.mouth_deadzone     = 0.0f;
        def_t.eye_wide_gain      = 1.0f;
        def_t.brow_gain          = 1.0f;
        def_t.pico_refinements   = false;
        tuning = &def_t;
    }

    memset(out, 0, sizeof(*out));
    out->open_l = 1.0f;
    out->open_r = 1.0f;
    out->lid_v2_l = 0.75f;
    out->lid_v2_r = 0.75f;
    out->pupil_dilation = 0.5f;

    if (face && (face->eyes_valid > 0.5f || face->mouth_valid > 0.5f)) {
        bool ev = (face->eyes_valid > 0.5f);
        bool mv = (face->mouth_valid > 0.5f);
        out->face_active = mv;
        for (int i = 0; i < PICO_BS_COUNT; i++) {
            bool use = is_eye_or_brow_bs(i) ? ev : mv;
            if (!use) continue;
            float v = clampf(face->blendshapes[i], 0.0f, 1.0f);
            if (tuning->has_neutral_cal && tuning->neutral_offset[i] > 0.0f) {
                float off = tuning->neutral_offset[i];
                float denom = 1.0f - off;
                if (denom < 0.35f) denom = 0.35f;
                v = clampf((v - off) / denom, 0.0f, 1.0f);
            }
            out->bs[i] = v;
        }
    }

    /* Apply VRCFTPicoModule mouth refinements & expressive per-group gains */
    float *b = out->bs;
    float dz = tuning->mouth_deadzone;
    float mg = tuning->mouth_expr_gain;

    float raw_jaw_open   = b[PICO_BS_JAW_OPEN];
    float raw_mouth_cl   = b[PICO_BS_MOUTH_CLOSE];
    float raw_roll_lo    = b[PICO_BS_MOUTH_ROLL_LOWER];
    float raw_smile_l    = b[PICO_BS_MOUTH_SMILE_L];
    float raw_smile_r    = b[PICO_BS_MOUTH_SMILE_R];
    float raw_frown_l    = b[PICO_BS_MOUTH_FROWN_L];
    float raw_frown_r    = b[PICO_BS_MOUTH_FROWN_R];
    float raw_pucker     = b[PICO_BS_MOUTH_PUCKER];
    float raw_funnel     = b[PICO_BS_MOUTH_FUNNEL];
    float raw_press_l    = b[PICO_BS_MOUTH_PRESS_L];
    float raw_press_r    = b[PICO_BS_MOUTH_PRESS_R];
    float raw_cheek_puff = b[PICO_BS_CHEEK_PUFF];
    float raw_mouth_l    = b[PICO_BS_MOUTH_LEFT];
    float raw_mouth_r    = b[PICO_BS_MOUTH_RIGHT];

    /* Scale base blendshapes */
    b[PICO_BS_JAW_OPEN]          = apply_gain_dz(raw_jaw_open, dz, tuning->jaw_open_gain);
    b[PICO_BS_MOUTH_CLOSE]       = apply_gain_dz(raw_mouth_cl, dz, tuning->mouth_close_gain);
    b[PICO_BS_JAW_LEFT]          = apply_gain_dz(b[PICO_BS_JAW_LEFT], dz, mg);
    b[PICO_BS_JAW_RIGHT]         = apply_gain_dz(b[PICO_BS_JAW_RIGHT], dz, mg);
    b[PICO_BS_JAW_FORWARD]       = apply_gain_dz(b[PICO_BS_JAW_FORWARD], dz, mg);
    b[PICO_BS_MOUTH_LEFT]        = apply_gain_dz(raw_mouth_l, dz, mg);
    b[PICO_BS_MOUTH_RIGHT]       = apply_gain_dz(raw_mouth_r, dz, mg);
    b[PICO_BS_MOUTH_UPPER_UP_L]  = apply_gain_dz(b[PICO_BS_MOUTH_UPPER_UP_L], dz, mg);
    b[PICO_BS_MOUTH_UPPER_UP_R]  = apply_gain_dz(b[PICO_BS_MOUTH_UPPER_UP_R], dz, mg);
    b[PICO_BS_MOUTH_LOWER_DOWN_L]= apply_gain_dz(b[PICO_BS_MOUTH_LOWER_DOWN_L], dz, mg);
    b[PICO_BS_MOUTH_LOWER_DOWN_R]= apply_gain_dz(b[PICO_BS_MOUTH_LOWER_DOWN_R], dz, mg);
    b[PICO_BS_MOUTH_SHRUG_UPPER] = apply_gain_dz(b[PICO_BS_MOUTH_SHRUG_UPPER], dz, mg);
    b[PICO_BS_MOUTH_SHRUG_LOWER] = apply_gain_dz(b[PICO_BS_MOUTH_SHRUG_LOWER], dz, mg);
    b[PICO_BS_MOUTH_PRESS_L]     = apply_gain_dz(raw_press_l, dz, mg);
    b[PICO_BS_MOUTH_PRESS_R]     = apply_gain_dz(raw_press_r, dz, mg);
    b[PICO_BS_MOUTH_STRETCH_L]   = apply_gain_dz(b[PICO_BS_MOUTH_STRETCH_L], dz, mg);
    b[PICO_BS_MOUTH_STRETCH_R]   = apply_gain_dz(b[PICO_BS_MOUTH_STRETCH_R], dz, mg);
    b[PICO_BS_MOUTH_DIMPLE_L]    = apply_gain_dz(b[PICO_BS_MOUTH_DIMPLE_L], dz, mg);
    b[PICO_BS_MOUTH_DIMPLE_R]    = apply_gain_dz(b[PICO_BS_MOUTH_DIMPLE_R], dz, mg);
    b[PICO_BS_MOUTH_ROLL_UPPER]  = apply_gain_dz(b[PICO_BS_MOUTH_ROLL_UPPER], dz, mg);
    b[PICO_BS_MOUTH_ROLL_LOWER]  = apply_gain_dz(raw_roll_lo, dz, mg);
    b[PICO_BS_NOSE_SNEER_L]      = apply_gain_dz(b[PICO_BS_NOSE_SNEER_L], dz, mg);
    b[PICO_BS_NOSE_SNEER_R]      = apply_gain_dz(b[PICO_BS_NOSE_SNEER_R], dz, mg);
    b[PICO_BS_CHEEK_SQUINT_L]    = apply_gain_dz(b[PICO_BS_CHEEK_SQUINT_L], dz, mg);
    b[PICO_BS_CHEEK_SQUINT_R]    = apply_gain_dz(b[PICO_BS_CHEEK_SQUINT_R], dz, mg);
    b[PICO_BS_MOUTH_PUCKER]      = apply_gain_dz(raw_pucker, dz, tuning->funnel_pucker_gain);
    b[PICO_BS_MOUTH_FUNNEL]      = apply_gain_dz(raw_funnel, dz, tuning->funnel_pucker_gain);

    /* TongueOut: combine stock post-processed slot 51 with unclamped raw mouth.pd
     * output (slot 52) so tongue detection works smoothly below PICO's 0.60 hard cliff. */
    {
        float stock_t = apply_gain_dz(b[PICO_BS_TONGUE_OUT], 0.0f, tuning->tongue_gain);
        float raw_t = (face && face->mouth_valid > 0.5f)
                    ? clampf(face->blendshapes[PICO_BS_RAW_TONGUE_OUT], 0.0f, 1.0f)
                    : 0.0f;
        float thr = clampf(tuning->tongue_threshold, 0.0f, 0.60f);
        float raw_mapped = 0.0f;
        if (raw_t > thr) {
            float span = 0.65f - thr;
            if (span < 0.15f) span = 0.15f;
            raw_mapped = clampf(((raw_t - thr) / span) * tuning->tongue_gain, 0.0f, 1.0f);
        }
        b[PICO_BS_TONGUE_OUT] = (raw_mapped > stock_t) ? raw_mapped : stock_t;
    }

    b[PICO_BS_BROW_INNER_UP]     = clampf(b[PICO_BS_BROW_INNER_UP]   * tuning->brow_gain, 0.0f, 1.0f);
    b[PICO_BS_BROW_OUTER_UP_L]   = clampf(b[PICO_BS_BROW_OUTER_UP_L] * tuning->brow_gain, 0.0f, 1.0f);
    b[PICO_BS_BROW_OUTER_UP_R]   = clampf(b[PICO_BS_BROW_OUTER_UP_R] * tuning->brow_gain, 0.0f, 1.0f);
    b[PICO_BS_BROW_DOWN_L]       = clampf(b[PICO_BS_BROW_DOWN_L]     * tuning->brow_gain, 0.0f, 1.0f);
    b[PICO_BS_BROW_DOWN_R]       = clampf(b[PICO_BS_BROW_DOWN_R]     * tuning->brow_gain, 0.0f, 1.0f);
    b[PICO_BS_EYE_WIDE_L]        = clampf(b[PICO_BS_EYE_WIDE_L]      * tuning->eye_wide_gain, 0.0f, 1.0f);
    b[PICO_BS_EYE_WIDE_R]        = clampf(b[PICO_BS_EYE_WIDE_R]      * tuning->eye_wide_gain, 0.0f, 1.0f);

    if (tuning->pico_refinements) {
        /* 1. Directional CheekPuffLeft / CheekPuffRight (VRCFTPicoModule Updater.cs) */
        float puff_base = apply_gain_dz(raw_cheek_puff, dz, mg);
        if (raw_cheek_puff > 0.1f) {
            if (raw_mouth_l > raw_mouth_r + 0.1f) {
                out->cheek_puff_l = puff_base;
                out->cheek_puff_r = clampf((raw_cheek_puff + raw_mouth_l) * mg, 0.0f, 1.0f);
            } else if (raw_mouth_r > raw_mouth_l + 0.1f) {
                out->cheek_puff_l = clampf((raw_cheek_puff + raw_mouth_r) * mg, 0.0f, 1.0f);
                out->cheek_puff_r = puff_base;
            } else {
                out->cheek_puff_l = puff_base;
                out->cheek_puff_r = puff_base;
            }
        } else {
            out->cheek_puff_l = puff_base;
            out->cheek_puff_r = puff_base;
        }
        b[PICO_BS_CHEEK_PUFF] = puff_base;

        /* 2. MouthFrown: suppress false frown during JawOpen, boost during MouthRollLower */
        float fl = (raw_jaw_open > 0.1f) ? (raw_frown_l * 0.5f)
                 : (raw_roll_lo > 0.2f ? (raw_frown_l * 2.5f + raw_roll_lo) : raw_frown_l);
        float fr = (raw_jaw_open > 0.1f) ? (raw_frown_r * 0.5f)
                 : (raw_roll_lo > 0.2f ? (raw_frown_r * 2.5f + raw_roll_lo) : raw_frown_r);
        out->frown_l = apply_gain_dz(clampf(fl, 0.0f, 1.0f), dz, mg);
        out->frown_r = apply_gain_dz(clampf(fr, 0.0f, 1.0f), dz, mg);

        /* 3. MouthSmile: subtract MouthRollLower false-positive */
        float sl = (raw_roll_lo < 0.2f) ? clampf(raw_smile_l - raw_roll_lo, 0.0f, 1.0f) : 0.0f;
        float sr = (raw_roll_lo < 0.2f) ? clampf(raw_smile_r - raw_roll_lo, 0.0f, 1.0f) : 0.0f;
        out->smile_pull_l  = apply_gain_dz(sl, dz, mg);
        out->smile_pull_r  = apply_gain_dz(sr, dz, mg);
        out->smile_slant_l = apply_gain_dz(clampf(sl - raw_roll_lo, 0.0f, 1.0f), dz, mg);
        out->smile_slant_r = apply_gain_dz(sr, dz, mg);

        /* 4. LipFunnel: PICO funnel is weak, borrow Pucker when Pucker > 0.3 && Press < 0.2 */
        bool fl_puck = (raw_pucker > 0.3f && raw_press_l < 0.2f);
        bool fr_puck = (raw_pucker > 0.3f && raw_press_r < 0.2f);
        out->lip_funnel_l = fl_puck ? b[PICO_BS_MOUTH_PUCKER] : b[PICO_BS_MOUTH_FUNNEL];
        out->lip_funnel_r = fr_puck ? b[PICO_BS_MOUTH_PUCKER] : b[PICO_BS_MOUTH_FUNNEL];
    } else {
        float puff = apply_gain_dz(raw_cheek_puff, dz, mg);
        b[PICO_BS_CHEEK_PUFF] = puff;
        out->cheek_puff_l  = puff;
        out->cheek_puff_r  = puff;
        out->frown_l       = apply_gain_dz(raw_frown_l, dz, mg);
        out->frown_r       = apply_gain_dz(raw_frown_r, dz, mg);
        out->smile_pull_l  = apply_gain_dz(raw_smile_l, dz, mg);
        out->smile_pull_r  = apply_gain_dz(raw_smile_r, dz, mg);
        out->smile_slant_l = out->smile_pull_l;
        out->smile_slant_r = out->smile_pull_r;
        out->lip_funnel_l  = b[PICO_BS_MOUTH_FUNNEL];
        out->lip_funnel_r  = b[PICO_BS_MOUTH_FUNNEL];
    }
    b[PICO_BS_MOUTH_SMILE_L] = out->smile_pull_l;
    b[PICO_BS_MOUTH_SMILE_R] = out->smile_pull_r;
    b[PICO_BS_MOUTH_FROWN_L] = out->frown_l;
    b[PICO_BS_MOUTH_FROWN_R] = out->frown_r;
    b[PICO_BS_MOUTH_FUNNEL]  = 0.5f * (out->lip_funnel_l + out->lip_funnel_r);

    out->brow_l = clampf(0.5f * (b[PICO_BS_BROW_INNER_UP] + b[PICO_BS_BROW_OUTER_UP_L]) - b[PICO_BS_BROW_DOWN_L], -1.0f, 1.0f);
    out->brow_r = clampf(0.5f * (b[PICO_BS_BROW_INNER_UP] + b[PICO_BS_BROW_OUTER_UP_R]) - b[PICO_BS_BROW_DOWN_R], -1.0f, 1.0f);

    bool has_et_l = eye && eye->left.gaze_dir_valid;
    bool has_et_r = eye && eye->right.gaze_dir_valid;
    bool has_et_c = eye && eye->comb_gaze_dir_valid;
    bool inv_x = tuning->invert_gaze_x;
    bool inv_y = tuning->invert_gaze_y;

    if (has_et_l || has_et_r || has_et_c) {
        out->eye_active = true;
        if (has_et_c)
            pico4e_gaze_vec_to_angles(eye->comb_gaze_dir, inv_x, inv_y, &out->comb_x, &out->comb_y);
        if (has_et_l)
            pico4e_gaze_vec_to_angles(eye->left.gaze_dir, inv_x, inv_y, &out->left_x, &out->left_y);
        else {
            out->left_x = out->comb_x;
            out->left_y = out->comb_y;
        }
        if (has_et_r)
            pico4e_gaze_vec_to_angles(eye->right.gaze_dir, inv_x, inv_y, &out->right_x, &out->right_y);
        else {
            out->right_x = out->comb_x;
            out->right_y = out->comb_y;
        }
        if (!has_et_c) {
            out->comb_x = 0.5f * (out->left_x + out->right_x);
            out->comb_y = 0.5f * (out->left_y + out->right_y);
        }

        if (eye->left.openness_valid)
            out->open_l = clampf(eye->left.openness * tuning->eye_open_gain, 0.0f, 1.0f);
        else if (face && face->eyes_valid > 0.5f)
            out->open_l = clampf((1.0f - b[PICO_BS_EYE_BLINK_L]) * tuning->eye_open_gain, 0.0f, 1.0f);

        if (eye->right.openness_valid)
            out->open_r = clampf(eye->right.openness * tuning->eye_open_gain, 0.0f, 1.0f);
        else if (face && face->eyes_valid > 0.5f)
            out->open_r = clampf((1.0f - b[PICO_BS_EYE_BLINK_R]) * tuning->eye_open_gain, 0.0f, 1.0f);

        int pcnt = 0;
        float psum = 0.0f;
        if (eye->left.pupil_diam_valid && eye->left.pupil_diam > 0.5f) {
            out->pupil_mm_l = eye->left.pupil_diam;
            psum += eye->left.pupil_diam;
            pcnt++;
        }
        if (eye->right.pupil_diam_valid && eye->right.pupil_diam > 0.5f) {
            out->pupil_mm_r = eye->right.pupil_diam;
            psum += eye->right.pupil_diam;
            pcnt++;
        }
        if (pcnt > 0) {
            float avg_mm = psum / (float)pcnt;
            out->pupil_dilation = clampf((avg_mm - 2.0f) / 5.0f, 0.0f, 1.0f);
        }
    } else if (face && face->eyes_valid > 0.5f) {
        out->eye_active = true;
        out->open_l = clampf((1.0f - b[PICO_BS_EYE_BLINK_L]) * tuning->eye_open_gain, 0.0f, 1.0f);
        out->open_r = clampf((1.0f - b[PICO_BS_EYE_BLINK_R]) * tuning->eye_open_gain, 0.0f, 1.0f);
        out->left_x = clampf(b[PICO_BS_EYE_LOOK_IN_L] - b[PICO_BS_EYE_LOOK_OUT_L], -1.0f, 1.0f);
        out->left_y = clampf(b[PICO_BS_EYE_LOOK_UP_L] - b[PICO_BS_EYE_LOOK_DOWN_L], -1.0f, 1.0f);
        out->right_x = clampf(b[PICO_BS_EYE_LOOK_OUT_R] - b[PICO_BS_EYE_LOOK_IN_R], -1.0f, 1.0f);
        out->right_y = clampf(b[PICO_BS_EYE_LOOK_UP_R] - b[PICO_BS_EYE_LOOK_DOWN_R], -1.0f, 1.0f);
        out->comb_x = 0.5f * (out->left_x + out->right_x);
        out->comb_y = 0.5f * (out->left_y + out->right_y);
    }

    out->left_x  = clampf(out->left_x  * tuning->gaze_scale_x, -1.0f, 1.0f);
    out->right_x = clampf(out->right_x * tuning->gaze_scale_x, -1.0f, 1.0f);
    out->comb_x  = clampf(out->comb_x  * tuning->gaze_scale_x, -1.0f, 1.0f);
    out->left_y  = clampf(out->left_y  * tuning->gaze_scale_y, -1.0f, 1.0f);
    out->right_y = clampf(out->right_y * tuning->gaze_scale_y, -1.0f, 1.0f);
    out->comb_y  = clampf(out->comb_y  * tuning->gaze_scale_y, -1.0f, 1.0f);

    /* VRCFT v2 EyeLid convention: 0.0 = closed, 0.75 = relaxed open, 1.0 = widened */
    out->lid_v2_l = clampf(out->open_l * 0.75f + (out->open_l > 0.5f ? b[PICO_BS_EYE_WIDE_L] * 0.25f : 0.0f), 0.0f, 1.0f);
    out->lid_v2_r = clampf(out->open_r * 0.75f + (out->open_r > 0.5f ? b[PICO_BS_EYE_WIDE_R] * 0.25f : 0.0f), 0.0f, 1.0f);
}

void pico4e_build_tracking_state(const pico4e_eye_sample_t *eye,
                                 const pico4e_face_sample_t *face,
                                 bool invert_x,
                                 bool invert_y,
                                 pico4e_tracking_state_t *out)
{
    pico4e_tuning_t t;
    pico4e_tuning_defaults(&t);
    t.jaw_open_gain      = 1.0f;
    t.mouth_expr_gain    = 1.0f;
    t.mouth_close_gain   = 1.0f;
    t.funnel_pucker_gain = 1.0f;
    t.tongue_threshold   = 0.18f;
    t.tongue_gain        = 1.0f;
    t.mouth_deadzone     = 0.0f;
    t.eye_wide_gain      = 1.0f;
    t.brow_gain          = 1.0f;
    t.pico_refinements   = false;
    t.invert_gaze_x      = invert_x;
    t.invert_gaze_y      = invert_y;
    pico4e_build_tracking_state_tuned(eye, face, &t, out);
}

void pico4e_smooth_tracking_state(pico4e_tracking_state_t *cur,
                                  const pico4e_tracking_state_t *target,
                                  float eye_smoothing,
                                  float mouth_smoothing,
                                  bool reset)
{
    if (reset) {
        *cur = *target;
        return;
    }
    float ae = clampf(1.0f - clampf(eye_smoothing, 0.0f, 0.85f), 0.08f, 1.0f);
    float ms = clampf(mouth_smoothing, 0.0f, 0.85f);
    float am = (ms <= 0.001f) ? 1.0f : clampf(1.0f - powf(ms, 0.55f), 0.08f, 1.0f);

    cur->eye_active  = target->eye_active;
    cur->face_active = target->face_active;
    cur->pupil_mm_l  = target->pupil_mm_l;
    cur->pupil_mm_r  = target->pupil_mm_r;

    cur->left_x         = lerpf(cur->left_x,         target->left_x,         ae);
    cur->left_y         = lerpf(cur->left_y,         target->left_y,         ae);
    cur->right_x        = lerpf(cur->right_x,        target->right_x,        ae);
    cur->right_y        = lerpf(cur->right_y,        target->right_y,        ae);
    cur->comb_x         = lerpf(cur->comb_x,         target->comb_x,         ae);
    cur->comb_y         = lerpf(cur->comb_y,         target->comb_y,         ae);
    cur->open_l         = lerpf(cur->open_l,         target->open_l,         ae);
    cur->open_r         = lerpf(cur->open_r,         target->open_r,         ae);
    cur->lid_v2_l       = lerpf(cur->lid_v2_l,       target->lid_v2_l,       ae);
    cur->lid_v2_r       = lerpf(cur->lid_v2_r,       target->lid_v2_r,       ae);
    cur->pupil_dilation = lerpf(cur->pupil_dilation, target->pupil_dilation, ae);

    for (int i = 0; i < PICO_BS_COUNT; i++) {
        float a = (i == PICO_BS_TONGUE_OUT && am < 0.35f) ? 0.35f : am;
        cur->bs[i] = lerpf(cur->bs[i], target->bs[i], a);
    }

    cur->cheek_puff_l  = lerpf(cur->cheek_puff_l,  target->cheek_puff_l,  am);
    cur->cheek_puff_r  = lerpf(cur->cheek_puff_r,  target->cheek_puff_r,  am);
    cur->lip_funnel_l  = lerpf(cur->lip_funnel_l,  target->lip_funnel_l,  am);
    cur->lip_funnel_r  = lerpf(cur->lip_funnel_r,  target->lip_funnel_r,  am);
    cur->smile_pull_l  = lerpf(cur->smile_pull_l,  target->smile_pull_l,  am);
    cur->smile_pull_r  = lerpf(cur->smile_pull_r,  target->smile_pull_r,  am);
    cur->smile_slant_l = lerpf(cur->smile_slant_l, target->smile_slant_l, am);
    cur->smile_slant_r = lerpf(cur->smile_slant_r, target->smile_slant_r, am);
    cur->frown_l       = lerpf(cur->frown_l,       target->frown_l,       am);
    cur->frown_r       = lerpf(cur->frown_r,       target->frown_r,       am);
    cur->brow_l        = lerpf(cur->brow_l,        target->brow_l,        am);
    cur->brow_r        = lerpf(cur->brow_r,        target->brow_r,        am);
}

/* Exact Unified Expressions byte indices for VRChat /tracking/face/v1 (102 bytes).
 * Bytes 0..13: Eye data (UnifiedEyeData.CopyTo)
 * Bytes 14..101: UnifiedExpressions enum 0..87 (UnifiedTrackingData.CopyTo)
 */
void pico4e_build_vrc_face_blob(const pico4e_tracking_state_t *st, uint8_t blob[VRC_FACE_V1_LEN])
{
    memset(blob, 0, VRC_FACE_V1_LEN);
    if (!st) return;

    if (st->eye_active) {
        /* Right eye gaze & openness */
        blob[0] = norm_byte(st->right_x);
        blob[1] = norm_byte(-st->right_x);
        blob[2] = norm_byte(st->right_y);
        blob[3] = norm_byte(-st->right_y);
        blob[8] = norm_byte(1.0f - st->open_r);

        /* Left eye gaze & openness */
        blob[4] = norm_byte(-st->left_x);
        blob[5] = norm_byte(st->left_x);
        blob[6] = norm_byte(st->left_y);
        blob[7] = norm_byte(-st->left_y);
        blob[9] = norm_byte(1.0f - st->open_l);

        /* Pupil dilation/constriction (neutral at 0.5) */
        float pd = (st->pupil_dilation - 0.5f) * 2.0f;
        blob[10] = norm_byte(pd);
        blob[11] = norm_byte(pd);
        blob[12] = norm_byte(-pd);
        blob[13] = norm_byte(-pd);
    }

    const float *b = st->bs;
    #define SET_UE(ue_idx, val) do { if (14 + (ue_idx) < VRC_FACE_V1_LEN) blob[14 + (ue_idx)] = norm_byte(val); } while (0)

    /* 0..3: Eye expressions */
    SET_UE(0, b[PICO_BS_EYE_SQUINT_R]);
    SET_UE(1, b[PICO_BS_EYE_SQUINT_L]);
    SET_UE(2, b[PICO_BS_EYE_WIDE_R]);
    SET_UE(3, b[PICO_BS_EYE_WIDE_L]);

    /* 4..11: Eyebrow expressions */
    SET_UE(4, b[PICO_BS_BROW_DOWN_R]);
    SET_UE(5, b[PICO_BS_BROW_DOWN_L]);
    SET_UE(6, b[PICO_BS_BROW_DOWN_R]);
    SET_UE(7, b[PICO_BS_BROW_DOWN_L]);
    SET_UE(8, b[PICO_BS_BROW_INNER_UP]);
    SET_UE(9, b[PICO_BS_BROW_INNER_UP]);
    SET_UE(10, b[PICO_BS_BROW_OUTER_UP_R]);
    SET_UE(11, b[PICO_BS_BROW_OUTER_UP_L]);

    /* 16..21: Cheek expressions (directional puff!) */
    SET_UE(16, b[PICO_BS_CHEEK_SQUINT_R]);
    SET_UE(17, b[PICO_BS_CHEEK_SQUINT_L]);
    SET_UE(18, st->cheek_puff_r);
    SET_UE(19, st->cheek_puff_l);

    /* 22..29: Jaw & MouthClosed */
    SET_UE(22, b[PICO_BS_JAW_OPEN]);
    SET_UE(23, b[PICO_BS_JAW_RIGHT]);
    SET_UE(24, b[PICO_BS_JAW_LEFT]);
    SET_UE(25, b[PICO_BS_JAW_FORWARD]);
    SET_UE(29, b[PICO_BS_MOUTH_CLOSE]);

    /* 30..43: Lip suck / funnel / pucker */
    SET_UE(30, b[PICO_BS_MOUTH_ROLL_UPPER]);
    SET_UE(31, b[PICO_BS_MOUTH_ROLL_UPPER]);
    SET_UE(32, b[PICO_BS_MOUTH_ROLL_LOWER]);
    SET_UE(33, b[PICO_BS_MOUTH_ROLL_LOWER]);
    SET_UE(36, st->lip_funnel_r);
    SET_UE(37, st->lip_funnel_l);
    SET_UE(38, st->lip_funnel_r);
    SET_UE(39, st->lip_funnel_l);
    SET_UE(40, b[PICO_BS_MOUTH_PUCKER]);
    SET_UE(41, b[PICO_BS_MOUTH_PUCKER]);
    SET_UE(42, b[PICO_BS_MOUTH_PUCKER]);
    SET_UE(43, b[PICO_BS_MOUTH_PUCKER]);

    /* 44..51: Upper/lower lip & nose sneer */
    SET_UE(44, b[PICO_BS_MOUTH_UPPER_UP_R]);
    SET_UE(45, b[PICO_BS_MOUTH_UPPER_UP_L]);
    SET_UE(48, b[PICO_BS_NOSE_SNEER_R]);
    SET_UE(49, b[PICO_BS_NOSE_SNEER_L]);
    SET_UE(50, b[PICO_BS_MOUTH_LOWER_DOWN_R]);
    SET_UE(51, b[PICO_BS_MOUTH_LOWER_DOWN_L]);

    /* 52..55: Mouth direction */
    SET_UE(52, b[PICO_BS_MOUTH_RIGHT]);
    SET_UE(53, b[PICO_BS_MOUTH_LEFT]);
    SET_UE(54, b[PICO_BS_MOUTH_RIGHT]);
    SET_UE(55, b[PICO_BS_MOUTH_LEFT]);

    /* 56..69: Smile, frown, stretch, dimple, raiser, press */
    SET_UE(56, st->smile_pull_r);
    SET_UE(57, st->smile_pull_l);
    SET_UE(58, st->smile_slant_r);
    SET_UE(59, st->smile_slant_l);
    SET_UE(60, st->frown_r);
    SET_UE(61, st->frown_l);
    SET_UE(62, b[PICO_BS_MOUTH_STRETCH_R]);
    SET_UE(63, b[PICO_BS_MOUTH_STRETCH_L]);
    SET_UE(64, b[PICO_BS_MOUTH_DIMPLE_R]);
    SET_UE(65, b[PICO_BS_MOUTH_DIMPLE_L]);
    SET_UE(66, b[PICO_BS_MOUTH_SHRUG_UPPER]);
    SET_UE(67, b[PICO_BS_MOUTH_SHRUG_LOWER]);
    SET_UE(68, b[PICO_BS_MOUTH_PRESS_R]);
    SET_UE(69, b[PICO_BS_MOUTH_PRESS_L]);

    /* 72: TongueOut */
    SET_UE(72, b[PICO_BS_TONGUE_OUT]);

    #undef SET_UE
}

void pico4e_osc_sender_init(pico4e_osc_sender_t *s)
{
    memset(s, 0, sizeof(*s));
    s->sock_fd = -1;
}

void pico4e_osc_sender_reset_cache(pico4e_osc_sender_t *s)
{
    memset(s->last_valid, 0, sizeof(s->last_valid));
    s->last_full_refresh_ms = 0;
}

static void flush_bundle(int sock_fd, osc_bundle_t *b)
{
    if (b->msg_count > 0 && sock_fd >= 0) {
        (void)send(sock_fd, b->buf, b->len, MSG_DONTWAIT);
    }
    osc_bundle_init(b);
}

static void emit_float_cached(pico4e_osc_sender_t *s, int sock_fd, osc_bundle_t *b,
                              int slot, const char *addr, float val, bool force)
{
    if (!force && s->last_valid[slot] && fabsf(s->last_vals[slot] - val) < 0.004f)
        return;
    s->last_vals[slot] = val;
    s->last_valid[slot] = true;
    if (!osc_bundle_add_float(b, addr, val)) {
        flush_bundle(sock_fd, b);
        osc_bundle_add_float(b, addr, val);
    }
}

/* VRCFT binary parameter encoder (3 or 4 magnitude bits + optional Negative sign bool) */
static void emit_binary_cached(pico4e_osc_sender_t *s, int sock_fd, osc_bundle_t *b,
                               int slot, const char *base, float val, int bits, bool has_neg, bool force)
{
    float clamped = has_neg ? clampf(val, -1.0f, 1.0f) : clampf(val, 0.0f, 1.0f);
    int max_q = (1 << bits) - 1;
    int q = (int)lroundf(fabsf(clamped) * (float)max_q);
    bool neg = has_neg && (clamped < -0.01f) && (q > 0);
    float encoded_key = (float)(neg ? -q : q);

    if (!force && s->last_valid[slot] && s->last_vals[slot] == encoded_key)
        return;
    s->last_vals[slot] = encoded_key;
    s->last_valid[slot] = true;

    char addr[96];
    if (has_neg) {
        snprintf(addr, sizeof(addr), "%sNegative", base);
        if (!osc_bundle_add_bool(b, addr, neg)) {
            flush_bundle(sock_fd, b);
            osc_bundle_add_bool(b, addr, neg);
        }
    }
    for (int i = 0; i < bits; i++) {
        int bitval = 1 << i;
        snprintf(addr, sizeof(addr), "%s%d", base, bitval);
        bool on = (q & bitval) != 0;
        if (!osc_bundle_add_bool(b, addr, on)) {
            flush_bundle(sock_fd, b);
            osc_bundle_add_bool(b, addr, on);
        }
    }
}

int pico4e_osc_send_frame(pico4e_osc_sender_t *s,
                          int sock_fd,
                          const pico4e_tracking_state_t *st,
                          const pico4e_osc_opts_t *opts,
                          uint64_t now_ms)
{
    if (!s || sock_fd < 0 || !st || !opts)
        return -1;

    bool force = (s->last_full_refresh_ms == 0) || (now_ms - s->last_full_refresh_ms >= 2000ULL);
    if (force)
        s->last_full_refresh_ms = now_ms;

    osc_bundle_t b;
    osc_bundle_init(&b);

    const float *bs = st->bs;

    /* 1. VRChat native eye tracking (/tracking/eye/...) */
    if (opts->send_vrc_native && opts->send_eyes && st->eye_active) {
        float lrpy[4] = {
            -st->left_y * 45.0f,
             st->left_x * 45.0f,
            -st->right_y * 45.0f,
             st->right_x * 45.0f
        };
        float closed = clampf(1.0f - 0.5f * (st->open_l + st->open_r), 0.0f, 1.0f);
        if (!osc_bundle_add_floats(&b, "/tracking/eye/LeftRightPitchYaw", lrpy, 4)) {
            flush_bundle(sock_fd, &b);
            osc_bundle_add_floats(&b, "/tracking/eye/LeftRightPitchYaw", lrpy, 4);
        }
        if (!osc_bundle_add_float(&b, "/tracking/eye/EyesClosedAmount", closed)) {
            flush_bundle(sock_fd, &b);
            osc_bundle_add_float(&b, "/tracking/eye/EyesClosedAmount", closed);
        }
    }

    /* 2. VRChat native Face Tracking (/tracking/face/v1 102-byte Unified blob) */
    if (opts->send_vrc_native && opts->send_eyes && (st->eye_active || st->face_active)) {
        uint8_t blob[VRC_FACE_V1_LEN];
        pico4e_build_vrc_face_blob(st, blob);
        if (!osc_bundle_add_blob(&b, "/tracking/face/v1", blob, sizeof(blob))) {
            flush_bundle(sock_fd, &b);
            osc_bundle_add_blob(&b, "/tracking/face/v1", blob, sizeof(blob));
        }
    }

    /* Active flags */
    if (opts->send_vrcft_float || opts->send_vrcft_binary) {
        if (opts->send_eyes && (force || st->eye_active != s->last_eye_active)) {
            s->last_eye_active = st->eye_active;
            if (!osc_bundle_add_bool(&b, "/avatar/parameters/EyeTrackingActive", st->eye_active)) {
                flush_bundle(sock_fd, &b);
                osc_bundle_add_bool(&b, "/avatar/parameters/EyeTrackingActive", st->eye_active);
            }
        }
        if (opts->send_face && (force || st->face_active != s->last_face_active)) {
            s->last_face_active = st->face_active;
            if (!osc_bundle_add_bool(&b, "/avatar/parameters/LipTrackingActive", st->face_active)) {
                flush_bundle(sock_fd, &b);
                osc_bundle_add_bool(&b, "/avatar/parameters/LipTrackingActive", st->face_active);
            }
        }
    }

    /* Derived combined VRCFT v2 values */
    float smile_l = clampf(st->smile_pull_l - st->frown_l, -1.0f, 1.0f);
    float smile_r = clampf(st->smile_pull_r - st->frown_r, -1.0f, 1.0f);
    float jaw_x   = clampf(bs[PICO_BS_JAW_RIGHT] - bs[PICO_BS_JAW_LEFT], -1.0f, 1.0f);
    float mouth_x = clampf(bs[PICO_BS_MOUTH_RIGHT] - bs[PICO_BS_MOUTH_LEFT], -1.0f, 1.0f);
    float nose_sn = 0.5f * (bs[PICO_BS_NOSE_SNEER_L] + bs[PICO_BS_NOSE_SNEER_R]);
    float m_lower = 0.5f * (bs[PICO_BS_MOUTH_LOWER_DOWN_L] + bs[PICO_BS_MOUTH_LOWER_DOWN_R]);
    float m_upper = 0.5f * (bs[PICO_BS_MOUTH_UPPER_UP_L] + bs[PICO_BS_MOUTH_UPPER_UP_R]);
    float m_press = 0.5f * (bs[PICO_BS_MOUTH_PRESS_L] + bs[PICO_BS_MOUTH_PRESS_R]);
    float funnel  = 0.5f * (st->lip_funnel_l + st->lip_funnel_r);

    /* 3. VRCFT v2 Direct Float Parameters (/avatar/parameters/FT/v2/...) */
    if (opts->send_vrcft_float) {
        if (opts->send_eyes) {
            emit_float_cached(s, sock_fd, &b, 0,  "/avatar/parameters/FT/v2/EyeLeftX",       st->left_x, force);
            emit_float_cached(s, sock_fd, &b, 1,  "/avatar/parameters/FT/v2/EyeRightX",      st->right_x, force);
            emit_float_cached(s, sock_fd, &b, 2,  "/avatar/parameters/FT/v2/EyeX",           st->comb_x, force);
            emit_float_cached(s, sock_fd, &b, 3,  "/avatar/parameters/FT/v2/EyeY",           st->comb_y, force);
            emit_float_cached(s, sock_fd, &b, 4,  "/avatar/parameters/FT/v2/EyeLeftY",       st->left_y, force);
            emit_float_cached(s, sock_fd, &b, 5,  "/avatar/parameters/FT/v2/EyeRightY",      st->right_y, force);
            emit_float_cached(s, sock_fd, &b, 6,  "/avatar/parameters/FT/v2/EyeLidLeft",     st->lid_v2_l, force);
            emit_float_cached(s, sock_fd, &b, 7,  "/avatar/parameters/FT/v2/EyeLidRight",    st->lid_v2_r, force);
            emit_float_cached(s, sock_fd, &b, 8,  "/avatar/parameters/FT/v2/PupilDilation",  st->pupil_dilation, force);
        }
        if (opts->send_face) {
            emit_float_cached(s, sock_fd, &b, 9,  "/avatar/parameters/FT/v2/EyeSquintLeft",      bs[PICO_BS_EYE_SQUINT_L], force);
            emit_float_cached(s, sock_fd, &b, 10, "/avatar/parameters/FT/v2/EyeSquintRight",     bs[PICO_BS_EYE_SQUINT_R], force);
            emit_float_cached(s, sock_fd, &b, 11, "/avatar/parameters/FT/v2/BrowExpressionLeft", st->brow_l, force);
            emit_float_cached(s, sock_fd, &b, 12, "/avatar/parameters/FT/v2/BrowExpressionRight",st->brow_r, force);
            emit_float_cached(s, sock_fd, &b, 13, "/avatar/parameters/FT/v2/JawOpen",            bs[PICO_BS_JAW_OPEN], force);
            emit_float_cached(s, sock_fd, &b, 14, "/avatar/parameters/FT/v2/JawX",               jaw_x, force);
            emit_float_cached(s, sock_fd, &b, 15, "/avatar/parameters/FT/v2/JawForward",         bs[PICO_BS_JAW_FORWARD], force);
            emit_float_cached(s, sock_fd, &b, 16, "/avatar/parameters/FT/v2/MouthClosed",        bs[PICO_BS_MOUTH_CLOSE], force);
            emit_float_cached(s, sock_fd, &b, 17, "/avatar/parameters/FT/v2/MouthX",             mouth_x, force);
            emit_float_cached(s, sock_fd, &b, 18, "/avatar/parameters/FT/v2/SmileFrownLeft",     smile_l, force);
            emit_float_cached(s, sock_fd, &b, 19, "/avatar/parameters/FT/v2/SmileFrownRight",    smile_r, force);
            emit_float_cached(s, sock_fd, &b, 20, "/avatar/parameters/FT/v2/CheekPuffSuckLeft",  st->cheek_puff_l, force);
            emit_float_cached(s, sock_fd, &b, 21, "/avatar/parameters/FT/v2/CheekPuffSuckRight", st->cheek_puff_r, force);
            emit_float_cached(s, sock_fd, &b, 22, "/avatar/parameters/FT/v2/LipFunnel",          funnel, force);
            emit_float_cached(s, sock_fd, &b, 23, "/avatar/parameters/FT/v2/LipPucker",          bs[PICO_BS_MOUTH_PUCKER], force);
            emit_float_cached(s, sock_fd, &b, 24, "/avatar/parameters/FT/v2/LipSuckUpper",       bs[PICO_BS_MOUTH_ROLL_UPPER], force);
            emit_float_cached(s, sock_fd, &b, 25, "/avatar/parameters/FT/v2/LipSuckLower",       bs[PICO_BS_MOUTH_ROLL_LOWER], force);
            emit_float_cached(s, sock_fd, &b, 26, "/avatar/parameters/FT/v2/NoseSneer",          nose_sn, force);
            emit_float_cached(s, sock_fd, &b, 27, "/avatar/parameters/FT/v2/MouthUpperUpLeft",   bs[PICO_BS_MOUTH_UPPER_UP_L], force);
            emit_float_cached(s, sock_fd, &b, 28, "/avatar/parameters/FT/v2/MouthUpperUpRight",  bs[PICO_BS_MOUTH_UPPER_UP_R], force);
            emit_float_cached(s, sock_fd, &b, 29, "/avatar/parameters/FT/v2/MouthLowerDown",     m_lower, force);
            emit_float_cached(s, sock_fd, &b, 30, "/avatar/parameters/FT/v2/MouthRaiserUpper",   bs[PICO_BS_MOUTH_SHRUG_UPPER], force);
            emit_float_cached(s, sock_fd, &b, 31, "/avatar/parameters/FT/v2/MouthRaiserLower",   bs[PICO_BS_MOUTH_SHRUG_LOWER], force);
            emit_float_cached(s, sock_fd, &b, 32, "/avatar/parameters/FT/v2/MouthPress",         m_press, force);
            emit_float_cached(s, sock_fd, &b, 33, "/avatar/parameters/FT/v2/MouthStretchLeft",   bs[PICO_BS_MOUTH_STRETCH_L], force);
            emit_float_cached(s, sock_fd, &b, 34, "/avatar/parameters/FT/v2/MouthStretchRight",  bs[PICO_BS_MOUTH_STRETCH_R], force);
            emit_float_cached(s, sock_fd, &b, 35, "/avatar/parameters/FT/v2/MouthTightenerLeft", bs[PICO_BS_MOUTH_DIMPLE_L], force);
            emit_float_cached(s, sock_fd, &b, 36, "/avatar/parameters/FT/v2/MouthTightenerRight",bs[PICO_BS_MOUTH_DIMPLE_R], force);
            emit_float_cached(s, sock_fd, &b, 37, "/avatar/parameters/FT/v2/TongueOut",          bs[PICO_BS_TONGUE_OUT], force);
        }
    }

    /* 4. VRCFT v2 Binary-Encoded Parameters (/avatar/parameters/v2/...) */
    if (opts->send_vrcft_binary) {
        if (opts->send_eyes) {
            emit_float_cached(s, sock_fd, &b, 40, "/avatar/parameters/v2/EyeLeftX",    st->left_x, force);
            emit_float_cached(s, sock_fd, &b, 41, "/avatar/parameters/v2/EyeRightX",   st->right_x, force);
            emit_float_cached(s, sock_fd, &b, 42, "/avatar/parameters/v2/EyeY",        st->comb_y, force);
            emit_float_cached(s, sock_fd, &b, 43, "/avatar/parameters/v2/EyeLidLeft",  st->lid_v2_l, force);
            emit_float_cached(s, sock_fd, &b, 44, "/avatar/parameters/v2/EyeLidRight", st->lid_v2_r, force);
        }
        if (opts->send_face) {
            emit_float_cached(s, sock_fd, &b, 45, "/avatar/parameters/v2/JawOpen",     bs[PICO_BS_JAW_OPEN], force);
            emit_float_cached(s, sock_fd, &b, 46, "/avatar/parameters/v2/MouthClosed", bs[PICO_BS_MOUTH_CLOSE], force);
            emit_float_cached(s, sock_fd, &b, 47, "/avatar/parameters/v2/LipPucker",   bs[PICO_BS_MOUTH_PUCKER], force);
            emit_float_cached(s, sock_fd, &b, 48, "/avatar/parameters/v2/TongueOut",   bs[PICO_BS_TONGUE_OUT], force);

            emit_binary_cached(s, sock_fd, &b, 50, "/avatar/parameters/v2/LipFunnel",         funnel, 4, false, force);
            emit_binary_cached(s, sock_fd, &b, 51, "/avatar/parameters/v2/SmileSadLeft",      smile_l, 4, true, force);
            emit_binary_cached(s, sock_fd, &b, 52, "/avatar/parameters/v2/SmileSadRight",     smile_r, 4, true, force);
            emit_binary_cached(s, sock_fd, &b, 53, "/avatar/parameters/v2/MouthX",            mouth_x, 4, true, force);
            emit_binary_cached(s, sock_fd, &b, 54, "/avatar/parameters/v2/JawX",              jaw_x, 3, true, force);
            emit_binary_cached(s, sock_fd, &b, 55, "/avatar/parameters/v2/JawZ",              bs[PICO_BS_JAW_FORWARD], 3, false, force);
            emit_binary_cached(s, sock_fd, &b, 56, "/avatar/parameters/v2/CheekPuffSuckLeft", st->cheek_puff_l, 3, true, force);
            emit_binary_cached(s, sock_fd, &b, 57, "/avatar/parameters/v2/CheekPuffSuckRight",st->cheek_puff_r, 3, true, force);
            emit_binary_cached(s, sock_fd, &b, 58, "/avatar/parameters/v2/NoseSneer",         nose_sn, 3, false, force);
            emit_binary_cached(s, sock_fd, &b, 59, "/avatar/parameters/v2/EyeSquintLeft",     bs[PICO_BS_EYE_SQUINT_L], 3, false, force);
            emit_binary_cached(s, sock_fd, &b, 60, "/avatar/parameters/v2/EyeSquintRight",    bs[PICO_BS_EYE_SQUINT_R], 3, false, force);
            emit_binary_cached(s, sock_fd, &b, 61, "/avatar/parameters/v2/BrowPinchLeft",     bs[PICO_BS_BROW_DOWN_L], 3, false, force);
            emit_binary_cached(s, sock_fd, &b, 62, "/avatar/parameters/v2/BrowPinchRight",    bs[PICO_BS_BROW_DOWN_R], 3, false, force);
            emit_binary_cached(s, sock_fd, &b, 63, "/avatar/parameters/v2/MouthUpperUp",      m_upper, 4, false, force);
            emit_binary_cached(s, sock_fd, &b, 64, "/avatar/parameters/v2/MouthLowerDown",    m_lower, 3, false, force);
            emit_binary_cached(s, sock_fd, &b, 65, "/avatar/parameters/v2/MouthRaiserLower",  bs[PICO_BS_MOUTH_SHRUG_LOWER], 3, false, force);
            emit_binary_cached(s, sock_fd, &b, 66, "/avatar/parameters/v2/LipSuckUpper",      bs[PICO_BS_MOUTH_ROLL_UPPER], 3, false, force);
            emit_binary_cached(s, sock_fd, &b, 67, "/avatar/parameters/v2/LipSuckLower",      bs[PICO_BS_MOUTH_ROLL_LOWER], 3, false, force);
        }
    }

    flush_bundle(sock_fd, &b);
    return 0;
}
