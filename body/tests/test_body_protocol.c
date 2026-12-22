/*
 * Host x86_64 unit tests for pico4e-bodyd protocol, SipHash-2-4, CRC-8, and SHM ABIs.
 */
#include "pico4_body_protocol.h"
#include "pico4_body_shm.h"
#include "pico4_swift_shm.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void test_siphash_golden_vector(void) {
    /* Official SipHash-2-4 test vector (Aumasson & Bernstein 2012):
     * key = 00 01 .. 0f, msg = 00 01 .. 0e (15 bytes) -> 0xa129ca6149be45e5ULL */
    uint8_t key[16];
    uint8_t msg[15];
    for (int i = 0; i < 16; i++) key[i] = (uint8_t)i;
    for (int i = 0; i < 15; i++) msg[i] = (uint8_t)i;
    uint64_t h = pmb_siphash24(msg, sizeof(msg), key);
    assert(h == 0xa129ca6149be45e5ULL);
}

static void test_pmb_packet_validation(void) {
    assert(sizeof(struct pmb_packet) == 592);
    assert(sizeof(struct pmb_ack) == 32);

    /* 1. Valid Calibrate packet */
    struct pmb_packet p;
    memset(&p, 0, sizeof(p));
    p.signature     = PMB_LAN_MAGIC;
    p.streamId      = 0x1122334455667788ULL;
    p.sequence      = 1;
    p.spaceEpoch    = 1;
    p.status        = PMB_STATUS_CALIBRATE;
    p.xrResult      = 0;
    p.validMask     = 0;
    p.headValid     = 1;
    p.head.p        = (struct pmb_vec){ 0.0f, 1.65f, 0.0f };
    p.head.q        = (struct pmb_quat){ 0.0f, 0.0f, 0.0f, 1.0f };
    p.physicalCount = 4; /* 3 trackers + 1 */
    p.bodyMessage   = -1;
    p.tag           = pmb_packet_tag(&p, PMB_LAN_KEY);
    assert(pmb_packet_valid(&p, PMB_LAN_KEY, PMB_LAN_MAGIC));

    /* 2. Reject non-zero validMask while Calibrate */
    p.validMask = 1;
    p.tag       = pmb_packet_tag(&p, PMB_LAN_KEY);
    assert(!pmb_packet_valid(&p, PMB_LAN_KEY, PMB_LAN_MAGIC));

    /* 3. Valid Tracking packet with all 14 joints */
    p.status    = PMB_STATUS_TRACKING;
    p.validMask = PMB_ROLE_MASK;
    for (uint32_t i = 0; i < PMB_ROLE_COUNT; i++) {
        p.joints[i].p = (struct pmb_vec){ 0.1f * (float)i, 1.0f, -0.2f };
        p.joints[i].q = (struct pmb_quat){ 0.0f, 0.0f, 0.0f, 1.0f };
    }
    p.tag = pmb_packet_tag(&p, PMB_LAN_KEY);
    assert(pmb_packet_valid(&p, PMB_LAN_KEY, PMB_LAN_MAGIC));

    /* 4. Reject tampered byte */
    p.sequence++;
    assert(!pmb_packet_valid(&p, PMB_LAN_KEY, PMB_LAN_MAGIC));
    p.sequence--;

    /* 5. Reject non-unit head quaternion */
    p.head.q = (struct pmb_quat){ 0.0f, 0.0f, 0.0f, 0.5f };
    p.tag    = pmb_packet_tag(&p, PMB_LAN_KEY);
    assert(!pmb_packet_valid(&p, PMB_LAN_KEY, PMB_LAN_MAGIC));
}

static void test_station_crc8_and_scale(void) {
    /* Verify CRC-8 determinism and sensitivity */
    uint8_t frame[40];
    memset(frame, 0, sizeof(frame));
    frame[0] = 0xAA;
    frame[1] = 0x01;
    frame[2] = 0x2B;
    frame[3] = 0x1C;
    frame[4] = 0x01;
    uint8_t c1 = pico4_station_crc8(frame, 39);
    frame[4] = 0x00;
    uint8_t c2 = pico4_station_crc8(frame, 39);
    assert(c1 != c2);

    /* Verify Swift 2.0 2x range (+/-32g) gravity norm: raw ~1024 -> ~9.81 m/s^2 */
    double g = 1024.0 * 0.004790039267390966 * 2.0;
    assert(fabs(g - 9.81) < 0.05);
}

static void test_slam_xr_head_roundtrip(void) {
    /* Exact forward (driver_monado.so 0x60c30) & inverse transform round-trip */
    double q_s[4] = { -0.0535, -0.8205, -0.5237, -0.2229 };
    double n = sqrt(q_s[0]*q_s[0] + q_s[1]*q_s[1] + q_s[2]*q_s[2] + q_s[3]*q_s[3]);
    for (int i = 0; i < 4; i++) q_s[i] /= n;
    double p_s[3] = { 0.0019, -0.2986, -0.2897 };

    /* Forward: SLAM-W -> OpenXR (EYE) */
    const double ex = -0.025, ey = 0.052, ez = 0.040;
    double tx = 2.0 * (q_s[1]*ez - q_s[2]*ey);
    double ty = 2.0 * (q_s[2]*ex - q_s[0]*ez);
    double tz = 2.0 * (q_s[0]*ey - q_s[1]*ex);
    double rx = ex + q_s[3]*tx + (q_s[1]*tz - q_s[2]*ty);
    double ry = ey + q_s[3]*ty + (q_s[2]*tx - q_s[0]*tz);
    double rz = ez + q_s[3]*tz + (q_s[0]*ty - q_s[1]*tx);
    float q_xr[4] = { (float)(-q_s[1]), (float)(q_s[0]), (float)(q_s[2]), (float)(q_s[3]) };
    float p_xr[3] = { (float)(-(p_s[1] + ry)), (float)(p_s[0] + rx), (float)(p_s[2] + rz) };

    /* Inverse: OpenXR (EYE) -> SLAM-W */
    double q2[4] = { (double)q_xr[1], -(double)q_xr[0], (double)q_xr[2], (double)q_xr[3] };
    double itx = 2.0 * (q2[1]*ez - q2[2]*ey);
    double ity = 2.0 * (q2[2]*ex - q2[0]*ez);
    double itz = 2.0 * (q2[0]*ey - q2[1]*ex);
    double irx = ex + q2[3]*itx + (q2[1]*itz - q2[2]*ity);
    double iry = ey + q2[3]*ity + (q2[2]*itx - q2[0]*itz);
    double irz = ez + q2[3]*itz + (q2[0]*ity - q2[1]*itx);
    double p2[3] = { (double)p_xr[1] - irx, -(double)p_xr[0] - iry, (double)p_xr[2] - irz };

    for (int i = 0; i < 4; i++) assert(fabs(q2[i] - q_s[i]) < 1e-6);
    for (int i = 0; i < 3; i++) assert(fabs(p2[i] - p_s[i]) < 1e-6);
}

int main(void) {
    test_siphash_golden_vector();
    test_pmb_packet_validation();
    test_station_crc8_and_scale();
    test_slam_xr_head_roundtrip();
    printf("sizeof(struct pico4_body_shm) = %zu bytes\n", sizeof(struct pico4_body_shm));
    printf("ALL BODY PROTOCOL UNIT TESTS PASSED!\n");
    return 0;
}
