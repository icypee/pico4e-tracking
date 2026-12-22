/*
 * PICO-Motion-Bridge v3 LAN UDP protocol + station SPI CRC-8 helpers.
 * Wire-compatible with 7485qw/PICO-Motion-Bridge (MIT license):
 *   UDP port 47982, 592-byte PSLTKR03 packet + SipHash-2-4 tag.
 */
#ifndef PICO4_BODY_PROTOCOL_H
#define PICO4_BODY_PROTOCOL_H

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define PMB_DEFAULT_PORT      47982u
#define PMB_ROLE_COUNT        14u
#define PMB_ROLE_MASK         ((1u << PMB_ROLE_COUNT) - 1u)
#define PMB_MAX_PHYSICAL      6u
#define PMB_OBJECT_COUNT      3u

#define PMB_LAN_MAGIC         0x3330524B544C5350ULL /* "PSLTKR03" */
#define PMB_LAN_ACK_MAGIC     0x33304B43414C5350ULL /* "PSLACK03" */

/* Public integrity seed used by PICO-Motion-Bridge LAN mode (not a credential) */
static const uint8_t PMB_LAN_KEY[16] = {
    'P','I','C','O','-','L','A','N','-','T','R','A','C','K','0','3'
};

enum pmb_status {
    PMB_STATUS_SEARCHING             = 0,
    PMB_STATUS_EXTENSION_UNAVAILABLE = 1,
    PMB_STATUS_TRACKER_ERROR         = 2,
    PMB_STATUS_CALIBRATE             = 3,
    PMB_STATUS_TRACKING              = 4,
    PMB_STATUS_PAUSED                = 5,
    PMB_STATUS_BODY_LOST             = 6,
    PMB_STATUS_OBJECT_WAITING        = 7,
    PMB_STATUS_OBJECT_TRACKING       = 8,
    PMB_STATUS_OBJECT_UNAVAILABLE    = 9,
};

/* XrBodyJointBD index for each of the 14 protocol joint slots */
static const uint32_t PMB_ROLE_JOINTS[PMB_ROLE_COUNT] = {
    0u,  /* 0:  waist */
    10u, /* 1:  left_foot */
    11u, /* 2:  right_foot */
    4u,  /* 3:  left_knee */
    5u,  /* 4:  right_knee */
    18u, /* 5:  left_elbow */
    19u, /* 6:  right_elbow */
    9u,  /* 7:  chest */
    7u,  /* 8:  left_ankle */
    8u,  /* 9:  right_ankle */
    16u, /* 10: left_shoulder */
    17u, /* 11: right_shoulder */
    20u, /* 12: left_wrist */
    21u, /* 13: right_wrist */
};

struct pmb_vec {
    float x, y, z;
};

struct pmb_quat {
    float x, y, z, w;
};

struct pmb_pose {
    struct pmb_vec  p;
    struct pmb_quat q;
};
_Static_assert(sizeof(struct pmb_pose) == 28, "pmb_pose size");

struct pmb_packet {
    uint64_t        signature;
    uint64_t        streamId;
    uint32_t        sequence;
    uint32_t        spaceEpoch;
    uint32_t        status;
    int32_t         xrResult;
    uint32_t        validMask;
    uint32_t        headValid;
    struct pmb_pose head;
    struct pmb_pose joints[PMB_ROLE_COUNT];
    uint32_t        physicalCount; /* 0 = unavailable, else actual_count + 1 */
    uint32_t        objectMask;
    int32_t         bodyMessage;   /* -1 when unavailable */
    uint64_t        objectIds[PMB_OBJECT_COUNT];
    struct pmb_pose objects[PMB_OBJECT_COUNT];
    uint32_t        reserved;
    uint64_t        tag;
};
_Static_assert(sizeof(struct pmb_packet) == 592, "pmb_packet size");

struct pmb_ack {
    uint64_t signature;
    uint64_t streamId;
    uint32_t sequence;
    uint32_t reserved;
    uint64_t tag;
};
_Static_assert(sizeof(struct pmb_ack) == 32, "pmb_ack size");

static inline uint64_t pmb_rotl64(uint64_t v, unsigned s) {
    return (v << s) | (v >> (64u - s));
}

#define PMB_SIPROUND(a, b, c, d) do { \
    (a) += (b); (b) = pmb_rotl64((b), 13u) ^ (a); (a) = pmb_rotl64((a), 32u); \
    (c) += (d); (d) = pmb_rotl64((d), 16u) ^ (c); \
    (a) += (d); (d) = pmb_rotl64((d), 21u) ^ (a); \
    (c) += (b); (b) = pmb_rotl64((b), 17u) ^ (c); (c) = pmb_rotl64((c), 32u); \
} while (0)

static inline uint64_t pmb_siphash24(const uint8_t *bytes, size_t length, const uint8_t key[16]) {
    uint64_t k0 = 0, k1 = 0;
    memcpy(&k0, key, 8);
    memcpy(&k1, key + 8, 8);

    uint64_t a = k0 ^ 0x736f6d6570736575ULL;
    uint64_t b = k1 ^ 0x646f72616e646f6dULL;
    uint64_t c = k0 ^ 0x6c7967656e657261ULL;
    uint64_t d = k1 ^ 0x7465646279746573ULL;

    size_t off = 0;
    for (; off + 8u <= length; off += 8u) {
        uint64_t word = 0;
        memcpy(&word, bytes + off, 8);
        d ^= word;
        PMB_SIPROUND(a, b, c, d);
        PMB_SIPROUND(a, b, c, d);
        a ^= word;
    }

    uint64_t last = (uint64_t)(length & 255u) << 56;
    for (size_t i = 0; off + i < length; i++) {
        last |= (uint64_t)bytes[off + i] << (8u * i);
    }
    d ^= last;
    PMB_SIPROUND(a, b, c, d);
    PMB_SIPROUND(a, b, c, d);
    a ^= last;

    c ^= 0xffULL;
    for (unsigned i = 0; i < 4u; i++) {
        PMB_SIPROUND(a, b, c, d);
    }
    return a ^ b ^ c ^ d;
}

static inline uint64_t pmb_packet_tag(const struct pmb_packet *pkt, const uint8_t key[16]) {
    return pmb_siphash24((const uint8_t *)pkt, sizeof(*pkt) - sizeof(pkt->tag), key);
}

static inline uint64_t pmb_ack_tag(const struct pmb_ack *ack, const uint8_t key[16]) {
    return pmb_siphash24((const uint8_t *)ack, sizeof(*ack) - sizeof(ack->tag), key);
}

static inline bool pmb_pose_valid(struct pmb_pose pose) {
    if (!isfinite(pose.p.x) || !isfinite(pose.p.y) || !isfinite(pose.p.z) ||
        !isfinite(pose.q.x) || !isfinite(pose.q.y) || !isfinite(pose.q.z) || !isfinite(pose.q.w)) {
        return false;
    }
    float sq = pose.q.x * pose.q.x + pose.q.y * pose.q.y +
               pose.q.z * pose.q.z + pose.q.w * pose.q.w;
    return sq > 0.8f && sq < 1.2f &&
           fabsf(pose.p.x) < 100.0f && fabsf(pose.p.y) < 100.0f && fabsf(pose.p.z) < 100.0f;
}

static inline bool pmb_packet_valid(const struct pmb_packet *pkt,
                                    const uint8_t key[16],
                                    uint64_t expected_sig) {
    if (pkt->signature != expected_sig || pkt->streamId == 0 || pkt->reserved != 0 ||
        pkt->tag != pmb_packet_tag(pkt, key) || pkt->headValid > 1u ||
        (pkt->validMask & ~PMB_ROLE_MASK) != 0u ||
        pkt->status > PMB_STATUS_OBJECT_UNAVAILABLE ||
        (pkt->headValid && !pmb_pose_valid(pkt->head)) ||
        (pkt->status != PMB_STATUS_TRACKING && pkt->validMask != 0u) ||
        pkt->physicalCount > PMB_MAX_PHYSICAL + 1u ||
        pkt->objectMask >= (1u << PMB_OBJECT_COUNT) ||
        (pkt->status != PMB_STATUS_OBJECT_TRACKING && pkt->objectMask != 0u)) {
        return false;
    }
    return true;
}

static inline uint8_t pico4_station_crc8(const uint8_t *buf, size_t len) {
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

static inline const char *pmb_status_name(uint32_t status) {
    switch (status) {
        case PMB_STATUS_SEARCHING:             return "searching";
        case PMB_STATUS_EXTENSION_UNAVAILABLE: return "unavailable";
        case PMB_STATUS_TRACKER_ERROR:         return "error";
        case PMB_STATUS_CALIBRATE:             return "calibrate";
        case PMB_STATUS_TRACKING:              return "tracking";
        case PMB_STATUS_PAUSED:                return "paused";
        case PMB_STATUS_BODY_LOST:             return "body_lost";
        default:                               return "unknown";
    }
}

/* Swift 2.0 wear-calibration role IDs (XrBodyJointBD indices returned by
 * getAlgorithmWearCalibResult: 0=Pelvis, 7=LeftAnkle, 8=RightAnkle, etc.) */
static inline const char *pico4_tracker_role_name(int32_t role) {
    switch (role) {
        case 0:  return "pelvis";
        case 4:  return "left_knee";
        case 5:  return "right_knee";
        case 7:  return "left_ankle";
        case 8:  return "right_ankle";
        case 9:  return "chest";
        case 10: return "left_foot";
        case 11: return "right_foot";
        case 18: return "left_elbow";
        case 19: return "right_elbow";
        case 20: return "left_wrist";
        case 21: return "right_wrist";
        default: return "unassigned";
    }
}

#endif /* PICO4_BODY_PROTOCOL_H */
