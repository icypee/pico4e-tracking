/*
 * Shared-memory ABI between the driver_monado tracker tap and pico4e-bodyd.
 * Plain C with fixed-size types so the exact same header builds against both
 * host glibc (driver_monado proxy + daemon) and Bionic (Swift 2.0 worker).
 */
#ifndef PICO4_SWIFT_SHM_H
#define PICO4_SWIFT_SHM_H

#include <stdint.h>

#define PICO4_SWIFT_SHM_PATH   "/dev/shm/pico4-swift.mmap"
#define PICO4_SWIFT_SHM_MAGIC  0x3154464957533450ULL /* "P4SWIFT1" */
#define PICO4_SWIFT_SHM_VER    2u

#define PICO4_SWIFT_BLE_RING   2048u /* power of two */
#define PICO4_SWIFT_IMU_RING   512u  /* power of two */
#define PICO4_SWIFT_SPI_RING   256u  /* power of two */
#define PICO4_SWIFT_LED_SLOTS  4u    /* power of two (handles 8.33Hz muxed burst without drops) */
#define PICO4_SWIFT_LED_W      640u
#define PICO4_SWIFT_LED_H      480u
#define PICO4_SWIFT_LED_PIXELS (PICO4_SWIFT_LED_W * PICO4_SWIFT_LED_H)
#define PICO4_SWIFT_MAX_TRACKERS 3u  /* ble_mcu device IDs 3, 4, 5 */

/* Raw 200-byte ble_mcu packet captured directly from driver_monado */
struct pico4_swift_ble_pkt {
    int64_t  arrival_ns;       /* CLOCK_MONOTONIC at capture */
    uint64_t qtimer_ticks;     /* cntvct_el0 (19.2 MHz) at capture */
    uint16_t raw_len;
    uint16_t flags;
    uint32_t seq;
    uint8_t  raw[200];
};

/* Calibrated controller SI IMU sample from pico4::ctrack::Tracker::add_imu
 * (or hand == -1 for 500 Hz unpredicted head_slam samples from pico4_slam_get_head_pose) */
struct pico4_swift_ctrl_imu {
    int64_t  t_ns;
    int32_t  hand;             /* 0=left, 1=right, -1=synthetic head_slam */
    uint32_t has_head;
    double   gyro[3];          /* rad/s, raw sensor axes */
    double   accel[3];         /* m/s^2, raw sensor axes */
    double   temperature;
    double   head_q[4];        /* x, y, z, w in SLAM W (+x up) */
    double   head_t[3];        /* metres in SLAM W */
    double   head_lin_vel[3];  /* m/s in SLAM W (+x up) */
    double   head_ang_vel[3];  /* rad/s in SLAM W (+x up) */
    uint32_t has_head_vel;
    uint32_t pad0;
};

/* 4-camera short-exposure IR LED frame set from pico4::ctrack::Tracker::process_frame */
struct pico4_swift_led_slot {
    uint64_t seq;              /* even=stable, odd=writing (seqlock) */
    int64_t  t_ns;             /* CLOCK_MONOTONIC exposure time */
    double   head_q[4];        /* x, y, z, w in SLAM W (+x up) */
    double   head_t[3];        /* metres in SLAM W */
    int32_t  width[4];
    int32_t  height[4];
    int32_t  stride[4];
    uint8_t  tracker_id;       /* (row0[81] >> 2) & 0xF: 0=none/ctrl, 1..3=tracker 0..2 */
    uint8_t  frame_type;       /* (row0[82] >> 2) & 0xF: 2=short-exposure IR LED */
    uint8_t  raw81;            /* full (row0[81] >> 2) byte for diagnostics */
    uint8_t  raw82;            /* full (row0[82] >> 2) byte for diagnostics */
    uint16_t linecnt;          /* OV7251 exposure line count from row0[6..7] */
    uint16_t gain;             /* OV7251 gain from row0[4] */
    uint32_t meta_valid;       /* 1 if matched from pico4_cam_next row 0 */
    uint32_t meta_pad;
    uint8_t  pixels[4][PICO4_SWIFT_LED_PIXELS];
};

/* Tracker connection frame (A5 02 03/04/05) observed on spidev0.0 */
struct pico4_swift_tracker_conn {
    uint32_t seq;              /* bumped on every connect/disconnect */
    uint32_t connected;        /* 1=connected, 0=disconnected */
    int64_t  last_event_ns;
    uint8_t  connect_frame[40];/* raw 40-byte A5 02 frame */
};

/* Latest OpenXR head pose from pico4_slam_get_head_pose (Y-up world) */
struct pico4_swift_head_xr {
    uint64_t seq;              /* seqlock: odd=writing, even=stable */
    int64_t  at_ns;
    float    ori[4];           /* x, y, z, w */
    float    pos[3];           /* x, y, z metres */
    float    lin_vel[3];       /* m/s in OpenXR world */
    float    ang_vel[3];       /* rad/s in OpenXR world */
    uint32_t valid;
    uint32_t has_vel;
};

/* Safe allowlisted SPI command/reply mailbox (injected only during idle polls) */
struct pico4_swift_spi_mailbox {
    uint32_t req_seq;          /* reader writes tx + expect, then bumps req_seq */
    uint32_t ack_seq;          /* tap writes rx + status, then sets ack_seq = req_seq */
    uint8_t  tx[40];           /* complete 40-byte station frame (CRC validated by tap) */
    uint8_t  expect_target;    /* expected BB reply byte 1 (e.g. 0x01 or 0x04..0x06) */
    uint8_t  expect_cmd;       /* expected BB reply byte 2 (e.g. 0x02, 0x22, 0x30) */
    uint8_t  expect_sub;       /* optional byte 3 filter if expect_sub_mask != 0 */
    uint8_t  expect_sub_mask;  /* 0=ignore byte 3, 1=require rx[3]==expect_sub (or FF/EE) */
    int32_t  status;           /* 0=ok, -1=rejected, -2=timeout */
    uint8_t  rx[40];           /* raw 40-byte BB reply */
};

/*
 * Parsed Swift 2.0 tracker IMU + quaternion record from ble_mcu (IDs 3, 4, 5).
 * Layout verified from stock libpvrtrackingservice.so SlpiDataParser::trackerDataParserV2.
 */
struct pico4_swift_tracker_sample {
    int      tracker_idx;      /* 0, 1, 2 (ble_mcu dev_id 3, 4, 5) */
    uint8_t  rec_type;
    uint8_t  status0;          /* data[24] */
    uint8_t  status1;          /* data[25] */
    uint8_t  status2;          /* data[26] */
    uint32_t offset_us;
    uint64_t station_time_us;
    int16_t  gyro_raw[3];      /* data[0..5] */
    int16_t  accel_raw[3];     /* data[6..11] */
    uint16_t aux_u16[3];       /* data[12..17] */
    float    quat[4];          /* data[27..42] when payload >= 43 bytes */
    uint8_t  has_quat;
    uint8_t  data_len;
    uint8_t  raw_data[48];
};

/* Non-duplicate 40-byte station SPI RX frame (A5 notifications + BB replies) */
struct pico4_swift_spi_rx {
    int64_t  rx_ns;
    uint8_t  frame[40];
};

struct pico4_swift_shm {
    uint64_t magic;
    uint32_t version;
    uint32_t generation;
    int32_t  tap_pid;
    uint32_t hooks_installed;  /* bitmask: 1=blemcu, 2=proc_frame, 4=add_imu, 8=head_xr, 16=ioctl, 32=cam_next, 64=ctrack_push */

    int64_t  tap_heartbeat_ns;
    int64_t  qtimer_offset_ns; /* CLOCK_MONOTONIC - qtimer_ns */

    /* Diagnostics counters */
    uint64_t blemcu_pkts_total;
    uint64_t blemcu_tracker_recs[PICO4_SWIFT_MAX_TRACKERS];
    uint64_t blemcu_ctrl_recs[2];
    uint64_t led_frames_total;
    uint64_t cam_next_led_frames;
    uint64_t led_tid_counts[8]; /* histogram of tracker_id (row0[81]>>2 & 0xF) */
    uint64_t ctrl_imu_total;
    uint64_t spi_frames_seen;
    uint64_t spi_cmds_injected;

    /* Ring write indices (monotonic, mod ring size) */
    uint64_t ble_written;
    uint64_t ctrl_imu_written;
    uint64_t led_written;
    uint64_t spi_rx_written;

    struct pico4_swift_head_xr      head_xr;     /* latest display-predicted OpenXR head pose */
    struct pico4_swift_head_xr      head_unpred; /* 500 Hz unpredicted 'now' OpenXR head pose */
    struct pico4_swift_tracker_conn trackers[PICO4_SWIFT_MAX_TRACKERS];
    struct pico4_swift_spi_mailbox  spi;

    struct pico4_swift_spi_rx   spi_rx_ring[PICO4_SWIFT_SPI_RING];
    struct pico4_swift_ble_pkt  ble_ring[PICO4_SWIFT_BLE_RING];
    struct pico4_swift_ctrl_imu ctrl_imu_ring[PICO4_SWIFT_IMU_RING];
    struct pico4_swift_led_slot led_slots[PICO4_SWIFT_LED_SLOTS];
};

#endif /* PICO4_SWIFT_SHM_H */
