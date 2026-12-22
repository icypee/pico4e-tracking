/*
 * pico4e-bodyd: Host glibc daemon for PICO Motion Trackers (Swift 2.0) on SteamOS.
 *
 * Responsibilities:
 *   1. Opens /dev/shm/pico4-swift.mmap (driver_monado tap) and creates
 *      /dev/shm/pico4-body.mmap (worker IPC).
 *   2. Discovers connected Swift 2.0 trackers (SPI targets 0x04..0x06), polls
 *      battery every 5s, unlocks 200 Hz IMU+optical streaming via safe allowlisted
 *      SPI mailbox commands (AA 01 2B + AA 01 22), and syncs tracker calibration
 *      status LEDs (AA 04/05/06 13).
 *   3. Spawns & supervises the Bionic Swift 2.0 worker via /var/lib/pico4e/pico4e-body-launch.
 *   4. Streams 14-joint PICO-Motion-Bridge v3 LAN UDP packets (592B PSLTKR03 +
 *      SipHash-2-4) to the PC on UDP :47982.
 *   5. Serves a local HTTP JSON API on 127.0.0.1:8181 for calibration & status UI.
 */
#define _GNU_SOURCE
#include "pico4_swift_shm.h"
#include "pico4_body_shm.h"
#include "jump_fix.h"
#include "sit_fix.h"
#include "body_read.h"
#include "restart_fix.h"
#include "steamlink_peer.h"
#include "pico4_body_protocol.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <netinet/in.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#define LAUNCHER_PATH     "/var/lib/pico4e/pico4e-body-launch"
#define WORKER_CHROOT_BIN "/swift/bin/pico4e-body-worker"
#define CONFIG_PATH       "/var/lib/pico4e/body-config.json"
#define HTTP_PORT         8181

struct body_config {
    float    height_cm;
    int32_t  pelvis_mode;   /* 0=back waist (behind), 1=front waist (default) */
    int32_t  coord_mode;    /* 0=global_raw, 1=global_slamw_to_xr, 2=local_raw */
    int32_t  sit_fix;       /* 0..100 %: straighten the waist while sitting */
    int32_t  udp_enabled;
    uint16_t udp_port;
    char     pc_ip[64];
};

struct tracker_state {
    bool     connected;
    bool     unlocked;
    bool     calib_factory;
    int      battery_pct;    /* -1 if unknown */
    int      charging;       /* -1 unknown, 0 no, 1 yes */
    uint64_t last_ble_recs;
    int64_t  last_ble_seen_ns;
    double   imu_hz;
    uint64_t prev_imu_fed;
    uint8_t  last_bat_rx[8];
    uint8_t  last_info_rx[16];
    float    calib_floats[96];
};

static volatile sig_atomic_t g_stop = 0;
static struct pico4_swift_shm *g_swift = NULL;
static struct pico4_body_shm  *g_body  = NULL;
static struct body_config g_cfg = {
    .height_cm   = 170.0f,
    .pelvis_mode = 1, /* Swift 2.0: 1=front waist, 0=back waist (flips 180 deg) */
    .coord_mode  = 0,
    .sit_fix     = 100,
    .udp_enabled = 1,
    .udp_port    = PMB_DEFAULT_PORT,
    .pc_ip       = "auto", /* the PC Steam Link is connected to; or a fixed IPv4 address */
};
static struct tracker_state g_tr[PICO4_BODY_MAX_TRACKERS];
static pid_t g_worker_pid = -1;
static int64_t g_worker_next_spawn_ns = 0;

/* UDP state */
static int g_udp_fd = -1;
static uint32_t g_pc_addr = 0; /* where poses go (s_addr), 0 = nowhere yet; main loop writes, sender reads */
static uint64_t g_stream_id = 0;
static uint32_t g_udp_seq = 0;
static uint32_t g_space_epoch = 1;
static uint32_t g_last_calib_res_seq = 0;
static int32_t  g_last_pushed_cali_led = -1;
static uint64_t g_udp_pkts_sent = 0;
static int64_t  g_last_ack_ns = 0;
static uint32_t g_last_status = PMB_STATUS_SEARCHING;
static double   g_bones_hz = 0.0;
static uint64_t g_prev_bones_cb = 0;
static int64_t  g_last_rate_ns = 0;

static void on_sig(int sig) {
    (void)sig;
    g_stop = 1;
}

static int64_t mono_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + (int64_t)ts.tv_nsec;
}

/* ---- Persistent JSON config (/var/lib/pico4e/body-config.json) ---- */
static void load_config(void) {
    FILE *f = fopen(CONFIG_PATH, "r");
    if (!f) return;
    char buf[2048];
    size_t n = fread(buf, 1, sizeof(buf) - 1, f);
    fclose(f);
    buf[n] = '\0';

    const char *p;
    if ((p = strstr(buf, "\"height_cm\"")) != NULL) {
        const char *c = strchr(p, ':');
        if (c) {
            float v = strtof(c + 1, NULL);
            if (v >= 100.0f && v <= 230.0f) g_cfg.height_cm = v;
        }
    }
    if ((p = strstr(buf, "\"pelvis_mode\"")) != NULL) {
        const char *c = strchr(p, ':');
        if (c) {
            long v = strtol(c + 1, NULL, 10);
            if (v == 0 || v == 1) g_cfg.pelvis_mode = (int32_t)v;
        }
    }
    if ((p = strstr(buf, "\"coord_mode\"")) != NULL) {
        const char *c = strchr(p, ':');
        if (c) {
            long v = strtol(c + 1, NULL, 10);
            if (v >= 0 && v <= 3) g_cfg.coord_mode = (int32_t)v;
        }
    }
    if ((p = strstr(buf, "\"sit_fix\"")) != NULL) {
        const char *c = strchr(p, ':');
        if (c) {
            long v = strtol(c + 1, NULL, 10);
            if (v >= 0 && v <= 100) g_cfg.sit_fix = (int32_t)v;
        }
    }
    if ((p = strstr(buf, "\"udp_enabled\"")) != NULL) {
        const char *c = strchr(p, ':');
        if (c) {
            if (strstr(c, "false") == c + 1 || strstr(c, " false") == c + 1) g_cfg.udp_enabled = 0;
            else if (strstr(c, "true") == c + 1 || strstr(c, " true") == c + 1) g_cfg.udp_enabled = 1;
            else g_cfg.udp_enabled = (int32_t)(strtol(c + 1, NULL, 10) != 0);
        }
    }
    if ((p = strstr(buf, "\"udp_port\"")) != NULL) {
        const char *c = strchr(p, ':');
        if (c) {
            long v = strtol(c + 1, NULL, 10);
            if (v >= 1024 && v <= 65535) g_cfg.udp_port = (uint16_t)v;
        }
    }
    if ((p = strstr(buf, "\"pc_ip\"")) != NULL) {
        const char *c = strchr(p, ':');
        if (c) {
            const char *q1 = strchr(c, '"');
            if (q1) {
                const char *q2 = strchr(q1 + 1, '"');
                if (q2 && q2 > q1 + 1 && (size_t)(q2 - q1 - 1) < sizeof(g_cfg.pc_ip)) {
                    size_t len = (size_t)(q2 - q1 - 1);
                    memcpy(g_cfg.pc_ip, q1 + 1, len);
                    g_cfg.pc_ip[len] = '\0';
                }
            }
        }
    }
}

static void save_config(void) {
    char tmp[128];
    snprintf(tmp, sizeof(tmp), "%s.tmp", CONFIG_PATH);
    FILE *f = fopen(tmp, "w");
    if (!f) return;
    fprintf(f,
            "{\n"
            "  \"height_cm\": %.1f,\n"
            "  \"pelvis_mode\": %d,\n"
            "  \"coord_mode\": %d,\n"
            "  \"sit_fix\": %d,\n"
            "  \"udp_enabled\": %d,\n"
            "  \"udp_port\": %u,\n"
            "  \"pc_ip\": \"%s\"\n"
            "}\n",
            (double)g_cfg.height_cm,
            g_cfg.pelvis_mode,
            g_cfg.coord_mode,
            g_cfg.sit_fix,
            g_cfg.udp_enabled,
            (unsigned)g_cfg.udp_port,
            g_cfg.pc_ip);
    /* On disk before it replaces the old file, so a full disk or a power cut cannot leave it empty. */
    bool ok = fflush(f) == 0 && fsync(fileno(f)) == 0;
    if (fclose(f) != 0) ok = false;
    if (!ok || rename(tmp, CONFIG_PATH) != 0) {
        fprintf(stderr, "[bodyd] could not save %s: %s\n", CONFIG_PATH, strerror(errno));
        (void)unlink(tmp);
    }
}

/* ---- Safe station SPI mailbox helper ---- */
static int spi_send_cmd(uint8_t target, uint8_t cmd,
                        const uint8_t *payload, size_t payload_len,
                        uint8_t expect_sub, uint8_t expect_sub_mask,
                        uint8_t rx_out[40], int wait_ms) {
    if (!g_swift || payload_len > 36u) return -3;

    uint8_t tx[40];
    memset(tx, 0, sizeof(tx));
    tx[0] = 0xAA;
    tx[1] = target;
    tx[2] = cmd;
    if (payload && payload_len > 0) {
        memcpy(tx + 3, payload, payload_len);
    }
    tx[39] = pico4_station_crc8(tx, 39);

    /* Ensure any previous mailbox request has settled */
    uint32_t prev_req = __atomic_load_n(&g_swift->spi.req_seq, __ATOMIC_ACQUIRE);
    int64_t wait_prev_dl = mono_ns() + 1200000000LL;
    while (__atomic_load_n(&g_swift->spi.ack_seq, __ATOMIC_ACQUIRE) != prev_req) {
        if (mono_ns() > wait_prev_dl || g_stop) return -4;
        usleep(5000);
    }

    memcpy(g_swift->spi.tx, tx, 40);
    g_swift->spi.expect_target   = target;
    g_swift->spi.expect_cmd      = cmd;
    g_swift->spi.expect_sub      = expect_sub;
    g_swift->spi.expect_sub_mask = expect_sub_mask;
    g_swift->spi.status          = 0;

    uint32_t next_seq = prev_req + 1u;
    __atomic_store_n(&g_swift->spi.req_seq, next_seq, __ATOMIC_RELEASE);

    int64_t deadline = mono_ns() + (int64_t)wait_ms * 1000000LL;
    while (__atomic_load_n(&g_swift->spi.ack_seq, __ATOMIC_ACQUIRE) != next_seq) {
        if (mono_ns() > deadline || g_stop) {
            return -2;
        }
        usleep(2000);
    }

    int st = g_swift->spi.status;
    if (st == 0 && rx_out != NULL) {
        memcpy(rx_out, g_swift->spi.rx, 40);
    }
    return st;
}

static uint8_t connected_tracker_mask(void) {
    uint8_t m = 0;
    for (uint32_t t = 0; t < PICO4_BODY_MAX_TRACKERS; t++) {
        if (g_tr[t].connected) m |= (uint8_t)(0x04u << t);
    }
    return m;
}

static int connected_tracker_count(void) {
    int c = 0;
    for (uint32_t t = 0; t < PICO4_BODY_MAX_TRACKERS; t++) {
        if (g_tr[t].connected) c++;
    }
    return c;
}

/* Station SetTrackerWorkMode: AA 01 22 00 <tid 1..3> 00 07 <irled>
 * Verified in station + tracker FW:
 *   p22[0] = 0x00 (SET), p22[1] = tid (1..3),
 *   p22[2] = radio_interval (0x00 = full rate),
 *   p22[3] = imu_mode (0x07 = 200 Hz),
 *   p22[4] = irled (0x01 = forced OFF, 0x02 = ON synchronized to FSIN) */
static void set_trackers_work_mode(uint8_t mask, uint8_t irled) {
    uint8_t rx[40];
    for (uint32_t t = 0; t < PICO4_BODY_MAX_TRACKERS; t++) {
        if (!(mask & (0x04u << t))) continue;
        uint8_t p22[5] = { 0x00, (uint8_t)(t + 1u), 0x00, 0x07, irled };
        memset(rx, 0, sizeof(rx));
        int rc = spi_send_cmd(0x01, 0x22, p22, 5, 0, 0, rx, 500);
        fprintf(stderr, "[bodyd] SPI SetTrackerWorkMode(tr%u, 200Hz, irled=%u) rc=%d rx=%02x %02x %02x %02x %02x %02x\n",
                t, (unsigned)irled, rc, rx[0], rx[1], rx[2], rx[3], rx[4], rx[5]);
        g_tr[t].unlocked = true;
    }
}

/* Unlock 200 Hz raw IMU+quat streaming & 200 Hz optical+IMU work mode (IR LEDs ON) */
static void unlock_trackers_200hz(uint8_t mask) {
    if (mask == 0) return;

    /* 1. Station _SetCaliSuccess: AA 01 2B <mask> 01 (fire-and-forget; tap times out after 1s) */
    uint8_t p2b[2] = { mask, 0x01 };
    uint8_t rx[40];
    int rc = spi_send_cmd(0x01, 0x2B, p2b, 2, 0, 0, rx, 1300);
    fprintf(stderr, "[bodyd] SPI _SetCaliSuccess(mask=0x%02x) rc=%d\n", mask, rc);

    /* 2. Station SetTrackerWorkMode: 200 Hz IMU + IR LEDs ON (0x02) */
    set_trackers_work_mode(mask, 0x02);
}

static void set_trackers_cali_led(int state) {
    uint8_t rx[40];
    uint8_t st = state ? 1u : 0u;
    for (uint32_t t = 0; t < PICO4_BODY_MAX_TRACKERS; t++) {
        if (!g_tr[t].connected) continue;
        int rc = spi_send_cmd((uint8_t)(0x04u + t), 0x13, &st, 1, 0, 0, rx, 600);
        fprintf(stderr, "[bodyd] SPI SetTrackerCaliState(tr%u, %u) rc=%d\n", t, (unsigned)st, rc);
    }
}

/* Nominal Swift 2.0 8-LED geometry (metres) used only if SPI flash read fails. */
static const float DEFAULT_SWIFT2_LEDS[24] = {
     0.007185f,  0.016112f, -0.009228f,
    -0.004932f,  0.013506f, -0.004494f,
    -0.009582f, -0.001354f, -0.009682f,
    -0.003747f, -0.014394f, -0.009466f,
     0.010062f, -0.018156f, -0.009433f,
     0.021951f, -0.013368f, -0.004783f,
     0.024659f, -0.001043f, -0.009101f,
     0.019208f,  0.013546f, -0.004384f,
};

static void fill_default_tracker_calib(float out[96], bool high_range) {
    memset(out, 0, sizeof(float) * 96u);
    out[0] = 1.0f; /* imu_valid */
    /* Gyro 3x3 identity + zero bias [1..12] */
    out[1] = 1.0f; out[5] = 1.0f; out[9] = 1.0f;
    /* Accel 3x3 identity + zero bias [13..24] */
    out[13] = 1.0f; out[17] = 1.0f; out[21] = 1.0f;
    out[25] = 1.0f; /* led_valid */
    memcpy(&out[26], DEFAULT_SWIFT2_LEDS, sizeof(DEFAULT_SWIFT2_LEDS));
    out[86] = 1.0f; /* mag_valid */
    out[90] = 1.0f; /* mag identity [0,0,0,1,0,0,0] at [87..93] */
    out[94] = high_range ? 8000.0f : 4000.0f;
    out[95] = high_range ? 64.0f   : 32.0f;
}

/* Read per-tracker factory IMU + 8-LED + mag calibration over SPI cmd 0x02.
 * Produces the exact 96-float array expected by Swift 2.0's
 * alg_controller_init_calibPara_tracker_with_sn (matches stock
 * pvr::CalibrationData::GetCalibrationFromStation + updateTrackerCalib). */
static bool fetch_tracker_factory_calib(uint32_t t, bool high_range) {
    if (t >= PICO4_BODY_MAX_TRACKERS) return false;
    uint8_t target = (uint8_t)(0x04u + t);

    float buf[96];
    fill_default_tracker_calib(buf, high_range);

    /* Pages 1..3 = 24 IMU floats ([1..24]); pages 4..6 = 24 LED floats ([26..49]);
     * page 12 = 7 mag floats ([87..93]). Pages 7..11 are zero on 8-LED Swift 2.0. */
    static const uint8_t pages[7] = { 1, 2, 3, 4, 5, 6, 12 };
    uint8_t rx[40];

    for (size_t i = 0; i < sizeof(pages); i++) {
        uint8_t pg = pages[i];
        int rc = -2;
        for (int retry = 0; retry < 6 && !g_stop; retry++) {
            memset(rx, 0, sizeof(rx));
            rc = spi_send_cmd(target, 0x02, &pg, 1, pg, 1, rx, 500);
            if (rc == 0 && rx[3] == 0xFF) {
                usleep(50000);
                continue;
            }
            break;
        }
        if (rc != 0 || rx[3] != pg) {
            if (pg == 12) {
                /* Mag page is optional; keep identity [0,0,0,1,0,0,0] */
                continue;
            }
            fprintf(stderr, "[bodyd] tr%u factory calib page %u failed (rc=%d rx3=0x%02x)\n",
                    t, (unsigned)pg, rc, rx[3]);
            return false;
        }

        if (pg >= 1 && pg <= 3) {
            memcpy(&buf[1 + (pg - 1) * 8], rx + 4, 32);
        } else if (pg >= 4 && pg <= 6) {
            memcpy(&buf[26 + (pg - 4) * 8], rx + 4, 32);
        } else if (pg == 12) {
            float mag[7];
            memcpy(mag, rx + 4, 28);
            bool mag_ok = true;
            for (int k = 0; k < 7; k++) {
                if (!isfinite(mag[k]) || fabsf(mag[k]) > 100.0f) { mag_ok = false; break; }
            }
            if (mag_ok) {
                memcpy(&buf[87], mag, sizeof(mag));
            }
        }
    }

    /* Sanity-check IMU [1..24] and LED [26..49] against Swift 2.0 validation bounds */
    if (!isfinite(buf[1]) || fabsf(buf[1]) < 0.5f ||
        !isfinite(buf[13]) || fabsf(buf[13]) < 0.5f) {
        fprintf(stderr, "[bodyd] tr%u factory calib rejected: invalid diag (%.4f, %.4f)\n",
                t, (double)buf[1], (double)buf[13]);
        return false;
    }
    for (int k = 1; k <= 24; k++) {
        if (!isfinite(buf[k]) || fabsf(buf[k]) > 2.0f) {
            fprintf(stderr, "[bodyd] tr%u factory calib rejected: imu[%d]=%.5f\n",
                    t, k, (double)buf[k]);
            return false;
        }
    }
    for (int k = 26; k <= 49; k++) {
        if (!isfinite(buf[k]) || fabsf(buf[k]) > 1.0f) {
            fprintf(stderr, "[bodyd] tr%u factory calib rejected: led[%d]=%.5f\n",
                    t, k - 26, (double)buf[k]);
            return false;
        }
    }

    memcpy(g_tr[t].calib_floats, buf, sizeof(buf));
    g_tr[t].calib_factory = true;
    fprintf(stderr,
            "[bodyd] tr%u factory calib loaded: gyro_bias=(%.5f,%.5f,%.5f) "
            "accel_bias=(%.5f,%.5f,%.5f) led0=(%.4f,%.4f,%.4f)\n",
            t,
            (double)buf[10], (double)buf[11], (double)buf[12],
            (double)buf[22], (double)buf[23], (double)buf[24],
            (double)buf[26], (double)buf[27], (double)buf[28]);
    return true;
}

static void push_body_config(void) {
    if (!g_body) return;
    g_body->human_height_cm = g_cfg.height_cm;
    g_body->pelvis_mode     = g_cfg.pelvis_mode;
    g_body->swift_mode      = 1;
    g_body->tracker_mode    = 3; /* 200Hz */
    for (uint32_t t = 0; t < PICO4_BODY_MAX_TRACKERS; t++) {
        g_body->trackers[t].active     = g_tr[t].connected ? 1u : 0u;
        g_body->trackers[t].range_flag = 1u; /* 2024 Swift 2.0 FW 189: 2x high range (+/-4000dps, +/-32g) */
        snprintf(g_body->trackers[t].sn, PICO4_BODY_SN_MAX, "PICO_TRK_%u", t);
        if (g_tr[t].calib_factory) {
            g_body->trackers[t].calib_valid = 2u; /* real per-tracker factory SPI calib */
            g_body->trackers[t].calib_count = 96u;
            memcpy(g_body->trackers[t].calib_floats, g_tr[t].calib_floats, sizeof(float) * 96u);
        } else {
            g_body->trackers[t].calib_valid = 1u; /* clean zero-bias fallback */
            g_body->trackers[t].calib_count = 96u;
            fill_default_tracker_calib(g_body->trackers[t].calib_floats, true);
        }
    }
    __atomic_fetch_add(&g_body->config_seq, 1u, __ATOMIC_RELEASE);
}

static void send_calib_cmd(int32_t cmd) {
    if (!g_body) return;
    g_body->calib_cmd = cmd;
    __atomic_fetch_add(&g_body->calib_cmd_seq, 1u, __ATOMIC_RELEASE);
}

/* Poll battery + connection status for all 3 tracker slots */
static void poll_trackers_spi(bool initial) {
    int64_t now = mono_ns();
    bool any_changed = false;
    uint8_t need_unlock_mask = 0;

    for (uint32_t t = 0; t < PICO4_BODY_MAX_TRACKERS; t++) {
        /* Observe live ble_mcu activity */
        uint64_t recs = __atomic_load_n(&g_swift->blemcu_tracker_recs[t], __ATOMIC_RELAXED);
        if (recs != g_tr[t].last_ble_recs) { /* also when SteamVR restarted and it began at 0 again */
            g_tr[t].last_ble_recs = recs;
            g_tr[t].last_ble_seen_ns = now;
        }
        bool ble_recent = (g_tr[t].last_ble_seen_ns > 0 &&
                           (now - g_tr[t].last_ble_seen_ns) < 4000000000LL);
        bool a5_conn = (g_swift->trackers[t].connected != 0);

        /* Poll battery via AA 04/05/06 12 */
        uint8_t rx[40];
        memset(rx, 0, sizeof(rx));
        int rc = spi_send_cmd((uint8_t)(0x04u + t), 0x12, NULL, 0, 0, 0, rx, 450);
        bool spi_ok = (rc == 0 && rx[0] == 0xBB && rx[1] == (uint8_t)(0x04u + t) && rx[2] == 0x12);
        if (spi_ok) {
            memcpy(g_tr[t].last_bat_rx, rx + 3, 8);
            /* Verified live BB 04/05/06 12 format:
             *   rx[3]    = 0x00 (status ok)
             *   rx[4]    = charging flag (0=discharging, 1=charging)
             *   rx[5]    = coarse battery level bar (0..5)
             *   rx[6..7] = big-endian battery voltage in mV (e.g. 0x0e9e = 3742 mV) */
            if (rx[3] == 0x00) {
                g_tr[t].charging = (rx[4] != 0) ? 1 : 0;
                int mv = ((int)rx[6] << 8) | (int)rx[7];
                if (mv >= 2800 && mv <= 4500) {
                    /* Smooth piecewise 1S Li-ion voltage -> percentage curve */
                    static const int v_pts[7] = { 3400, 3620, 3720, 3800, 3900, 4050, 4180 };
                    static const int p_pts[7] = {    0,   10,   28,   45,   65,   88,  100 };
                    int pct = 100;
                    if (mv <= v_pts[0]) {
                        pct = 0;
                    } else if (mv < v_pts[6]) {
                        for (int k = 0; k < 6; k++) {
                            if (mv <= v_pts[k + 1]) {
                                pct = p_pts[k] + (mv - v_pts[k]) * (p_pts[k + 1] - p_pts[k]) /
                                                 (v_pts[k + 1] - v_pts[k]);
                                break;
                            }
                        }
                    }
                    g_tr[t].battery_pct = pct;
                } else if (rx[5] <= 5) {
                    g_tr[t].battery_pct = (int)rx[5] * 20;
                }
            }
            if (initial) {
                fprintf(stderr, "[bodyd] tr%u battery BB: %02x %02x %02x %02x %02x (mv=%d pct=%d chg=%d)\n",
                        t, rx[3], rx[4], rx[5], rx[6], rx[7],
                        ((int)rx[6] << 8) | (int)rx[7],
                        g_tr[t].battery_pct, g_tr[t].charging);
            }
        }

        bool now_conn = spi_ok || ble_recent || a5_conn;
        if (now_conn != g_tr[t].connected) {
            g_tr[t].connected = now_conn;
            any_changed = true;
            if (now_conn) {
                g_tr[t].unlocked = false;
                g_tr[t].calib_factory = false;
                need_unlock_mask |= (uint8_t)(0x04u << t);
                fprintf(stderr, "[bodyd] tracker %u CONNECTED (spi=%d ble=%d a5=%d)\n",
                        t, spi_ok, ble_recent, a5_conn);
            } else {
                g_tr[t].unlocked = false;
                g_tr[t].calib_factory = false;
                g_tr[t].battery_pct = -1;
                g_tr[t].charging = -1;
                fprintf(stderr, "[bodyd] tracker %u DISCONNECTED\n", t);
            }
        } else if (now_conn && !g_tr[t].unlocked) {
            need_unlock_mask |= (uint8_t)(0x04u << t);
        } else if (now_conn && g_body && g_body->worker_ready == PICO4_WORKER_READY &&
                   !initial && g_tr[t].imu_hz < 20.0) {
            /* Connected tracker fell back to 1 Hz idle heartbeat -> re-unlock */
            need_unlock_mask |= (uint8_t)(0x04u << t);
        }

        if (now_conn && !g_tr[t].calib_factory) {
            if (fetch_tracker_factory_calib(t, true)) {
                any_changed = true;
            }
        }
    }

    if (any_changed || initial) {
        push_body_config();
    }
    if (need_unlock_mask != 0) {
        unlock_trackers_200hz(connected_tracker_mask());
    }
}

/* ---- Diagnostic --probe mode ---- */
static int run_probe_mode(void) {
    fprintf(stderr, "=== pico4e-bodyd --probe ===\n");
    fprintf(stderr, "tap_pid=%d hooks=0x%x blemcu_total=%llu led_frames=%llu\n",
            g_swift->tap_pid, g_swift->hooks_installed,
            (unsigned long long)g_swift->blemcu_pkts_total,
            (unsigned long long)g_swift->led_frames_total);

    /* 1. Query current tracker work mode: AA 01 22 01 */
    uint8_t q22 = 0x01;
    uint8_t rx[40];
    memset(rx, 0, sizeof(rx));
    int rc = spi_send_cmd(0x01, 0x22, &q22, 1, 0, 0, rx, 1000);
    fprintf(stderr, "GetTrackerWorkMode(before): rc=%d rx=", rc);
    for (int i = 0; i < 20; i++) fprintf(stderr, "%02x ", rx[i]);
    fprintf(stderr, "\n");

    /* 2. Query battery & info for all 3 trackers */
    uint64_t b0[3];
    for (int t = 0; t < 3; t++) {
        b0[t] = g_swift->blemcu_tracker_recs[t];
        memset(rx, 0, sizeof(rx));
        rc = spi_send_cmd((uint8_t)(0x04 + t), 0x12, NULL, 0, 0, 0, rx, 600);
        fprintf(stderr, "tr%d bat(0x12): rc=%d rx=", t, rc);
        for (int i = 0; i < 16; i++) fprintf(stderr, "%02x ", rx[i]);
        fprintf(stderr, "\n");

        memset(rx, 0, sizeof(rx));
        rc = spi_send_cmd((uint8_t)(0x04 + t), 0x03, NULL, 0, 0, 0, rx, 600);
        fprintf(stderr, "tr%d info(0x03): rc=%d rx=", t, rc);
        for (int i = 0; i < 16; i++) fprintf(stderr, "%02x ", rx[i]);
        fprintf(stderr, "\n");
    }

    /* 3. Unlock all 3 trackers (0x1C) + set 200Hz work mode */
    unlock_trackers_200hz(0x1C);

    memset(rx, 0, sizeof(rx));
    rc = spi_send_cmd(0x01, 0x22, &q22, 1, 0, 0, rx, 1000);
    fprintf(stderr, "GetTrackerWorkMode(after):  rc=%d rx=", rc);
    for (int i = 0; i < 20; i++) fprintf(stderr, "%02x ", rx[i]);
    fprintf(stderr, "\n");

    /* 4. Measure 2 seconds of ble_mcu tracker rate + inspect bright IR pixels in 4-cam frames */
    uint64_t f_start = g_swift->led_frames_total;
    uint64_t b_start[3] = {
        g_swift->blemcu_tracker_recs[0],
        g_swift->blemcu_tracker_recs[1],
        g_swift->blemcu_tracker_recs[2],
    };
    int bright_frames[4] = {0, 0, 0, 0};
    int max_pix[4] = {0, 0, 0, 0};
    uint64_t last_led = g_swift->led_written;
    int64_t t0 = mono_ns();
    while (mono_ns() - t0 < 2000000000LL) {
        uint64_t cur = __atomic_load_n(&g_swift->led_written, __ATOMIC_ACQUIRE);
        if (cur != last_led) {
            last_led = cur;
            const struct pico4_swift_led_slot *sl =
                &g_swift->led_slots[(cur - 1u) & (PICO4_SWIFT_LED_SLOTS - 1u)];
            for (int c = 0; c < 4; c++) {
                int cnt = 0, mx = 0;
                for (size_t i = 0; i < PICO4_SWIFT_LED_PIXELS; i += 4) {
                    int v = sl->pixels[c][i];
                    if (v > mx) mx = v;
                    if (v >= 80) cnt++;
                }
                if (mx > max_pix[c]) max_pix[c] = mx;
                if (cnt > 0) bright_frames[c]++;
            }
        }
        usleep(10000);
    }
    uint64_t f_end = g_swift->led_frames_total;
    fprintf(stderr, "2.0s rate: led_frames=%llu (%.1f Hz), tr_recs=[%llu, %llu, %llu] (%.0f, %.0f, %.0f Hz)\n",
            (unsigned long long)(f_end - f_start), (double)(f_end - f_start) / 2.0,
            (unsigned long long)(g_swift->blemcu_tracker_recs[0] - b_start[0]),
            (unsigned long long)(g_swift->blemcu_tracker_recs[1] - b_start[1]),
            (unsigned long long)(g_swift->blemcu_tracker_recs[2] - b_start[2]),
            (double)(g_swift->blemcu_tracker_recs[0] - b_start[0]) / 2.0,
            (double)(g_swift->blemcu_tracker_recs[1] - b_start[1]) / 2.0,
            (double)(g_swift->blemcu_tracker_recs[2] - b_start[2]) / 2.0);
    fprintf(stderr, "IR cams max_pix=[%d,%d,%d,%d] bright_frames(>=80)=[%d,%d,%d,%d]\n",
            max_pix[0], max_pix[1], max_pix[2], max_pix[3],
            bright_frames[0], bright_frames[1], bright_frames[2], bright_frames[3]);

    /* 5. Print latest head_xr vs led_slot head_t/head_q */
    const struct pico4_swift_led_slot *sl =
        &g_swift->led_slots[(g_swift->led_written - 1u) & (PICO4_SWIFT_LED_SLOTS - 1u)];
    fprintf(stderr, "head_xr:   pos=(%.4f,%.4f,%.4f) ori=(%.4f,%.4f,%.4f,%.4f) valid=%u\n",
            (double)g_swift->head_xr.pos[0], (double)g_swift->head_xr.pos[1], (double)g_swift->head_xr.pos[2],
            (double)g_swift->head_xr.ori[0], (double)g_swift->head_xr.ori[1],
            (double)g_swift->head_xr.ori[2], (double)g_swift->head_xr.ori[3],
            g_swift->head_xr.valid);
    fprintf(stderr, "head_slam: pos=(%.4f,%.4f,%.4f) ori=(%.4f,%.4f,%.4f,%.4f)\n",
            sl->head_t[0], sl->head_t[1], sl->head_t[2],
            sl->head_q[0], sl->head_q[1], sl->head_q[2], sl->head_q[3]);
    (void)b0;
    return 0;
}

/* ---- Worker process supervisor ---- */
static void spawn_worker(void) {
    if (g_worker_pid > 0) return;
    __atomic_store_n(&g_body->shutdown_req, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&g_body->worker_ready, PICO4_WORKER_INIT, __ATOMIC_RELEASE);

    pid_t pid = fork();
    if (pid == 0) {
        execl(LAUNCHER_PATH, LAUNCHER_PATH, WORKER_CHROOT_BIN, (char *)NULL);
        _exit(127);
    } else if (pid > 0) {
        g_worker_pid = pid;
        fprintf(stderr, "[bodyd] spawned worker pid=%d\n", (int)pid);
    } else {
        fprintf(stderr, "[bodyd] fork failed: %s\n", strerror(errno));
        g_worker_next_spawn_ns = mono_ns() + 3000000000LL;
    }
}

static void check_worker(void) {
    if (g_worker_pid > 0) {
        int st = 0;
        pid_t r = waitpid(g_worker_pid, &st, WNOHANG);
        if (r == g_worker_pid) {
            fprintf(stderr, "[bodyd] worker pid=%d exited (status=%d)\n", (int)g_worker_pid, st);
            g_worker_pid = -1;
            __atomic_store_n(&g_body->worker_ready, PICO4_WORKER_INIT, __ATOMIC_RELEASE);
            body_forget_worker(g_body);
            g_last_pushed_cali_led = 0; /* so the next calibration turns the trackers' light solid again */
            g_worker_next_spawn_ns = mono_ns() + 2000000000LL;
        }
    } else if (!g_stop && mono_ns() >= g_worker_next_spawn_ns) {
        spawn_worker();
    }
}

static void stop_worker(void) {
    if (g_worker_pid <= 0) return;
    if (g_body) __atomic_store_n(&g_body->shutdown_req, 1u, __ATOMIC_RELEASE);
    kill(g_worker_pid, SIGTERM);
    int64_t dl = mono_ns() + 2000000000LL;
    while (mono_ns() < dl) {
        int st = 0;
        if (waitpid(g_worker_pid, &st, WNOHANG) == g_worker_pid) {
            g_worker_pid = -1;
            return;
        }
        usleep(20000);
    }
    kill(g_worker_pid, SIGKILL);
    waitpid(g_worker_pid, NULL, 0);
    g_worker_pid = -1;
}

/* ---- Coordinate conversion & PICO-Motion-Bridge UDP ---- */
static struct pmb_pose joint_to_pmb_pose(const struct pico4_body_joint *j) {
    struct pmb_pose out;
    memset(&out, 0, sizeof(out));

    /* Default (coord_mode == 0): global_pos / global_quat directly (qw,qx,qy,qz -> qx,qy,qz,qw) */
    const double *pos = j->global_pos;
    const double *q   = j->global_quat; /* (qw, qx, qy, qz) */
    if (g_cfg.coord_mode == 2) {
        pos = j->local_pos;
        q   = j->local_quat;
    }

    if (g_cfg.coord_mode == 1) {
        /* SLAM-W (+x up, +y left, +z back) -> OpenXR (+x right, +y up, -z forward):
         * p_xr = (-p_y, p_x, p_z); conjugate q by R_sw_to_xr!
         * R = [0 -1 0; 1 0 0; 0 0 1] = +90 deg around Z -> q_R = (0, 0, +sin45, cos45). */
        const double s = 0.7071067811865475;
        double qw = q[0], qx = q[1], qy = q[2], qz = q[3];
        /* q_xr = q_R * q * conj(q_R): rotates vector part by R: (vx,vy,vz) -> (-vy, vx, vz) */
        out.p.x = (float)(-pos[1]);
        out.p.y = (float)( pos[0]);
        out.p.z = (float)( pos[2]);
        out.q.x = (float)(-qy);
        out.q.y = (float)( qx);
        out.q.z = (float)( qz);
        out.q.w = (float)( qw);
        (void)s;
    } else {
        out.p.x = (float)pos[0];
        out.p.y = (float)pos[1];
        out.p.z = (float)pos[2];
        out.q.x = (float)q[1];
        out.q.y = (float)q[2];
        out.q.z = (float)q[3];
        out.q.w = (float)q[0];
    }

    float n = sqrtf(out.q.x * out.q.x + out.q.y * out.q.y +
                    out.q.z * out.q.z + out.q.w * out.q.w);
    if (n > 1e-5f) {
        out.q.x /= n; out.q.y /= n; out.q.z /= n; out.q.w /= n;
    }
    return out;
}

static bool read_head_slot(const struct pico4_swift_head_xr *src, struct pmb_pose *out,
                           int64_t *at_ns_out) {
    for (int retry = 0; retry < 8; retry++) {
        uint64_t s1 = __atomic_load_n(&src->seq, __ATOMIC_ACQUIRE);
        if (s1 == 0 || (s1 & 1u)) {
            struct timespec ts = { 0, 50000 };
            nanosleep(&ts, NULL);
            continue;
        }
        uint32_t valid = src->valid;
        int64_t  at_ns = src->at_ns;
        out->p.x = src->pos[0];
        out->p.y = src->pos[1];
        out->p.z = src->pos[2];
        out->q.x = src->ori[0];
        out->q.y = src->ori[1];
        out->q.z = src->ori[2];
        out->q.w = src->ori[3];
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        uint64_t s2 = __atomic_load_n(&src->seq, __ATOMIC_ACQUIRE);
        if (s1 == s2 && valid != 0 && pmb_pose_valid(*out)) {
            if (at_ns_out) *at_ns_out = at_ns;
            return true;
        }
        struct timespec ts = { 0, 50000 }; /* 50 us */
        nanosleep(&ts, NULL);
    }
    return false;
}

/* Prefer unpredicted 'now' head pose (0 ms time skew against Swift 2.0 joints[]),
 * falling back to display-predicted head_xr only if head_unpred is absent or stale. */
static bool read_head_xr(struct pmb_pose *out) {
    int64_t at_ns = 0;
    if (read_head_slot(&g_swift->head_unpred, out, &at_ns)) {
        int64_t age = mono_ns() - at_ns;
        if (age < 0) age = -age;
        if (age < 500000000LL) {
            return true;
        }
    }
    return read_head_slot(&g_swift->head_xr, out, NULL);
}

static bool read_body_joints(struct pico4_body_joint out[PICO4_BODY_NUM_JOINTS],
                             int64_t *update_ns_out) {
    static _Thread_local struct body_last last; /* the sender and the status page each read */
    return body_read_joints(g_body, &last, out, update_ns_out);
}

static void poll_udp_acks(void) {
    if (g_udp_fd < 0) return;
    struct pmb_ack ack;
    for (;;) {
        ssize_t n = recvfrom(g_udp_fd, &ack, sizeof(ack), MSG_DONTWAIT, NULL, NULL);
        if (n != (ssize_t)sizeof(ack)) break;
        if (ack.signature == PMB_LAN_ACK_MAGIC &&
            ack.streamId == g_stream_id &&
            ack.reserved == 0 &&
            ack.tag == pmb_ack_tag(&ack, PMB_LAN_KEY)) {
            g_last_ack_ns = mono_ns();
        }
    }
}

static void update_pc_addr(void) {
    uint32_t addr = 0;
    if (strcmp(g_cfg.pc_ip, "auto") == 0) addr = steamlink_peer();
    else if (inet_pton(AF_INET, g_cfg.pc_ip, &addr) != 1) addr = 0;
    if (addr == g_pc_addr) return;
    __atomic_store_n(&g_pc_addr, addr, __ATOMIC_RELEASE);
    fprintf(stderr, "[bodyd] %s\n", addr ? "sending poses to the PC" : "no PC connected, not sending poses");
}

static void send_pmb_udp(void) {
    uint32_t addr = __atomic_load_n(&g_pc_addr, __ATOMIC_ACQUIRE);
    if (!g_cfg.udp_enabled || g_udp_fd < 0 || addr == 0) return;

    struct sockaddr_in dst;
    memset(&dst, 0, sizeof(dst));
    dst.sin_family = AF_INET;
    dst.sin_port   = htons(g_cfg.udp_port);
    dst.sin_addr.s_addr = addr;

    struct pmb_packet pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.signature   = PMB_LAN_MAGIC;
    pkt.streamId    = g_stream_id;
    pkt.sequence    = ++g_udp_seq;
    pkt.spaceEpoch  = g_space_epoch;
    pkt.xrResult    = 0;
    pkt.bodyMessage = -1;

    int conn = connected_tracker_count();
    pkt.physicalCount = (conn > 0) ? (uint32_t)(conn + 1) : 0u;

    struct pmb_pose head;
    if (read_head_xr(&head)) {
        pkt.headValid = 1u;
        pkt.head = head;
    }

    int64_t now = mono_ns();
    int32_t wready = __atomic_load_n(&g_body->worker_ready, __ATOMIC_ACQUIRE);
    int32_t wear   = __atomic_load_n(&g_body->wear_calib_state, __ATOMIC_ACQUIRE);

    struct pico4_body_joint joints[PICO4_BODY_NUM_JOINTS];
    int64_t bones_ts = 0;
    bool have_bones = read_body_joints(joints, &bones_ts);
    bool fresh_bones = have_bones && bones_ts > 0 && (now - bones_ts) < 500000000LL;

    if (conn == 0 || wready != PICO4_WORKER_READY) {
        pkt.status = PMB_STATUS_SEARCHING;
    } else if (wear != 1) {
        pkt.status = PMB_STATUS_CALIBRATE;
    } else if (!fresh_bones) {
        pkt.status = PMB_STATUS_BODY_LOST;
    } else {
        pkt.status = PMB_STATUS_TRACKING;
        static struct sit_fade fade;
        static struct jump_fix jump;
        if (g_cfg.coord_mode == 0) {
            unsigned before = jump.events;
            jump_fix_apply(&jump, joints, now / 1e9);
            if (jump.events != before) fprintf(stderr, "[bodyd] Swift lost the body's heading: corrected (%u so far)\n", jump.events);
        }
        if (g_cfg.coord_mode == 0) sit_fix_apply(joints, g_cfg.sit_fix / 100.0, &fade, now);
        uint32_t vmask = 0;
        for (uint32_t r = 0; r < PMB_ROLE_COUNT; r++) {
            uint32_t jid = PMB_ROLE_JOINTS[r];
            if (jid < PICO4_BODY_NUM_JOINTS) {
                struct pmb_pose jp = joint_to_pmb_pose(&joints[jid]);
                if (pmb_pose_valid(jp)) {
                    pkt.joints[r] = jp;
                    vmask |= (1u << r);
                }
            }
        }
        pkt.validMask = vmask;
        if (vmask == 0) {
            pkt.status = PMB_STATUS_BODY_LOST;
        }
    }

    g_last_status = pkt.status;
    pkt.tag = pmb_packet_tag(&pkt, PMB_LAN_KEY);

    if (pmb_packet_valid(&pkt, PMB_LAN_KEY, PMB_LAN_MAGIC)) {
        ssize_t sent = sendto(g_udp_fd, &pkt, sizeof(pkt), MSG_DONTWAIT,
                              (const struct sockaddr *)&dst, sizeof(dst));
        if (sent == (ssize_t)sizeof(pkt)) {
            g_udp_pkts_sent++;
        }
    }
}

/* ---- Local HTTP JSON API (127.0.0.1:8181) ---- */
static int create_http_listener(void) {
    int fd = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd < 0) return -1;
    int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family      = AF_INET;
    addr.sin_port        = htons(HTTP_PORT);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) != 0 || listen(fd, 8) != 0) {
        fprintf(stderr, "[bodyd] HTTP bind 127.0.0.1:%d failed: %s\n", HTTP_PORT, strerror(errno));
        close(fd);
        return -1;
    }
    fprintf(stderr, "[bodyd] HTTP API listening on http://127.0.0.1:%d\n", HTTP_PORT);
    return fd;
}

static void send_http_json(int cfd, int code, const char *status_txt, const char *json) {
    char hdr[512];
    size_t jlen = strlen(json);
    int hlen = snprintf(hdr, sizeof(hdr),
                        "HTTP/1.1 %d %s\r\n"
                        "Content-Type: application/json\r\n"
                        "Content-Length: %zu\r\n"
                        "Cache-Control: no-store\r\n"
                        "Connection: close\r\n\r\n",
                        code, status_txt, jlen);
    if (hlen > 0) (void)write(cfd, hdr, (size_t)hlen);
    if (jlen > 0) (void)write(cfd, json, jlen);
}

static const char *wear_calib_err_name(int32_t err) {
    switch (err) {
        case 0:  return "idle";
        case 1:  return "ok";
        case 2:  return "wear_on_thigh";
        case 3:  return "wear_upside_down";
        case 4:  return "wear_sideways";
        case 7:  return "fail_detect_led";
        case 11: return "tpose_ok";
        case 12: return "fail_keep_stillness";
        case 13: return "fail_keep_standing";
        case 14: return "not_worn";
        case 15: return "lost_data";
        default: return "unknown";
    }
}

static void build_status_json(char *buf, size_t sz) {
    int64_t now = mono_ns();
    int64_t ack_age_ms = (g_last_ack_ns > 0) ? ((now - g_last_ack_ns) / 1000000LL) : -1;

    struct pico4_body_joint joints[PICO4_BODY_NUM_JOINTS];
    int64_t bones_ts = 0;
    bool have_bones = read_body_joints(joints, &bones_ts);
    struct pmb_pose head = { {0,0,0}, {0,0,0,1} };
    bool head_ok = read_head_xr(&head);
    int32_t werr = g_body ? g_body->wear_calib_err : 0;

    int off = 0;
    off += snprintf(buf + off, sz - (size_t)off,
        "{"
        "\"ok\":true,"
        "\"status\":\"%s\","
        "\"worker_ready\":%d,"
        "\"worker_pid\":%d,"
        "\"connected_count\":%d,"
        "\"wear_calib_state\":%d,"
        "\"wear_calib_active\":%d,"
        "\"wear_calib_err\":%d,"
        "\"wear_calib_err_str\":\"%s\","
        "\"wear_calib_cb_state\":%d,"
        "\"wear_calib_cb_exc\":%d,"
        "\"bones_cb_count\":%llu,"
        "\"bones_hz\":%.1f,"
        "\"latency_ms\":%.2f,"
        "\"frames_fed\":%llu,"
        "\"frames_skipped_tid0\":%llu,"
        "\"led_tid_counts\":[%llu,%llu,%llu,%llu],"
        "\"head_poses_seen\":%llu,"
        "\"udp_enabled\":%s,"
        "\"pc_ip\":\"%s\","
        "\"udp_port\":%u,"
        "\"udp_pkts_sent\":%llu,"
        "\"pc_ack_age_ms\":%lld,"
        "\"height_cm\":%.1f,"
        "\"pelvis_mode\":%d,"
        "\"coord_mode\":%d,"
        "\"sit_fix\":%d,"
        "\"head_valid\":%s,"
        "\"head_pos\":[%.3f,%.3f,%.3f],"
        "\"trackers\":[",
        pmb_status_name(g_last_status),
        g_body ? g_body->worker_ready : 0,
        (int)g_worker_pid,
        connected_tracker_count(),
        g_body ? g_body->wear_calib_state : 0,
        g_body ? g_body->wear_calib_active : 0,
        werr,
        wear_calib_err_name(werr),
        g_body ? g_body->wear_calib_cb_state : 0,
        g_body ? g_body->wear_calib_cb_exc : 0,
        g_body ? (unsigned long long)g_body->bones_cb_count : 0ULL,
        g_bones_hz,
        g_body ? (double)g_body->latency_ms : 0.0,
        g_body ? (unsigned long long)g_body->frames_fed : 0ULL,
        g_body ? (unsigned long long)g_body->frames_skipped_tid0 : 0ULL,
        g_swift ? (unsigned long long)g_swift->led_tid_counts[0] : 0ULL,
        g_swift ? (unsigned long long)g_swift->led_tid_counts[1] : 0ULL,
        g_swift ? (unsigned long long)g_swift->led_tid_counts[2] : 0ULL,
        g_swift ? (unsigned long long)g_swift->led_tid_counts[3] : 0ULL,
        g_body ? (unsigned long long)g_body->head_poses_seen : 0ULL,
        g_cfg.udp_enabled ? "true" : "false",
        g_cfg.pc_ip,
        (unsigned)g_cfg.udp_port,
        (unsigned long long)g_udp_pkts_sent,
        (long long)ack_age_ms,
        (double)g_cfg.height_cm,
        g_cfg.pelvis_mode,
        g_cfg.coord_mode,
        g_cfg.sit_fix,
        head_ok ? "true" : "false",
        (double)head.p.x, (double)head.p.y, (double)head.p.z);

    for (uint32_t t = 0; t < PICO4_BODY_MAX_TRACKERS; t++) {
        int32_t role = g_body ? g_body->tracker_role[t] : -1;
        off += snprintf(buf + off, sz - (size_t)off,
            "%s{"
            "\"id\":%u,"
            "\"connected\":%s,"
            "\"battery\":%d,"
            "\"charging\":%d,"
            "\"role\":%d,"
            "\"role_name\":\"%s\","
            "\"calib_factory\":%s,"
            "\"imu_hz\":%.1f,"
            "\"imu_fed\":%llu,"
            "\"quat_fed\":%llu,"
            "\"frames_fed\":%llu"
            "}",
            (t > 0) ? "," : "",
            t,
            g_tr[t].connected ? "true" : "false",
            g_tr[t].battery_pct,
            g_tr[t].charging,
            role,
            pico4_tracker_role_name(role),
            g_tr[t].calib_factory ? "true" : "false",
            g_tr[t].imu_hz,
            g_body ? (unsigned long long)g_body->tracker_imu_fed[t] : 0ULL,
            g_body ? (unsigned long long)g_body->tracker_quat_fed[t] : 0ULL,
            g_body ? (unsigned long long)g_body->tracker_frames_fed[t] : 0ULL);
    }

    if (have_bones) {
        off += snprintf(buf + off, sz - (size_t)off,
            "],\"sample_joints\":{"
            "\"pelvis_local\":[%.3f,%.3f,%.3f],"
            "\"pelvis_global\":[%.3f,%.3f,%.3f],"
            "\"head_global\":[%.3f,%.3f,%.3f],"
            "\"lfoot_global\":[%.3f,%.3f,%.3f],"
            "\"rfoot_global\":[%.3f,%.3f,%.3f]"
            "}}",
            joints[0].local_pos[0],  joints[0].local_pos[1],  joints[0].local_pos[2],
            joints[0].global_pos[0], joints[0].global_pos[1], joints[0].global_pos[2],
            joints[15].global_pos[0], joints[15].global_pos[1], joints[15].global_pos[2],
            joints[10].global_pos[0], joints[10].global_pos[1], joints[10].global_pos[2],
            joints[11].global_pos[0], joints[11].global_pos[1], joints[11].global_pos[2]);
    } else {
        off += snprintf(buf + off, sz - (size_t)off, "],\"sample_joints\":null}");
    }
}

static void handle_http_client(int cfd) {
    char req[4096];
    /* Read until headers + Content-Length body are complete (or timeout) */
    struct timeval tv = { .tv_sec = 0, .tv_usec = 300000 };
    setsockopt(cfd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    ssize_t n = 0;
    while (n < (ssize_t)sizeof(req) - 1) {
        ssize_t r = read(cfd, req + n, sizeof(req) - 1 - (size_t)n);
        if (r <= 0) break;
        n += r;
        req[n] = '\0';
        char *hend = strstr(req, "\r\n\r\n");
        if (hend) {
            size_t hdr_len = (size_t)(hend + 4 - req);
            size_t clen = 0;
            const char *cl = strcasestr(req, "Content-Length:");
            if (cl && cl < hend) clen = (size_t)strtoul(cl + 15, NULL, 10);
            if ((size_t)n >= hdr_len + clen) break;
        }
    }
    if (n <= 0) return;
    req[n] = '\0';

    char method[16] = {0}, path[128] = {0};
    if (sscanf(req, "%15s %127s", method, path) != 2) {
        send_http_json(cfd, 400, "Bad Request", "{\"ok\":false,\"error\":\"bad request\"}");
        return;
    }

    const char *body = strstr(req, "\r\n\r\n");
    if (body) body += 4;
    else body = "";

    char resp[4096];
    if (strcmp(method, "GET") == 0 && strcmp(path, "/status") == 0) {
        build_status_json(resp, sizeof(resp));
        send_http_json(cfd, 200, "OK", resp);
    } else if (strcmp(method, "POST") == 0 && strcmp(path, "/calibrate/start") == 0) {
        uint8_t m = connected_tracker_mask();
        bool need_unlock = false;
        for (uint32_t t = 0; t < PICO4_BODY_MAX_TRACKERS; t++) {
            if (g_tr[t].connected && g_tr[t].imu_hz < 50.0) need_unlock = true;
        }
        if (m != 0) {
            if (need_unlock) unlock_trackers_200hz(m);
            else set_trackers_work_mode(m, 0x02);
        }
        send_calib_cmd(PICO4_CALIB_CMD_START);
        send_http_json(cfd, 200, "OK", "{\"ok\":true,\"action\":\"calibrate_start\"}");
    } else if (strcmp(method, "POST") == 0 && strcmp(path, "/calibrate/stop") == 0) {
        send_calib_cmd(PICO4_CALIB_CMD_STOP);
        send_http_json(cfd, 200, "OK", "{\"ok\":true,\"action\":\"calibrate_stop\"}");
    } else if (strcmp(method, "POST") == 0 && strcmp(path, "/calibrate/reset") == 0) {
        send_calib_cmd(PICO4_CALIB_CMD_RESET);
        set_trackers_cali_led(0);
        g_last_pushed_cali_led = 0;
        g_space_epoch++;
        send_http_json(cfd, 200, "OK", "{\"ok\":true,\"action\":\"calibrate_reset\"}");
    } else if (strcmp(method, "POST") == 0 && strcmp(path, "/config") == 0) {
        bool swift_changed = false;
        const char *p;
        if ((p = strstr(body, "\"height_cm\"")) != NULL) {
            const char *c = strchr(p, ':');
            if (c) {
                float v = strtof(c + 1, NULL);
                if (v >= 100.0f && v <= 230.0f) {
                    g_cfg.height_cm = v;
                    swift_changed = true;
                }
            }
        }
        if ((p = strstr(body, "\"pelvis_mode\"")) != NULL) {
            const char *c = strchr(p, ':');
            if (c) {
                long v = strtol(c + 1, NULL, 10);
                if (v == 0 || v == 1) {
                    g_cfg.pelvis_mode = (int32_t)v;
                    swift_changed = true;
                }
            }
        }
        if ((p = strstr(body, "\"coord_mode\"")) != NULL) {
            const char *c = strchr(p, ':');
            if (c) {
                long v = strtol(c + 1, NULL, 10);
                if (v >= 0 && v <= 3) g_cfg.coord_mode = (int32_t)v;
            }
        }
        if ((p = strstr(body, "\"sit_fix\"")) != NULL) {
            const char *c = strchr(p, ':');
            if (c) {
                long v = strtol(c + 1, NULL, 10);
                if (v >= 0 && v <= 100) g_cfg.sit_fix = (int32_t)v;
            }
        }
        if ((p = strstr(body, "\"udp_enabled\"")) != NULL) {
            const char *c = strchr(p, ':');
            if (c) {
                while (*c == ':' || *c == ' ') c++;
                if (strncmp(c, "false", 5) == 0 || *c == '0') g_cfg.udp_enabled = 0;
                else if (strncmp(c, "true", 4) == 0 || *c == '1') g_cfg.udp_enabled = 1;
            }
        }
        if ((p = strstr(body, "\"udp_port\"")) != NULL) {
            const char *c = strchr(p, ':');
            if (c) {
                long v = strtol(c + 1, NULL, 10);
                if (v >= 1024 && v <= 65535) g_cfg.udp_port = (uint16_t)v;
            }
        }
        if ((p = strstr(body, "\"pc_ip\"")) != NULL) {
            const char *c = strchr(p, ':');
            if (c) {
                const char *q1 = strchr(c, '"');
                if (q1) {
                    const char *q2 = strchr(q1 + 1, '"');
                    if (q2 && q2 > q1 + 1 && (size_t)(q2 - q1 - 1) < sizeof(g_cfg.pc_ip)) {
                        char candidate[64];
                        size_t len = (size_t)(q2 - q1 - 1);
                        memcpy(candidate, q1 + 1, len);
                        candidate[len] = '\0';
                        struct in_addr tmp_addr;
                        if (strcmp(candidate, "auto") == 0 || inet_pton(AF_INET, candidate, &tmp_addr) == 1) {
                            memcpy(g_cfg.pc_ip, candidate, len + 1);
                        }
                    }
                }
            }
        }
        save_config();
        update_pc_addr();
        if (swift_changed) push_body_config();
        build_status_json(resp, sizeof(resp));
        send_http_json(cfd, 200, "OK", resp);
    } else {
        send_http_json(cfd, 404, "Not Found", "{\"ok\":false,\"error\":\"not found\"}");
    }
}

/* Sends on its own thread: battery and status checks on the main loop can take over a second, and
 * the PC drops every tracker when packets stop that long. */
static void *udp_thread(void *arg) {
    (void)arg;
    int64_t last_udp_ns = 0;
    uint64_t last_bones_seq_sent = 0;
    while (!g_stop) {
        int64_t now = mono_ns();
        /* Drain UDP ACKs from Windows PICO-Motion-Bridge */
        poll_udp_acks();

        /* ~90 Hz when tracking, or 10 Hz heartbeat otherwise */
        uint64_t bseq = __atomic_load_n(&g_body->bones_seq, __ATOMIC_ACQUIRE);
        bool tracking_ready = (g_body->wear_calib_state == 1 && bseq != last_bones_seq_sent);
        int64_t min_interval = tracking_ready ? 11000000LL : 100000000LL;
        if (now - last_udp_ns >= min_interval) {
            last_udp_ns = now;
            last_bones_seq_sent = bseq;
            send_pmb_udp();
        }
        usleep(4000);
    }
    return NULL;
}

int main(int argc, char **argv) {
    bool probe_mode = false;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--probe") == 0) probe_mode = true;
    }

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGPIPE, SIG_IGN);

    for (uint32_t t = 0; t < PICO4_BODY_MAX_TRACKERS; t++) {
        g_tr[t].battery_pct = -1;
        g_tr[t].charging    = -1;
    }

    load_config();

    /* 1. Wait for & map /dev/shm/pico4-swift.mmap (RW for SPI mailbox) */
    for (int tries = 0; tries < 60 && !g_stop; tries++) {
        int sfd = open(PICO4_SWIFT_SHM_PATH, O_RDWR);
        if (sfd >= 0) {
            void *sm = mmap(NULL, sizeof(struct pico4_swift_shm),
                            PROT_READ | PROT_WRITE, MAP_SHARED, sfd, 0);
            close(sfd);
            if (sm != MAP_FAILED) {
                struct pico4_swift_shm *s = (struct pico4_swift_shm *)sm;
                if (__atomic_load_n(&s->magic, __ATOMIC_ACQUIRE) == PICO4_SWIFT_SHM_MAGIC &&
                    s->version == PICO4_SWIFT_SHM_VER) {
                    g_swift = s;
                    break;
                }
                munmap(sm, sizeof(struct pico4_swift_shm));
            }
        }
        if (tries == 0) fprintf(stderr, "[bodyd] waiting for %s...\n", PICO4_SWIFT_SHM_PATH);
        usleep(500000);
    }
    if (!g_swift) {
        fprintf(stderr, "[bodyd] FATAL: %s unavailable\n", PICO4_SWIFT_SHM_PATH);
        return 1;
    }

    if (probe_mode) {
        int rc = run_probe_mode();
        munmap(g_swift, sizeof(*g_swift));
        return rc;
    }

    /* 2. Create & initialize /dev/shm/pico4-body.mmap */
    mode_t old_umask = umask(0);
    int bfd = open(PICO4_BODY_SHM_PATH, O_RDWR | O_CREAT, 0666);
    umask(old_umask);
    if (bfd < 0) {
        fprintf(stderr, "[bodyd] FATAL: open %s: %s\n", PICO4_BODY_SHM_PATH, strerror(errno));
        return 1;
    }
    (void)fchmod(bfd, 0666);
    if (ftruncate(bfd, (off_t)sizeof(struct pico4_body_shm)) != 0) {
        fprintf(stderr, "[bodyd] FATAL: ftruncate %s: %s\n", PICO4_BODY_SHM_PATH, strerror(errno));
        close(bfd);
        return 1;
    }
    void *bm = mmap(NULL, sizeof(struct pico4_body_shm),
                    PROT_READ | PROT_WRITE, MAP_SHARED, bfd, 0);
    close(bfd);
    if (bm == MAP_FAILED) {
        fprintf(stderr, "[bodyd] FATAL: mmap %s: %s\n", PICO4_BODY_SHM_PATH, strerror(errno));
        return 1;
    }
    g_body = (struct pico4_body_shm *)bm;
    memset(g_body, 0, sizeof(*g_body));
    g_body->version    = PICO4_BODY_SHM_VER;
    g_body->daemon_pid = (int32_t)getpid();
    for (uint32_t t = 0; t < PICO4_BODY_MAX_TRACKERS; t++) g_body->tracker_role[t] = -1;
    __atomic_store_n(&g_body->magic, PICO4_BODY_SHM_MAGIC, __ATOMIC_RELEASE);

    /* 3. Create non-zero random streamId + UDP socket + local HTTP API */
    g_stream_id = ((uint64_t)mono_ns() ^ ((uint64_t)getpid() << 32) ^ 0xA55A5AA5C33C3CC3ULL);
    if (g_stream_id == 0) g_stream_id = 1;

    g_udp_fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    int http_fd = create_http_listener();

    /* 4. Initial tracker scan + unlock + spawn worker */
    poll_trackers_spi(true);
    spawn_worker();

    int64_t last_spi_ns = mono_ns();
    g_last_rate_ns = mono_ns();

    fprintf(stderr, "[bodyd] running (pc=%s:%u height=%.1fcm pelvis=%d)\n",
            g_cfg.pc_ip, (unsigned)g_cfg.udp_port,
            (double)g_cfg.height_cm, g_cfg.pelvis_mode);

    update_pc_addr();
    pthread_t udp_tid;
    bool udp_running = pthread_create(&udp_tid, NULL, udp_thread, NULL) == 0;
    if (!udp_running) {
        fprintf(stderr, "[bodyd] cannot start the sender thread\n");
        g_stop = 1;
    }

    while (!g_stop) {
        int64_t now = mono_ns();

        /* Accept any pending HTTP requests (non-blocking) */
        if (http_fd >= 0) {
            for (int k = 0; k < 4; k++) {
                int cfd = accept4(http_fd, NULL, NULL, SOCK_CLOEXEC);
                if (cfd < 0) break;
                handle_http_client(cfd);
                close(cfd);
            }
        }

        /* Supervise worker */
        check_worker();

        /* Update rates once per second */
        if (now - g_last_rate_ns >= 1000000000LL) {
            double dt = (double)(now - g_last_rate_ns) / 1e9;
            g_last_rate_ns = now;
            update_pc_addr();
            uint64_t bcb = __atomic_load_n(&g_body->bones_cb_count, __ATOMIC_RELAXED);
            g_bones_hz = (double)(bcb - g_prev_bones_cb) / dt;
            g_prev_bones_cb = bcb;
            for (uint32_t t = 0; t < PICO4_BODY_MAX_TRACKERS; t++) {
                uint64_t cur = __atomic_load_n(&g_body->tracker_imu_fed[t], __ATOMIC_RELAXED) +
                               __atomic_load_n(&g_body->tracker_quat_fed[t], __ATOMIC_RELAXED);
                g_tr[t].imu_hz = (double)(cur - g_tr[t].prev_imu_fed) / dt;
                g_tr[t].prev_imu_fed = cur;
            }
        }

        /* Sync wear-calibration completion -> spaceEpoch + tracker solid-blue LED */
        uint32_t cres = __atomic_load_n(&g_body->wear_calib_result_seq, __ATOMIC_ACQUIRE);
        if (cres != g_last_calib_res_seq) {
            g_last_calib_res_seq = cres;
            g_space_epoch++;
            int32_t wst = __atomic_load_n(&g_body->wear_calib_state, __ATOMIC_ACQUIRE);
            if (wst == 1 && g_last_pushed_cali_led != 1) {
                set_trackers_cali_led(1);
                g_last_pushed_cali_led = 1;
            }
        }

        /* Poll tracker battery/connection every 5s */
        if (now - last_spi_ns >= 5000000000LL) {
            last_spi_ns = now;
            poll_trackers_spi(false);
        }

        usleep(4000); /* 4 ms main loop cadence (~250 Hz responsiveness) */
    }

    fprintf(stderr, "[bodyd] shutting down...\n");
    if (udp_running) pthread_join(udp_tid, NULL);
    stop_worker();
    if (http_fd >= 0) close(http_fd);
    if (g_udp_fd >= 0) close(g_udp_fd);
    munmap(g_body, sizeof(*g_body));
    munmap(g_swift, sizeof(*g_swift));
    return 0;
}
