/* SPDX-License-Identifier: MIT */
/* Host glibc SteamOS daemon for PICO 4 Pro / Enterprise native eye & face tracking.
 *
 * Bridges the sandboxed Bionic worker (/dev/shm/pico4e-eyeface.shm) to:
 *   1. Valve Steam Frame /dev/shm/eye-server.mmap (ABI v5, glibc process-shared mutex + futex)
 *      -> enables Steam Link native eye tracking AND frameeyeosc (frame.sasaken1102s.net)
 *   2. Direct VRChat OSC UDP (:9000) with automatic Steam Link PC IP discovery
 *      and 60 Hz smooth temporal interpolation between ~20 Hz FT inferences
 *   3. Built-in live Eye & Mouth Tuning Web Panel (:8180) with /var/lib/pico4e/tuning.json
 */
#define _GNU_SOURCE
#include "osc.h"
#include "pico4e_shm.h"
#include "restart_fix.h"
#include "tuning.h"

#include <arpa/inet.h>
#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <linux/futex.h>
#include <math.h>
#include <netdb.h>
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
#include <sys/syscall.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

static volatile sig_atomic_t g_stop = 0;

static void on_sig(int sig)
{
    (void)sig;
    g_stop = 1;
}

static uint64_t mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}

static double mono_sec(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

static void force_ir_off(void)
{
    int fd = open("/sys/class/leds/pico4e:ir:eye/brightness", O_WRONLY);
    if (fd >= 0) {
        (void)!write(fd, "0\n", 2);
        close(fd);
    }
}

/* ---- Process & Steam Link PC IP Auto-Discovery (same method as frameeyeosc) ---- */
static bool is_process_running(const char *target_name)
{
    DIR *dp = opendir("/proc");
    if (!dp) return false;
    struct dirent *de;
    bool found = false;
    while ((de = readdir(dp)) != NULL) {
        if (!isdigit((unsigned char)de->d_name[0])) continue;
        char path[300], target[256];
        snprintf(path, sizeof(path), "/proc/%.20s/exe", de->d_name);
        ssize_t n = readlink(path, target, sizeof(target) - 1);
        if (n > 0) {
            target[n] = '\0';
            const char *base = strrchr(target, '/');
            base = base ? base + 1 : target;
            if (strcmp(base, target_name) == 0) {
                found = true;
                break;
            }
        }
        snprintf(path, sizeof(path), "/proc/%.20s/comm", de->d_name);
        int fd = open(path, O_RDONLY);
        if (fd >= 0) {
            ssize_t cn = read(fd, target, sizeof(target) - 1);
            close(fd);
            if (cn > 0) {
                target[cn] = '\0';
                char *nl = strchr(target, '\n');
                if (nl) *nl = '\0';
                if (strcmp(target, target_name) == 0) {
                    found = true;
                    break;
                }
            }
        }
    }
    closedir(dp);
    return found;
}

typedef struct {
    uint64_t inodes[256];
    int      count;
} inode_set_t;

static void collect_proc_socket_inodes(const char *exe_name, inode_set_t *out)
{
    out->count = 0;
    DIR *dp = opendir("/proc");
    if (!dp) return;
    struct dirent *de;
    while ((de = readdir(dp)) != NULL && out->count < 256) {
        if (!isdigit((unsigned char)de->d_name[0])) continue;
        char path[300], linkbuf[256];
        snprintf(path, sizeof(path), "/proc/%.20s/exe", de->d_name);
        ssize_t n = readlink(path, linkbuf, sizeof(linkbuf) - 1);
        if (n <= 0) continue;
        linkbuf[n] = '\0';
        const char *base = strrchr(linkbuf, '/');
        base = base ? base + 1 : linkbuf;
        if (strcmp(base, exe_name) != 0) continue;

        char fddir[300];
        snprintf(fddir, sizeof(fddir), "/proc/%.20s/fd", de->d_name);
        DIR *fdp = opendir(fddir);
        if (!fdp) continue;
        struct dirent *fde;
        while ((fde = readdir(fdp)) != NULL && out->count < 256) {
            if (fde->d_name[0] == '.') continue;
            char fdpath[340], sockbuf[128];
            snprintf(fdpath, sizeof(fdpath), "%.300s/%.20s", fddir, fde->d_name);
            ssize_t sn = readlink(fdpath, sockbuf, sizeof(sockbuf) - 1);
            if (sn > 9 && strncmp(sockbuf, "socket:[", 8) == 0) {
                sockbuf[sn] = '\0';
                uint64_t ino = strtoull(sockbuf + 8, NULL, 10);
                if (ino > 0)
                    out->inodes[out->count++] = ino;
            }
        }
        closedir(fdp);
    }
    closedir(dp);
}

static bool inode_in_set(const inode_set_t *s, uint64_t ino)
{
    for (int i = 0; i < s->count; i++)
        if (s->inodes[i] == ino) return true;
    return false;
}

static bool parse_proc_net_table(const char *path, const inode_set_t *inodes,
                                 char *ip_out, size_t ip_sz)
{
    FILE *f = fopen(path, "r");
    if (!f) return false;
    char line[512];
    bool found = false;
    if (fgets(line, sizeof(line), f)) {
        while (fgets(line, sizeof(line), f)) {
            char local[128], remote[128], state[16];
            unsigned long long inode = 0;
            int matched = sscanf(line, " %*s %127s %127s %15s %*s %*s %*s %*s %*s %llu",
                                 local, remote, state, &inode);
            if (matched < 4) continue;
            if (strcmp(state, "01") != 0) continue;
            if (!inode_in_set(inodes, (uint64_t)inode)) continue;

            char *colon = strchr(remote, ':');
            if (!colon) continue;
            *colon = '\0';
            size_t hlen = strlen(remote);
            if (hlen == 8) {
                uint32_t w = (uint32_t)strtoul(remote, NULL, 16);
                struct in_addr a;
                memcpy(&a, &w, 4);
                uint32_t h = ntohl(a.s_addr);
                if ((h >> 24) == 127 || h == 0) continue;
                if (inet_ntop(AF_INET, &a, ip_out, (socklen_t)ip_sz)) {
                    found = true;
                    break;
                }
            } else if (hlen == 32) {
                uint32_t w[4];
                for (int k = 0; k < 4; k++) {
                    char chunk[9];
                    memcpy(chunk, remote + k * 8, 8);
                    chunk[8] = '\0';
                    w[k] = (uint32_t)strtoul(chunk, NULL, 16);
                }
                struct in6_addr a6;
                memcpy(&a6, w, 16);
                if (IN6_IS_ADDR_LOOPBACK(&a6) || IN6_IS_ADDR_UNSPECIFIED(&a6)) continue;
                if (IN6_IS_ADDR_V4MAPPED(&a6)) {
                    struct in_addr a4;
                    memcpy(&a4, &a6.s6_addr[12], 4);
                    uint32_t h = ntohl(a4.s_addr);
                    if ((h >> 24) == 127 || h == 0) continue;
                    if (inet_ntop(AF_INET, &a4, ip_out, (socklen_t)ip_sz)) {
                        found = true;
                        break;
                    }
                } else if (inet_ntop(AF_INET6, &a6, ip_out, (socklen_t)ip_sz)) {
                    found = true;
                    break;
                }
            }
        }
    }
    fclose(f);
    return found;
}

static bool discover_steamlink_peer(char *ip_out, size_t ip_sz)
{
    inode_set_t inodes;
    collect_proc_socket_inodes("vrlink", &inodes);
    if (inodes.count == 0) return false;
    if (parse_proc_net_table("/proc/net/udp", &inodes, ip_out, ip_sz)) return true;
    if (parse_proc_net_table("/proc/net/udp6", &inodes, ip_out, ip_sz)) return true;
    return false;
}

static bool is_headset_worn(void)
{
    int fd = open("/run/user/1000/pico4-worn", O_RDONLY);
    if (fd < 0)
        return true; /* standalone / no session: assume worn */
    char c = '1';
    ssize_t n = read(fd, &c, 1);
    close(fd);
    if (n <= 0)
        return true;
    return (c != '0');
}

static uint32_t read_lens_ipd_hundredths(uint32_t fallback)
{
    FILE *p = popen("/usr/bin/pico4-lens 2>/dev/null", "r");
    if (!p) return fallback;
    char buf[64] = { 0 };
    uint32_t result = fallback;
    if (fgets(buf, sizeof(buf), p)) {
        double mm = strtod(buf, NULL);
        if (mm >= 55.0 && mm <= 75.0)
            result = (uint32_t)lround(mm * 100.0);
    }
    pclose(p);
    return result;
}

/* ---- Valve Steam Frame /dev/shm/eye-server.mmap (ABI v5) ---- */
typedef struct {
    int   fd;
    void *map;
} steam_mmap_t;

static int steam_mmap_init(steam_mmap_t *sm)
{
    sm->fd = -1;
    sm->map = MAP_FAILED;

    mode_t old_umask = umask(0);
    int fd = open(STEAM_EYE_MMAP_PATH, O_CREAT | O_RDWR | O_CLOEXEC, 0666);
    umask(old_umask);
    if (fd < 0) {
        fprintf(stderr, "pico4e-eyefaced: open(%s) failed: %s\n", STEAM_EYE_MMAP_PATH, strerror(errno));
        return -1;
    }
    (void)fchmod(fd, 0666);
    if (ftruncate(fd, STEAM_EYE_MMAP_SIZE) < 0) {
        close(fd);
        return -1;
    }
    void *m = mmap(NULL, STEAM_EYE_MMAP_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (m == MAP_FAILED) {
        close(fd);
        return -1;
    }
    memset(m, 0, STEAM_EYE_MMAP_SIZE);

    steam_eye_header_t *hdr = (steam_eye_header_t *)m;
    pthread_mutexattr_t attr;
    pthread_mutexattr_init(&attr);
    pthread_mutexattr_setpshared(&attr, PTHREAD_PROCESS_SHARED);
    pthread_mutexattr_setrobust(&attr, PTHREAD_MUTEX_ROBUST);
    pthread_mutex_init((pthread_mutex_t *)hdr->metadata_mutex, &attr);
    pthread_mutexattr_destroy(&attr);

    hdr->version = STEAM_EYE_ABI_VERSION;
    hdr->sequence = 0;
    hdr->metadata_requested = 0;
    __sync_synchronize();
    hdr->initialized = 1;

    sm->fd = fd;
    sm->map = m;
    return 0;
}

static void steam_mmap_publish(steam_mmap_t *sm,
                               const pico4e_eye_sample_t *eye,
                               const pico4e_tracking_state_t *st,
                               bool active)
{
    if (!sm || sm->map == MAP_FAILED) return;
    steam_eye_header_t *hdr = (steam_eye_header_t *)sm->map;
    pthread_mutex_t *mtx = (pthread_mutex_t *)hdr->metadata_mutex;

    int rc = pthread_mutex_lock(mtx);
    if (rc == EOWNERDEAD) {
        pthread_mutex_consistent(mtx);
    } else if (rc != 0) {
        return;
    }

    steam_eye_record_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.producer_state = (active && st && st->eye_active) ? 1U : 0U;
    rec.sample_flag    = 1U;
    rec.sample_time    = mono_sec();

    if (rec.producer_state && eye) {
        const float *ld = eye->left.gaze_dir_valid ? eye->left.gaze_dir : eye->comb_gaze_dir;
        const float *rd = eye->right.gaze_dir_valid ? eye->right.gaze_dir : eye->comb_gaze_dir;
        const float *cd = eye->comb_gaze_dir_valid ? eye->comb_gaze_dir : ld;
        for (int i = 0; i < 3; i++) {
            rec.gaze_direction[0][i]  = ld[i];
            rec.gaze_direction[1][i]  = rd[i];
            rec.pre_fusion_gaze[0][i] = ld[i];
            rec.pre_fusion_gaze[1][i] = rd[i];
            rec.gaze_cov_diag[0][i]   = 0.001f;
            rec.gaze_cov_diag[1][i]   = 0.001f;
            rec.pre_fusion_cov[0][i]  = 0.001f;
            rec.pre_fusion_cov[1][i]  = 0.001f;
        }
        float dist = (eye->conv_dist_valid && eye->conv_dist > 0.1f && eye->conv_dist < 20.0f)
                     ? eye->conv_dist : 2.0f;
        for (int i = 0; i < 3; i++)
            rec.fixation_point[i] = cd[i] * dist;
        rec.openness[0] = st->open_l;
        rec.openness[1] = st->open_r;
    } else {
        rec.gaze_direction[0][2] = -1.0f;
        rec.gaze_direction[1][2] = -1.0f;
        rec.fixation_point[2]    = -2.0f;
        rec.openness[0]          = 1.0f;
        rec.openness[1]          = 1.0f;
    }

    memcpy((uint8_t *)sm->map + STEAM_EYE_RECORD_OFFSET, &rec, sizeof(rec));
    __sync_synchronize();
    hdr->sequence++;
    pthread_mutex_unlock(mtx);

    (void)syscall(SYS_futex, &hdr->sequence, FUTEX_WAKE, INT_MAX, NULL, NULL, 0);
}

static bool steam_mmap_is_requested(steam_mmap_t *sm)
{
    if (!sm || sm->map == MAP_FAILED) return false;
    steam_eye_header_t *hdr = (steam_eye_header_t *)sm->map;
    return __atomic_load_n(&hdr->metadata_requested, __ATOMIC_ACQUIRE) != 0;
}

static void steam_mmap_close(steam_mmap_t *sm)
{
    if (sm && sm->map != MAP_FAILED) {
        steam_mmap_publish(sm, NULL, NULL, false);
        munmap(sm->map, STEAM_EYE_MMAP_SIZE);
        sm->map = MAP_FAILED;
    }
    if (sm && sm->fd >= 0) {
        close(sm->fd);
        sm->fd = -1;
    }
}

/* ---- Lock-free seqlock readers from worker shm ---- */
static bool read_eye_sample(const pico4e_shm_t *shm, uint32_t *last_seq, pico4e_eye_sample_t *out)
{
    uint32_t s1 = shm->eye_seq;
    if ((s1 & 1U) || s1 == *last_seq) return false;
    __sync_synchronize();
    pico4e_eye_sample_t tmp = shm->eye;
    __sync_synchronize();
    uint32_t s2 = shm->eye_seq;
    if (s1 != s2) return false;
    *out = tmp;
    *last_seq = s1;
    return true;
}

static bool read_face_sample(const pico4e_shm_t *shm, uint32_t *last_seq, pico4e_face_sample_t *out)
{
    uint32_t s1 = shm->face_seq;
    if ((s1 & 1U) || s1 == *last_seq) return false;
    __sync_synchronize();
    pico4e_face_sample_t tmp = shm->face;
    __sync_synchronize();
    uint32_t s2 = shm->face_seq;
    if (s1 != s2) return false;
    *out = tmp;
    *last_seq = s1;
    return true;
}

static int connect_udp(const char *ip, uint16_t port)
{
    char port_s[16];
    snprintf(port_s, sizeof(port_s), "%u", (unsigned)port);
    struct addrinfo hints, *res = NULL;
    memset(&hints, 0, sizeof(hints));
    hints.ai_family   = AF_UNSPEC;
    hints.ai_socktype = SOCK_DGRAM;
    hints.ai_flags    = AI_NUMERICHOST;
    if (getaddrinfo(ip, port_s, &hints, &res) != 0 || !res) {
        hints.ai_flags = 0;
        if (getaddrinfo(ip, port_s, &hints, &res) != 0 || !res)
            return -1;
    }
    int fd = socket(res->ai_family, res->ai_socktype | SOCK_NONBLOCK | SOCK_CLOEXEC, res->ai_protocol);
    if (fd >= 0) {
        if (connect(fd, res->ai_addr, res->ai_addrlen) < 0) {
            close(fd);
            fd = -1;
        }
    }
    freeaddrinfo(res);
    return fd;
}

static pid_t spawn_worker(const char *launcher_path)
{
    pid_t pid = fork();
    if (pid == 0) {
        setpgid(0, 0);
        execl(launcher_path, launcher_path, (char *)NULL);
        _exit(127);
    }
    return pid;
}

static void write_status_json(const char *path, bool active, const char *peer_ip, uint16_t port,
                              uint16_t web_port, bool frameeyeosc_running, const pico4e_shm_t *shm,
                              const pico4e_tracking_state_t *st, float raw_tongue, double et_hz, double ft_hz)
{
    char tmp[256];
    snprintf(tmp, sizeof(tmp), "%s.tmp", path);
    FILE *f = fopen(tmp, "w");
    if (!f) return;
    fprintf(f,
        "{\n"
        "  \"active\": %s,\n"
        "  \"ir_active\": %s,\n"
        "  \"worker_streaming\": %s,\n"
        "  \"osc_target\": \"%s:%u\",\n"
        "  \"web_panel_port\": %u,\n"
        "  \"frameeyeosc_detected\": %s,\n"
        "  \"ipd_mm\": %.2f,\n"
        "  \"et_hz\": %.1f,\n"
        "  \"ft_hz\": %.1f,\n"
        "  \"frames_captured\": %llu,\n"
        "  \"et_callbacks\": %llu,\n"
        "  \"ft_callbacks\": %llu,\n"
        "  \"frame_mean\": [%.1f, %.1f, %.1f],\n"
        "  \"eye_active\": %s,\n"
        "  \"face_active\": %s,\n"
        "  \"gaze_left\": [%.3f, %.3f],\n"
        "  \"gaze_right\": [%.3f, %.3f],\n"
        "  \"openness\": [%.3f, %.3f],\n"
        "  \"jaw_open\": %.3f,\n"
        "  \"mouth_closed\": %.3f,\n"
        "  \"smile\": [%.3f, %.3f],\n"
        "  \"frown\": [%.3f, %.3f],\n"
        "  \"funnel\": %.3f,\n"
        "  \"pucker\": %.3f,\n"
        "  \"raw_tongue\": %.3f,\n"
        "  \"tongue_out\": %.3f\n"
        "}\n",
        active ? "true" : "false",
        shm->ir_active ? "true" : "false",
        shm->worker_streaming ? "true" : "false",
        peer_ip[0] ? peer_ip : "none", (unsigned)port,
        (unsigned)web_port,
        frameeyeosc_running ? "true" : "false",
        (double)shm->ipd_hundredths_mm / 100.0,
        et_hz, ft_hz,
        (unsigned long long)shm->frames_captured,
        (unsigned long long)shm->et_callbacks,
        (unsigned long long)shm->ft_callbacks,
        shm->frame_mean[0], shm->frame_mean[1], shm->frame_mean[2],
        st->eye_active ? "true" : "false",
        st->face_active ? "true" : "false",
        st->left_x, st->left_y,
        st->right_x, st->right_y,
        st->open_l, st->open_r,
        st->bs[PICO_BS_JAW_OPEN],
        st->bs[PICO_BS_MOUTH_CLOSE],
        st->smile_pull_l, st->smile_pull_r,
        st->frown_l, st->frown_r,
        0.5f * (st->lip_funnel_l + st->lip_funnel_r),
        st->bs[PICO_BS_MOUTH_PUCKER],
        raw_tongue,
        st->bs[PICO_BS_TONGUE_OUT]);
    fclose(f);
    rename(tmp, path);
}

int main(int argc, char **argv)
{
    const char *launcher = "/var/lib/pico4e/pico4e-eyeface-launch";
    const char *tuning_path = PICO4E_DEFAULT_TUNING_PATH;
    const char *static_target = NULL;
    uint16_t osc_port = 9000;
    uint16_t web_port = PICO4E_DEFAULT_WEB_PORT;
    bool always_on = false;
    bool cli_invert_x = false;
    bool cli_invert_y = false;
    bool no_osc = false;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--launcher") == 0 && i + 1 < argc) launcher = argv[++i];
        else if (strcmp(argv[i], "--tuning") == 0 && i + 1 < argc) tuning_path = argv[++i];
        else if (strcmp(argv[i], "--target") == 0 && i + 1 < argc) static_target = argv[++i];
        else if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) osc_port = (uint16_t)atoi(argv[++i]);
        else if (strcmp(argv[i], "--web-port") == 0 && i + 1 < argc) web_port = (uint16_t)atoi(argv[++i]);
        else if (strcmp(argv[i], "--always-on") == 0) always_on = true;
        else if (strcmp(argv[i], "--invert-x") == 0) cli_invert_x = true;
        else if (strcmp(argv[i], "--invert-y") == 0) cli_invert_y = true;
        else if (strcmp(argv[i], "--no-osc") == 0) no_osc = true;
        else if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
            printf("Usage: %s [--launcher PATH] [--tuning PATH] [--target IP] [--port 9000] [--web-port 8180] [--always-on] [--invert-x] [--invert-y] [--no-osc]\n", argv[0]);
            return 0;
        }
    }

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGPIPE, SIG_IGN);

    /* Create worker IPC shared memory */
    int shm_fd = open(PICO4E_SHM_PATH, O_CREAT | O_RDWR | O_CLOEXEC, 0600);
    if (shm_fd < 0 || ftruncate(shm_fd, sizeof(pico4e_shm_t)) < 0) {
        fprintf(stderr, "pico4e-eyefaced: failed to create %s: %s\n", PICO4E_SHM_PATH, strerror(errno));
        return 1;
    }
    pico4e_shm_t *shm = (pico4e_shm_t *)mmap(NULL, sizeof(pico4e_shm_t), PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
    close(shm_fd);
    if (shm == MAP_FAILED) return 1;
    memset(shm, 0, sizeof(*shm));
    shm->magic = PICO4E_SHM_MAGIC;
    shm->version = PICO4E_SHM_VERSION;
    shm->ipd_hundredths_mm = read_lens_ipd_hundredths(6350);

    /* Start tuning config + embedded web control panel (:8180) */
    pico4e_web_ctx_t web;
    if (pico4e_web_start(&web, tuning_path, web_port) == 0 && web_port > 0) {
        fprintf(stderr, "pico4e-eyefaced: web settings panel listening on :%u (config=%s)\n",
                (unsigned)web_port, tuning_path);
    } else if (web_port > 0) {
        fprintf(stderr, "pico4e-eyefaced: warning: web panel bind :%u failed: %s\n",
                (unsigned)web_port, strerror(errno));
    }

    /* Create Valve Steam Frame /dev/shm/eye-server.mmap (ABI v5) */
    steam_mmap_t smmap;
    if (steam_mmap_init(&smmap) < 0) {
        fprintf(stderr, "pico4e-eyefaced: warning: failed to init %s\n", STEAM_EYE_MMAP_PATH);
    } else {
        fprintf(stderr, "pico4e-eyefaced: initialized %s (ABI v%u, size 0x%x)\n",
                STEAM_EYE_MMAP_PATH, STEAM_EYE_ABI_VERSION, STEAM_EYE_MMAP_SIZE);
    }

    pid_t worker_pid = spawn_worker(launcher);
    fprintf(stderr, "pico4e-eyefaced: started worker pid=%d (ipd=%.2f mm, always_on=%d)\n",
            (int)worker_pid, (double)shm->ipd_hundredths_mm / 100.0, (int)always_on);

    pico4e_eye_sample_t  latest_eye;
    pico4e_face_sample_t latest_face;
    memset(&latest_eye, 0, sizeof(latest_eye));
    memset(&latest_face, 0, sizeof(latest_face));
    uint32_t last_eye_seq  = 0;
    uint32_t last_face_seq = 0;
    bool has_any_sample = false;
    bool smooth_init = false;

    pico4e_tracking_state_t target_st, smooth_st;
    memset(&target_st, 0, sizeof(target_st));
    memset(&smooth_st, 0, sizeof(smooth_st));

    pico4e_osc_sender_t osc_sender;
    pico4e_osc_sender_init(&osc_sender);

    char cur_peer[64] = { 0 };
    int  osc_fd = -1;
    bool frameeyeosc_running = false;
    bool was_active = false;
    bool prev_has_peer = false;
    uint64_t last_worn_ms = mono_ms();
    uint64_t vrlink_grace_until_ms = 0;

    uint64_t last_probe_ms  = 0;
    uint64_t last_osc_ms    = 0;
    uint64_t last_snap_ms   = 0;
    uint64_t last_status_ms = mono_ms();
    uint64_t prev_et_cnt    = 0;
    uint64_t prev_ft_cnt    = 0;
    double   et_hz = 0.0, ft_hz = 0.0;

    while (!g_stop) {
        uint64_t now = mono_ms();

        /* Reap & restart worker if it exited unexpectedly */
        if (worker_pid > 0) {
            int wst = 0;
            if (waitpid(worker_pid, &wst, WNOHANG) == worker_pid) {
                fprintf(stderr, "pico4e-eyefaced: worker exited (status=%d), restarting in 1s\n", wst);
                force_ir_off();
                worker_pid = -1;
                eyeface_forget_worker(shm);
                usleep(1000000);
            }
        }
        if (worker_pid <= 0 && !g_stop) { /* also after a failed fork, which was never retried */
            worker_pid = spawn_worker(launcher);
            if (worker_pid < 0) {
                fprintf(stderr, "pico4e-eyefaced: cannot start the worker: %s\n", strerror(errno));
                usleep(1000000);
            }
        }

        /* Every 1 second: discover Steam Link peer IP, check frameeyeosc, decide active state */
        if (now - last_probe_ms >= 1000ULL) {
            last_probe_ms = now;
            char peer[64] = { 0 };
            bool has_peer = false;
            if (static_target && static_target[0]) {
                snprintf(peer, sizeof(peer), "%s", static_target);
                has_peer = true;
            } else {
                has_peer = discover_steamlink_peer(peer, sizeof(peer));
            }

            frameeyeosc_running = is_process_running("frameeyeosc");
            bool mmap_req = steam_mmap_is_requested(&smmap);
            bool worn_now = is_headset_worn();
            if (worn_now)
                last_worn_ms = now;
            bool worn_recently = worn_now || ((now - last_worn_ms) < 5000ULL);

            /* On cold boot, if Steam Link connects before SNPE models have loaded,
             * hold off first SNPE init for 4s so vrlink's Venus decoder completes
             * its initial IDR handshake without CPU/CDSP contention. */
            if (has_peer && !prev_has_peer && shm->frames_captured == 0 && !was_active) {
                vrlink_grace_until_ms = now + 4000ULL;
                fprintf(stderr, "pico4e-eyefaced: Steam Link starting, deferring first SNPE init 4s\n");
            }
            prev_has_peer = has_peer;
            bool in_vrlink_grace = (vrlink_grace_until_ms > 0 && now < vrlink_grace_until_ms);

            bool want_active = always_on || (!in_vrlink_grace && worn_recently && (has_peer || mmap_req));

            if (want_active != was_active) {
                if (want_active) {
                    shm->ipd_hundredths_mm = read_lens_ipd_hundredths(shm->ipd_hundredths_mm);
                    smooth_init = false;
                    fprintf(stderr, "pico4e-eyefaced: ACTIVATING (peer=%s mmap_req=%d frameeyeosc=%d worn=%d ipd=%.2fmm)\n",
                            has_peer ? peer : "none", (int)mmap_req, (int)frameeyeosc_running, (int)worn_now,
                            (double)shm->ipd_hundredths_mm / 100.0);
                } else {
                    fprintf(stderr, "pico4e-eyefaced: GOING IDLE (IR off, worn=%d)\n", (int)worn_now);
                    steam_mmap_publish(&smmap, NULL, NULL, false);
                }
                was_active = want_active;
            }
            shm->capture_enable = want_active ? 1U : 0U;

            if (!no_osc) {
                if (has_peer) {
                    if (strcmp(peer, cur_peer) != 0 || osc_fd < 0) {
                        if (osc_fd >= 0) close(osc_fd);
                        osc_fd = connect_udp(peer, osc_port);
                        snprintf(cur_peer, sizeof(cur_peer), "%s", peer);
                        pico4e_osc_sender_reset_cache(&osc_sender);
                        fprintf(stderr, "pico4e-eyefaced: OSC target -> %s:%u (fd=%d)\n",
                                cur_peer, (unsigned)osc_port, osc_fd);
                    }
                } else if (osc_fd >= 0) {
                    close(osc_fd);
                    osc_fd = -1;
                    cur_peer[0] = '\0';
                    fprintf(stderr, "pico4e-eyefaced: Steam Link disconnected, OSC paused\n");
                }
            }
        }

        /* Read live tuning */
        pico4e_tuning_t tuning;
        pico4e_web_get_tuning(&web, &tuning);
        if (cli_invert_x) tuning.invert_gaze_x = !tuning.invert_gaze_x;
        if (cli_invert_y) tuning.invert_gaze_y = !tuning.invert_gaze_y;

        /* Consume new ET / FT samples from worker shm */
        bool got_eye  = read_eye_sample(shm, &last_eye_seq, &latest_eye);
        bool got_face = read_face_sample(shm, &last_face_seq, &latest_face);
        if (got_eye || got_face)
            has_any_sample = true;

        if (got_eye) {
            /* Publish raw low-latency eye tracking immediately to /dev/shm/eye-server.mmap */
            pico4e_tracking_state_t raw_eye_st;
            pico4e_build_tracking_state_tuned(&latest_eye, &latest_face, &tuning, &raw_eye_st);
            steam_mmap_publish(&smmap, &latest_eye, &raw_eye_st, shm->capture_enable != 0);
        }

        /* 60 Hz smooth interpolation & OSC delivery (every ~16ms when active) */
        if (has_any_sample && shm->capture_enable && (got_eye || got_face || (now - last_osc_ms >= 16ULL))) {
            pico4e_build_tracking_state_tuned(&latest_eye, &latest_face, &tuning, &target_st);
            if (now - last_osc_ms >= 16ULL || !smooth_init) {
                last_osc_ms = now;
                pico4e_smooth_tracking_state(&smooth_st, &target_st,
                                             tuning.eye_smoothing, tuning.mouth_smoothing,
                                             !smooth_init);
                smooth_init = true;

                if (!no_osc && osc_fd >= 0) {
                    pico4e_osc_opts_t opts = {
                        .send_eyes         = tuning.send_eyes && !frameeyeosc_running,
                        .send_face         = tuning.send_face,
                        .send_vrc_native   = tuning.send_vrc_native,
                        .send_vrcft_float  = tuning.send_vrcft_float,
                        .send_vrcft_binary = tuning.send_vrcft_binary,
                        .invert_gaze_x     = tuning.invert_gaze_x,
                        .invert_gaze_y     = tuning.invert_gaze_y,
                    };
                    pico4e_osc_send_frame(&osc_sender, osc_fd, &smooth_st, &opts, now);
                }
            }
        }

        /* Refresh web panel snapshot at ~12 Hz */
        if (now - last_snap_ms >= 80ULL) {
            last_snap_ms = now;
            pico4e_live_snapshot_t snap;
            memset(&snap, 0, sizeof(snap));
            snap.active               = shm->capture_enable != 0;
            snap.ir_active            = shm->ir_active != 0;
            snap.worker_streaming     = shm->worker_streaming != 0;
            snap.frameeyeosc_detected = frameeyeosc_running;
            snap.eye_active           = smooth_st.eye_active;
            snap.face_active          = smooth_st.face_active;
            snprintf(snap.osc_target, sizeof(snap.osc_target), "%s:%u",
                     cur_peer[0] ? cur_peer : "none", (unsigned)osc_port);
            snap.ipd_mm               = (double)shm->ipd_hundredths_mm / 100.0;
            snap.et_hz                = et_hz;
            snap.ft_hz                = ft_hz;
            snap.frame_mean[0]        = shm->frame_mean[0];
            snap.frame_mean[1]        = shm->frame_mean[1];
            snap.frame_mean[2]        = shm->frame_mean[2];
            snap.left_x               = smooth_st.left_x;
            snap.left_y               = smooth_st.left_y;
            snap.right_x              = smooth_st.right_x;
            snap.right_y              = smooth_st.right_y;
            snap.open_l               = smooth_st.open_l;
            snap.open_r               = smooth_st.open_r;
            snap.jaw_open             = smooth_st.bs[PICO_BS_JAW_OPEN];
            snap.mouth_close          = smooth_st.bs[PICO_BS_MOUTH_CLOSE];
            snap.smile_l              = smooth_st.smile_pull_l;
            snap.smile_r              = smooth_st.smile_pull_r;
            snap.frown_l              = smooth_st.frown_l;
            snap.frown_r              = smooth_st.frown_r;
            snap.funnel               = 0.5f * (smooth_st.lip_funnel_l + smooth_st.lip_funnel_r);
            snap.pucker               = smooth_st.bs[PICO_BS_MOUTH_PUCKER];
            snap.cheek_puff_l         = smooth_st.cheek_puff_l;
            snap.cheek_puff_r         = smooth_st.cheek_puff_r;
            snap.raw_tongue           = (latest_face.mouth_valid > 0.5f)
                                        ? latest_face.blendshapes[PICO_BS_RAW_TONGUE_OUT] : 0.0f;
            snap.tongue_out           = smooth_st.bs[PICO_BS_TONGUE_OUT];
            snap.brow_l               = smooth_st.brow_l;
            snap.brow_r               = smooth_st.brow_r;
            snap.raw_bs_valid         = (latest_face.mouth_valid > 0.5f || latest_face.eyes_valid > 0.5f);
            memcpy(snap.raw_bs, latest_face.blendshapes, sizeof(snap.raw_bs));
            pico4e_web_update_snapshot(&web, &snap);
        }

        if (now - last_status_ms >= 1000ULL) {
            double dt = (double)(now - last_status_ms) / 1000.0;
            uint64_t et_c = shm->et_callbacks;
            uint64_t ft_c = shm->ft_callbacks;
            et_hz = (double)(et_c - prev_et_cnt) / dt;
            ft_hz = (double)(ft_c - prev_ft_cnt) / dt;
            prev_et_cnt = et_c;
            prev_ft_cnt = ft_c;
            last_status_ms = now;
            float rt_stat = (latest_face.mouth_valid > 0.5f)
                            ? latest_face.blendshapes[PICO_BS_RAW_TONGUE_OUT] : 0.0f;
            write_status_json("/run/pico4e-eyefaced.status", shm->capture_enable != 0,
                              cur_peer, osc_port, web_port, frameeyeosc_running, shm, &smooth_st, rt_stat, et_hz, ft_hz);
        }

        usleep(shm->capture_enable ? 4000 : 50000);
    }

    fprintf(stderr, "pico4e-eyefaced: shutting down cleanly\n");
    pico4e_web_stop(&web);
    shm->capture_enable = 0U;
    shm->stop_requested = 1U;
    force_ir_off();

    if (worker_pid > 0) {
        kill(-worker_pid, SIGTERM);
        for (int i = 0; i < 20; i++) {
            if (waitpid(worker_pid, NULL, WNOHANG) == worker_pid) {
                worker_pid = -1;
                break;
            }
            usleep(100000);
        }
        if (worker_pid > 0) {
            kill(-worker_pid, SIGKILL);
            waitpid(worker_pid, NULL, 0);
        }
    }

    force_ir_off();
    if (osc_fd >= 0) close(osc_fd);
    steam_mmap_close(&smmap);
    munmap(shm, sizeof(pico4e_shm_t));
    unlink(PICO4E_SHM_PATH);
    return 0;
}
