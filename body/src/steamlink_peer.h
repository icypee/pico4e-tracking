/* SPDX-License-Identifier: MIT */
/* Finds the PC that Steam Link streams from: the far end of a UDP socket held by the headset's `vrlink`. */
#ifndef PICO4E_STEAMLINK_PEER_H
#define PICO4E_STEAMLINK_PEER_H

#include <arpa/inet.h>
#include <ctype.h>
#include <dirent.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* The IPv4 peer in one line of /proc/net/udp or udp6 as s_addr, or 0. Only connected sockets have one. */
static inline uint32_t peer_from_line(const char *line, unsigned long long *inode) {
    char remote[64], state[8];
    if (sscanf(line, " %*s %*s %63s %7s %*s %*s %*s %*s %*s %llu", remote, state, inode) != 3) return 0;
    char *colon = strchr(remote, ':');
    if (!colon || strcmp(state, "01") != 0) return 0;
    *colon = '\0';
    const char *v4 = remote;
    if (strlen(remote) == 32) { /* IPv4 inside IPv6 (::ffff:a.b.c.d) */
        if (strncmp(remote, "0000000000000000FFFF0000", 24) != 0) return 0;
        v4 = remote + 24;
    } else if (strlen(remote) != 8) {
        return 0;
    }
    uint32_t addr = (uint32_t)strtoul(v4, NULL, 16);
    return (ntohl(addr) >> 24) == 127 ? 0 : addr;
}

static inline uint32_t peer_in_table(const char *table, const unsigned long long *inodes, int count) {
    FILE *f = fopen(table, "r");
    if (!f) return 0;
    char line[512];
    uint32_t found = 0;
    while (!found && fgets(line, sizeof(line), f)) {
        unsigned long long inode = 0;
        uint32_t addr = peer_from_line(line, &inode);
        for (int i = 0; addr && i < count; i++)
            if (inodes[i] == inode) found = addr;
    }
    fclose(f);
    return found;
}

static inline uint32_t steamlink_peer(void) {
    unsigned long long inodes[128];
    int count = 0;
    DIR *proc = opendir("/proc");
    if (!proc) return 0;
    struct dirent *p, *fd;
    while ((p = readdir(proc)) != NULL) {
        char path[300], link[256];
        if (!isdigit((unsigned char)p->d_name[0])) continue;
        snprintf(path, sizeof(path), "/proc/%.20s/exe", p->d_name);
        ssize_t n = readlink(path, link, sizeof(link) - 1);
        if (n <= 0) continue;
        link[n] = '\0';
        const char *base = strrchr(link, '/');
        if (strcmp(base ? base + 1 : link, "vrlink") != 0) continue;
        snprintf(path, sizeof(path), "/proc/%.20s/fd", p->d_name);
        DIR *fds = opendir(path);
        while (fds && count < 128 && (fd = readdir(fds)) != NULL) {
            snprintf(path, sizeof(path), "/proc/%.20s/fd/%.20s", p->d_name, fd->d_name);
            n = readlink(path, link, sizeof(link) - 1);
            if (n <= 0) continue;
            link[n] = '\0';
            if (sscanf(link, "socket:[%llu]", &inodes[count]) == 1) count++;
        }
        if (fds) closedir(fds);
    }
    closedir(proc);
    if (count == 0) return 0;
    uint32_t addr = peer_in_table("/proc/net/udp", inodes, count);
    return addr ? addr : peer_in_table("/proc/net/udp6", inodes, count);
}

#endif
