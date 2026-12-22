/* SPDX-License-Identifier: MIT */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include "steamlink_peer.h"

static uint32_t at(const char *line, unsigned long long *inode) { *inode = 0; return peer_from_line(line, inode); }

int main(void) { /* addresses from 192.0.2.0/24, reserved for examples */
    unsigned long long ino;
    assert(at("  12: 050200C0:D2F0 070200C0:276F 01 00000000:00000000 00:00000000 00000000  1000        0 48213 2 0 0", &ino)
           == inet_addr("192.0.2.7") && ino == 48213);
    assert(at("  12: 0000000000000000FFFF0000050200C0:D2F0 0000000000000000FFFF0000070200C0:276F 01 "
              "00000000:00000000 00:00000000 00000000  1000        0 99 2 0 0", &ino) == inet_addr("192.0.2.7") && ino == 99);
    /* not connected, loopback, a real IPv6 peer, the heading, junk */
    assert(!at("  12: 00000000:D2F0 00000000:0000 07 00000000:00000000 00:00000000 00000000  1000        0 5 2 0 0", &ino));
    assert(!at("  12: 0100007F:D2F0 0100007F:276F 01 00000000:00000000 00:00000000 00000000  1000        0 5 2 0 0", &ino));
    assert(!at("  12: B80D0120000000000000000001000000:1 B80D0120000000000000000002000000:2 01 "
               "00000000:00000000 00:00000000 00000000  1000        0 5 2 0 0", &ino));
    assert(!at("   sl  local_address rem_address   st tx_queue rx_queue tr tm->when retrnsmt   uid  timeout inode", &ino));
    assert(!at("", &ino));

    /* a real connected socket, seen through the real /proc table */
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in to = { .sin_family = AF_INET, .sin_port = htons(9), .sin_addr.s_addr = inet_addr("192.0.2.7") };
    if (connect(s, (struct sockaddr *)&to, sizeof(to)) == 0) {
        char path[64], link[64] = { 0 };
        snprintf(path, sizeof(path), "/proc/self/fd/%d", s);
        assert(readlink(path, link, sizeof(link) - 1) > 0 && sscanf(link, "socket:[%llu]", &ino) == 1);
        assert(peer_in_table("/proc/net/udp", &ino, 1) == to.sin_addr.s_addr);
        ino++;
        assert(peer_in_table("/proc/net/udp", &ino, 1) != to.sin_addr.s_addr);
    }
    close(s);
    printf("test_steamlink_peer OK\n");
    return 0;
}
