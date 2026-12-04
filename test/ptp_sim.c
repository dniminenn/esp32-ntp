// SPDX-License-Identifier: Unlicense
// Speaks the firmware's PTP messages on a Linux interface, with software time
// stamps, so that a real PTP client can be pointed at them without a board:
//   cc -I.. -o ptp_sim ptp_sim.c ../proto.c ../ptp.c && ./ptp_sim <interface> <domain>
// It answers as 192.168.1.123. The client needs hybrid_e2e, and transmit
// checksum offload off if the link is a veth pair.
#include "proto.h"
#include "ptp.h"
#include <arpa/inet.h>
#include <linux/if_packet.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

static uint8_t mac[6], ip[4] = {192, 168, 1, 123};
static int fd;
static struct sockaddr_ll ll;

static void now_ptp(struct ptp_time* t) {
  struct timespec ts;
  clock_gettime(CLOCK_REALTIME, &ts);
  uint32_t sec = (uint32_t)((uint64_t)ts.tv_sec + 2208988800u);
  uint32_t frac = (uint32_t)(((uint64_t)ts.tv_nsec << 32) / 1000000000u);
  ptp_from_ntp(sec, frac, 37, t);
}
static void tx(const uint8_t* f, int len) { sendto(fd, f, (size_t)len, 0, (struct sockaddr*)&ll, sizeof ll); }
static int group(uint8_t* f, const uint8_t* m, int n, uint16_t port) {
  int len = build_udp(f, mac, ip, ptp_group_mac, ptp_group_ip, port, port, m, n);
  ip_set_ttl(f, 1);
  udp_finish(f);
  return len;
}

int main(int argc, char** argv) {
  if (argc < 3) return 2;
  struct ifreq ifr;
  fd = socket(AF_PACKET, SOCK_RAW, htons(ETH_P_ALL));
  if (fd < 0) { perror("socket"); return 1; }
  memset(&ifr, 0, sizeof ifr);
  strncpy(ifr.ifr_name, argv[1], IFNAMSIZ - 1);
  if (ioctl(fd, SIOCGIFHWADDR, &ifr)) { perror("hwaddr"); return 1; }
  memcpy(mac, ifr.ifr_hwaddr.sa_data, 6);
  memset(&ll, 0, sizeof ll);
  ll.sll_family = AF_PACKET;
  ll.sll_protocol = htons(ETH_P_ALL);
  ll.sll_ifindex = (int)if_nametoindex(argv[1]);
  ll.sll_halen = 6;
  if (bind(fd, (struct sockaddr*)&ll, sizeof ll)) { perror("bind"); return 1; }

  struct ptp_port p;
  ptp_port_init(&p, mac, (uint8_t)atoi(argv[2]));
  uint8_t f[1600], out[1600], m[PTP_ANNOUNCE_LEN];
  uint16_t seq = 0, aseq = 0;
  unsigned up = 0, dreq = 0, arp = 0;
  time_t next = time(0) + 1;
  for (;;) {
    struct pollfd pf = {fd, POLLIN, 0};
    if (poll(&pf, 1, 20) > 0) {
      struct sockaddr_ll from;
      socklen_t fl = sizeof from;
      int len = (int)recvfrom(fd, f, sizeof f, 0, (struct sockaddr*)&from, &fl);
      struct ptp_time t;
      now_ptp(&t);
      if (len > 0 && from.sll_pkttype != PACKET_OUTGOING) {
        struct udp_in u;
        int c = frame_classify(f, len, mac, ip, &u);
        if (c == F_ARP_REQ) { tx(out, build_arp_reply(out, f, mac, ip)); arp++; }
        if (c == F_UDP && u.dport == PTP_EVENT_PORT && ptp_delay_req_ok(u.payload, u.plen, &p)) {
          tx(out, group(out, m, ptp_delay_resp(m, &p, u.payload, &t, 0), PTP_GENERAL_PORT));
          dreq++;
        }
      }
    }
    if (time(0) < next) continue;
    next++;
    if (up++ % 2 == 0) {
      struct ptp_quality q = {6, 0x21, 0x20, 1, 37};
      tx(out, group(out, m, ptp_announce(m, &p, aseq++, &q), PTP_GENERAL_PORT));
    }
    struct ptp_time t;
    int l = group(out, m, ptp_sync(m, &p, seq), PTP_EVENT_PORT);
    tx(out, l);
    now_ptp(&t);
    tx(out, group(out, m, ptp_follow_up(m, &p, seq++, &t), PTP_GENERAL_PORT));
    fprintf(stderr, "sim: up %u arp %u delay_req answered %u\n", up, arp, dreq);
  }
}
