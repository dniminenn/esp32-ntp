// SPDX-License-Identifier: Unlicense
// Ethernet, ARP, IPv4, ICMP echo, UDP and NTP packet handling. Pure functions.
#pragma once
#include <stdint.h>

enum { F_NONE = 0, F_ARP_REQ, F_ICMP_ECHO, F_UDP };

struct udp_in {
  const uint8_t* payload;
  int plen;
  const uint8_t* src_mac;
  const uint8_t* src_ip;
  uint16_t sport, dport;
};

#define ETH_HDR 14
#define UDP_OFF (ETH_HDR + 20)
#define UDP_PAYLOAD (UDP_OFF + 8)

uint16_t csum16(const uint8_t* p, int len, uint32_t sum);
int frame_classify(const uint8_t* f, int len, const uint8_t mac[6],
                   const uint8_t ip[4], struct udp_in* u);
int build_arp_reply(uint8_t* out, const uint8_t* req, const uint8_t mac[6],
                    const uint8_t ip[4]);
/* Gratuitous ARP, padded with zeros to `len` bytes on the wire (60 minimum). */
int build_arp_announce(uint8_t* out, const uint8_t mac[6], const uint8_t ip[4],
                       int len);
/* Asks who has `target`. */
int build_arp_request(uint8_t* out, const uint8_t mac[6], const uint8_t ip[4],
                      const uint8_t target[4]);
/* The sender's addresses in an ARP packet for Ethernet and IPv4: 1, or 0 if it is not one. */
int arp_sender(const uint8_t* f, int len, const uint8_t** mac, const uint8_t** ip);
int build_icmp_reply(uint8_t* out, const uint8_t* req, int len);
/* Returns the frame length. The UDP checksum is left for udp_finish(). */
int build_udp(uint8_t* out, const uint8_t mac[6], const uint8_t ip[4],
              const uint8_t* dst_mac, const uint8_t* dst_ip, uint16_t sport,
              uint16_t dport, const uint8_t* payload, int plen);
void udp_finish(uint8_t* frame);
/* Change the hop limit of a frame from build_udp(). */
void ip_set_ttl(uint8_t* frame, uint8_t ttl);

/* --- NTP ---------------------------------------------------------------- */

struct ntp_peer {
  uint8_t rx[8]; /* receive stamp we put in this peer's last response */
  uint8_t tx[8]; /* measured transmit time of that response */
  uint8_t valid;
};

#define NTP_PEERS 64
struct ntp_peer* ntp_peer_for(const uint8_t ip[4]);
int ntp_request_ok(const uint8_t* req, int len);
/* Fill a 48-byte response. Returns 1 when it is interleaved (RFC 9769), in
 * which case the transmit field already holds the previous measured stamp;
 * returns 0 for basic mode, where the caller writes the transmit field. */
int ntp_reply(uint8_t rsp[48], const uint8_t* req, const struct ntp_peer* p,
              int locked, uint32_t t2s, uint32_t t2f, uint32_t ref_sec,
              uint32_t root_disp);
/* The response left at t3: advance the peer's interleaved chain. */
void ntp_sent(struct ntp_peer* p, const uint8_t rsp[48], uint32_t t3s,
              uint32_t t3f);
void put32(uint8_t* p, uint32_t v);
