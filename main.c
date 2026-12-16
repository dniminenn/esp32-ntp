// SPDX-License-Identifier: Unlicense
// One loop, no interrupts. Every time stamp is a hardware capture of a W5500
// interrupt edge; the loop only decides which edge belongs to which frame.
#include "clock.h"
#include "config.h"
#include "disp.h"
#include "ds3231.h"
#include "hw.h"
#include "lib.h"
#include "nmea.h"
#include "ubx.h"
#include "ntpc.h"
#include "proto.h"
#include "ptp.h"
#include "store.h"
#include "flash.h"
#include "tcxo.h"
#include "update.h"
#include "w5.h"
#include <string.h>

#ifndef VERSION
#define VERSION "dev"
#endif

/* The bootloader will not load an image without a flash-mapped data segment.
 * Nothing reads this at run time. */
const char flash_tag[] __attribute__((section(".flash.rodata"), used)) =
    "esp32-ntp bare " VERSION;

static const uint8_t mac[6] = CFG_MAC, ip[4] = CFG_IP;
static uint8_t rxb[1536], txb[1536];

static int net_ok, link_bits;
/* The capture register holds, or will hold, the arrival edge of the first
 * unread frame: true only while the receive ring was seen empty with the
 * interrupt line released. */
static int armed;

/* ticks from the planned cycle of a SEND to its SENDOK edge, 90-byte frame */
static int k_valid, k_out_run;
static int32_t k_q8;
static uint32_t cc2cap;
static int holdover;        /* serving without GPS */
static uint32_t pps_ignore_s; /* test: pretend the pulses stopped */
static int64_t disp_ns = 1000000000; /* how wrong the served time may be */
static int64_t grow_ps, grown_s; /* holdover: error allowed for so far, and up to which second */
static int32_t cal_rx_ns, cal_tx_ns, cal_rx_q16, cal_tx_q16;

#define ERR_BINS 17
static struct {
  uint32_t up, req, il, basic, untimed, unsync, bad;
  uint32_t frames, arp, icmp, ring_err, reinit;
  uint32_t fires, fire_miss, sendok_lost, meas, unmeas;
  int32_t skew_min, skew_max;
  uint32_t k_out, k_reseed;
  int32_t k60_q8, k150_q8, seed_spread;
  uint32_t err_n, err_hist[ERR_BINS];
  int32_t err_min, err_max;
  int64_t err_sum, err_sq;
  uint32_t turn_min, turn_max;
} st;
static uint32_t spi_cycles, cc2cap_drift;

struct txr {
  uint32_t xcap; /* planned cycle, on the capture counter */
  uint32_t s;    /* SENDOK edge, when measured */
  int meas;
};

/* the last timed sends, for looking at the chip's behaviour from outside */
#define LOG_N 48
static struct { uint32_t rx, x, s; } lg[LOG_N];
static uint32_t lg_n;
static int use_pred; /* test: hand out predicted, not measured, transmit times */

static void lg_add(uint32_t rx, const struct txr* r) {
  lg[lg_n % LOG_N].rx = rx;
  lg[lg_n % LOG_N].x = r->xcap;
  lg[lg_n % LOG_N].s = r->s;
  lg_n++;
}

static void cal_set(int32_t rx_ns, int32_t tx_ns) {
  cal_rx_ns = rx_ns;
  cal_tx_ns = tx_ns;
  /* 0.08 ticks per nanosecond, Q16 */
  cal_rx_q16 = (int32_t)((int64_t)rx_ns * 524288 / 100);
  cal_tx_q16 = (int32_t)((int64_t)tx_ns * 524288 / 100);
}

static void stats_reset(void) {
  memset(&st.err_n, 0, sizeof st - ((char*)&st.err_n - (char*)&st));
  st.skew_min = st.err_min = 0x7FFFFFFF;
  st.skew_max = st.err_max = -0x7FFFFFFF;
  st.turn_min = 0xFFFFFFFFu;
  st.req = st.il = st.basic = st.untimed = st.fires = st.meas = st.unmeas = 0;
}

/* SEND on cycle x and time its completion. 0: x was missed, nothing went out. */
static int tx_fire(uint32_t x, struct txr* r) {
  int before = net_int_low();
  uint32_t ret = w5_fire_send(x);
  if (!ret) { st.fire_miss++; return 0; }
  int32_t skew = (int32_t)(ret - x);
  if (skew < st.skew_min) st.skew_min = skew;
  if (skew > st.skew_max) st.skew_max = skew;
  st.fires++;
  r->xcap = x + cc2cap;
  r->meas = 0;
  uint32_t t0 = ccount();
  uint8_t ir;
  for (;;) {
    if (net_int_low()) {
      ir = w5_rd8(S0_IR, W5_S0);
      if (ir & IR_SENDOK) break;
    }
    if ((uint32_t)(ccount() - t0) > TICK_HZ / 100) {
      st.sendok_lost++;
      armed = 0;
      return 1;
    }
  }
  uint32_t c = net_cap();
  w5_wr8(S0_IR, W5_S0, IR_SENDOK);
  /* the edge is this SENDOK only if the line was high before and nothing
   * else was pending with it */
  if (!before && !(ir & IR_RECV)) { r->meas = 1; r->s = c; st.meas++; }
  else st.unmeas++;
  /* a frame that arrived while the line was already low has no edge of its own */
  delay_us(1);
  if (!before && net_int_low() && net_cap() == c) armed = 0;
  return 1;
}

/* Send a frame whose contents do not depend on when it leaves. */
static int tx_plain(const uint8_t* f, int len, struct txr* r) {
  w5_tx_write(f, len);
  w5_tx_commit(len);
  for (int i = 0; i < 4; i++)
    if (tx_fire((ccount() + 1600) & ~3u, r)) return 1;
  net_ok = 0;
  return 0;
}

static void k_learn(const struct txr* r) {
  int32_t kd = (int32_t)(r->s - r->xcap);
  int32_t e = kd - ((k_q8 + 128) >> 8);
  if (e > 40 || e < -40) {
    st.k_out++;
    if (++k_out_run >= 8) { k_valid = 0; st.k_reseed++; }
    return;
  }
  k_out_run = 0;
  k_q8 += ((kd << 8) - k_q8) >> 4;
  st.err_n++;
  st.err_sum += e;
  st.err_sq += (int64_t)e * e;
  if (e < st.err_min) st.err_min = e;
  if (e > st.err_max) st.err_max = e;
  int b = e + ERR_BINS / 2;
  if (b < 0) b = 0;
  if (b >= ERR_BINS) b = ERR_BINS - 1;
  st.err_hist[b]++;
}

static void ntp(const struct udp_in* u, int timed, uint32_t cap) {
  uint8_t rsp[48];
  struct txr r;
  st.req++;
  if (!ntp_request_ok(u->payload, u->plen)) { st.bad++; return; }
  struct ntp_peer* p = ntp_peer_for(u->src_ip);
  if (!clk_valid()) {
    ntp_reply(rsp, u->payload, p, 0, 0, 0, 0, 65536);
    int len = build_udp(txb, mac, ip, u->src_mac, u->src_ip, 123, u->sport, rsp, 48);
    udp_finish(txb);
    tx_plain(txb, len, &r);
    st.unsync++;
    return;
  }
  /* a request without a hardware stamp gets no answer rather than a bad one */
  if (!timed || !k_valid) { st.untimed++; return; }
  uint32_t t2s, t2f, t3s = 0, t3f = 0;
  clk_ntp(cap, -cal_rx_q16, &t2s, &t2f);
  uint32_t disp = (uint32_t)((disp_ns * 65536 + 500000000) / 1000000000);
  int il = ntp_reply(rsp, u->payload, p, 1, t2s, t2f, clk_last_sec(), disp ? disp : 1);
  uint32_t lead = FIRE_LEAD;
  int try;
  for (try = 0; try < 3; try++, lead *= 2) {
    /* always the same phase of the SPI clock divider */
    uint32_t x = (ccount() + lead) & ~3u;
    uint32_t pred = x + cc2cap + (uint32_t)(k_q8 >> 8);
    clk_ntp(pred, (int32_t)((k_q8 & 0xFF) << 8) - cal_tx_q16, &t3s, &t3f);
    if (!il) { put32(rsp + 40, t3s); put32(rsp + 44, t3f); }
    int len = build_udp(txb, mac, ip, u->src_mac, u->src_ip, 123, u->sport, rsp, 48);
    udp_finish(txb);
    if (try == 0) { w5_tx_write(txb, len); w5_tx_commit(len); }
    else w5_tx_rewrite(txb, len);
    if (tx_fire(x, &r)) break;
  }
  if (try == 3) { net_ok = 0; return; }
  if (r.meas) {
    k_learn(&r);
    lg_add(cap, &r);
    if (!use_pred) clk_ntp(r.s, -cal_tx_q16, &t3s, &t3f);
    uint32_t turn = r.s - cap;
    if (turn < st.turn_min) st.turn_min = turn;
    if (turn > st.turn_max) st.turn_max = turn;
  }
  ntp_sent(p, rsp, t3s, t3f);
  if (il) st.il++;
  else st.basic++;
}

#if CFG_PTP_DOMAIN >= 0
static struct ptp_port ptp;
static struct {
  uint32_t sync, follow_up, unmeas, announce, delay_req, delay_resp, untimed;
} pst;

/* A frame for the PTP group: one hop, like every PTP implementation sends it. */
static int ptp_group_frame(const uint8_t* msg, int n, uint16_t port) {
  int len = build_udp(txb, mac, ip, ptp_group_mac, ptp_group_ip, port, port, msg, n);
  ip_set_ttl(txb, 1);
  udp_finish(txb);
  return len;
}

/* Once a second: a Sync, the Follow_Up with the time it left, and every other
 * second an Announce. Nothing is sent while the clock is not valid. */
static void ptp_second(void) {
  static uint16_t seq_sync, seq_announce;
  uint8_t msg[PTP_ANNOUNCE_LEN];
  struct txr r;
  if (!net_ok || !(link_bits & 1) || !k_valid || !clk_valid()) return;
  if (st.up % 2 == 0) {
    struct ptp_quality q = {6, 0x21, 0x20, 1, PTP_UTC_OFFSET};
    if (holdover) {
      q.clock_class = 7;
      q.accuracy = ptp_accuracy(grow_ps / 1000 + 100);
      q.time_source = 0xA0;
    }
    int n = ptp_announce(msg, &ptp, seq_announce++, &q);
    if (!tx_plain(txb, ptp_group_frame(msg, n, PTP_GENERAL_PORT), &r)) return;
    pst.announce++;
  }
  uint16_t seq = seq_sync++;
  int n = ptp_sync(msg, &ptp, seq);
  if (!tx_plain(txb, ptp_group_frame(msg, n, PTP_EVENT_PORT), &r)) return;
  pst.sync++;
  /* a Sync whose departure was not measured gets no Follow_Up: the client drops it.
   * The NTP transmit calibration holds for this frame length too. */
  uint32_t s, f;
  if (!r.meas || !clk_ntp(r.s, -cal_tx_q16, &s, &f)) { pst.unmeas++; return; }
  struct ptp_time t;
  ptp_from_ntp(s, f, PTP_UTC_OFFSET, &t);
  n = ptp_follow_up(msg, &ptp, seq, &t);
  if (tx_plain(txb, ptp_group_frame(msg, n, PTP_GENERAL_PORT), &r)) pst.follow_up++;
}

/* A Delay_Req sent to this address alone (the hybrid mode of the clients):
 * answered with the time its first bit arrived. The answer goes to the group,
 * so it reaches a client that shares its interface with another one. */
static void ptp_delay(const struct udp_in* u, int flen, int timed, uint32_t cap) {
  uint8_t msg[PTP_DELAY_RESP_LEN];
  struct txr r;
  if (flen > 256 || !ptp_delay_req_ok(u->payload, u->plen, &ptp)) return;
  pst.delay_req++;
  if (!timed || !clk_valid()) { pst.untimed++; return; }
  /* the edge marks the end of the frame; PTP wants its start. In ticks, Q16:
   * 6.4 a byte at 100 Mb/s, ten times that at 10 Mb/s, the checksum included. */
  int32_t dur_q16 = (flen + 4) * ((link_bits & 2) ? 419430 : 4194304);
  uint32_t s, f;
  if (!clk_ntp(cap, -cal_rx_q16 - dur_q16, &s, &f)) { pst.untimed++; return; }
  struct ptp_time t;
  ptp_from_ntp(s, f, PTP_UTC_OFFSET, &t);
  int n = ptp_delay_resp(msg, &ptp, u->payload, &t, 0);
  if (tx_plain(txb, ptp_group_frame(msg, n, PTP_GENERAL_PORT), &r)) pst.delay_resp++;
}
#endif

static int stats_text(char* buf, int max) {
  struct ob o = {buf, buf + max};
  const struct clk_stats* c = clk_get_stats();
  ob_s(&o, "version " VERSION "\n");
  ob_kv(&o, "up_s", st.up);
  ob_kv(&o, "link", link_bits);
  ob_kv(&o, "clk_valid", c->valid);
  ob_kv(&o, "clk_points", c->count);
  ob_kv(&o, "clk_sec", clk_last_sec());
  ob_kv(&o, "clk_freq_ppt", (int64_t)c->rate_q16 * 12500 / 65536);
  ob_kv(&o, "clk_rms_ps", (int64_t)c->resid_rms_q8 * 12500 / 256);
  ob_kv(&o, "clk_last_ps", (int64_t)c->last_resid_q8 * 12500 / 256);
  ob_kv(&o, "clk_drift_ppt_s", (int64_t)c->drift_q16 * 12500 / 65536);
  ob_kv(&o, "pps", c->pulses);
  ob_kv(&o, "pps_rejects", c->rejects);
  ob_kv(&o, "pps_mislabels", c->mislabels);
  ob_kv(&o, "clk_resets", c->resets);
  ob_kv(&o, "req", st.req);
  ob_kv(&o, "interleaved", st.il);
  ob_kv(&o, "basic", st.basic);
  ob_kv(&o, "untimed", st.untimed);
  ob_kv(&o, "unsync", st.unsync);
  ob_kv(&o, "bad", st.bad);
  ob_kv(&o, "frames", st.frames);
  ob_kv(&o, "arp", st.arp);
  ob_kv(&o, "icmp", st.icmp);
  ob_kv(&o, "ring_err", st.ring_err);
  ob_kv(&o, "reinit", st.reinit);
  ob_kv(&o, "fires", st.fires);
  ob_kv(&o, "fire_miss", st.fire_miss);
  ob_kv(&o, "fire_skew_min", st.skew_min);
  ob_kv(&o, "fire_skew_max", st.skew_max);
  ob_kv(&o, "cs_early", hw_cs_early);
  ob_kv(&o, "sendok_lost", st.sendok_lost);
  ob_kv(&o, "sendok_meas", st.meas);
  ob_kv(&o, "sendok_unmeas", st.unmeas);
  ob_kv(&o, "k_valid", k_valid);
  ob_kv(&o, "k_ps", (int64_t)k_q8 * 12500 / 256);
  ob_kv(&o, "k60_ps", (int64_t)st.k60_q8 * 12500 / 256);
  ob_kv(&o, "k150_ps", (int64_t)st.k150_q8 * 12500 / 256);
  ob_kv(&o, "k_seed_spread_ticks", st.seed_spread);
  ob_kv(&o, "k_outliers", st.k_out);
  ob_kv(&o, "k_reseeds", st.k_reseed);
  ob_kv(&o, "err_n", st.err_n);
  ob_kv(&o, "err_min_ticks", st.err_n ? st.err_min : 0);
  ob_kv(&o, "err_max_ticks", st.err_n ? st.err_max : 0);
  ob_kv(&o, "err_sum_ticks", st.err_sum);
  ob_kv(&o, "err_sq_ticks", st.err_sq);
  ob_s(&o, "err_hist");
  for (int i = 0; i < ERR_BINS; i++) { ob_s(&o, " "); ob_d(&o, st.err_hist[i]); }
  ob_s(&o, "\n");
  ob_kv(&o, "turn_min_ns", st.turn_max ? (int64_t)st.turn_min * 25 / 2 : 0);
  ob_kv(&o, "turn_max_ns", (int64_t)st.turn_max * 25 / 2);
  ob_kv(&o, "cal_rx_ns", cal_rx_ns);
  ob_kv(&o, "cal_tx_ns", cal_tx_ns);
  ob_kv(&o, "use_pred", use_pred);
  ob_kv(&o, "spi_cycles", spi_cycles);
  ob_kv(&o, "cc2cap_drift", cc2cap_drift);
  return (int)(o.p - buf);
}

static int stats_text2(char* buf, int max) {
  struct ob o = {buf, buf + max};
  const struct tcxo_stats* t = tcxo_get_stats();
  const struct tcxo_table* tb = tcxo_get_table();
  const struct rtc_stats* r = rtc_get_stats();
  int edges = 0;
  for (int i = 0; i < TCXO_BINS; i++) edges += (tb->hi_n[i] != 0) + (tb->lo_n[i] != 0);
  const struct ubx_stats* u = ubx_get_stats();
  ob_s(&o, "gps_version ");
  ob_s(&o, u->version[0] ? u->version : "-");
  ob_s(&o, "\n");
  ob_kv(&o, "gps_tp_ack", u->ack);
  ob_kv(&o, "gps_tp", u->tp_n);
  ob_kv(&o, "gps_ubx_bad", u->bad);
  ob_kv(&o, "pps_corrected", u->paired);
  ob_kv(&o, "pps_uncorrected", u->unpaired);
  ob_kv(&o, "pps_err_ps", u->err_ps);
  ob_kv(&o, "locked", clk_valid());
  ob_kv(&o, "holdover", holdover);
  ob_kv(&o, "coast_s", clk_coast_s());
  ob_kv(&o, "pps_ignore_s", pps_ignore_s);
  ob_kv(&o, "root_disp_us", disp_ns / 1000);
  ob_kv(&o, "tcxo_valid", t->ratio_valid);
  ob_kv(&o, "tcxo_hold_ok", t->hold_ok);
  ob_kv(&o, "tcxo_from", t->from);
  ob_kv(&o, "tcxo_hi_ppt", t->hi_ppt);
  ob_kv(&o, "tcxo_hi_n", t->hi_n);
  ob_kv(&o, "tcxo_lo_ppt", t->lo_ppt);
  ob_kv(&o, "tcxo_lo_n", t->lo_n);
  ob_kv(&o, "tcxo_k_ppm", t->k_ppm);
  ob_kv(&o, "tcxo_step_err_ppt", t->step_err_ppt);
  ob_kv(&o, "tcxo_track_err_ppt", t->track_err_ppt);
  ob_kv(&o, "tcxo_xtal_ppt", t->xtal_ppt);
  ob_kv(&o, "tcxo_err_ppt", t->err_ppt);
  ob_kv(&o, "tcxo_resid_ppt", t->resid_ppt);
  ob_kv(&o, "tcxo_samples", tb->global_n);
  ob_kv(&o, "tcxo_global_ppt", tb->global_ppt);
  ob_kv(&o, "tcxo_edges", edges);
  ob_kv(&o, "tcxo_slips", t->slips);
  ob_kv(&o, "tcxo_bad_spacing", t->bad_spacing);
  ob_kv(&o, "tcxo_bad_off", t->bad_off);
  ob_kv(&o, "tcxo_bad_n", t->bad_n);
  ob_kv(&o, "rtc_present", r->present);
  ob_kv(&o, "rtc_temp_fresh", r->temp_fresh);
  ob_kv(&o, "rtc_temp_mc", (int64_t)r->temp_q4 * 250);
  ob_kv(&o, "rtc_offset_s", r->offset_s);
  ob_kv(&o, "rtc_writes", r->writes);
  ob_kv(&o, "rtc_errors", r->errors);
  const struct store_stats* ss = store_get_stats();
  ob_kv(&o, "store_ready", ss->ready);
  ob_kv(&o, "store_loaded", ss->loaded);
  ob_kv(&o, "store_seq", ss->seq);
  ob_kv(&o, "store_saves", ss->saves);
  ob_kv(&o, "store_errors", ss->errors);
  ob_kv(&o, "flash_id", fl_id());
#ifdef CFG_UPDATE_KEY
  const struct upd_stats* us = upd_get_stats();
  ob_kv(&o, "upd_slot", us->slot);
  ob_kv(&o, "upd_pending", us->pending);
  ob_kv(&o, "upd_phase", us->phase);
#endif
#if CFG_PTP_DOMAIN >= 0
  ob_kv(&o, "ptp_domain", CFG_PTP_DOMAIN);
  ob_kv(&o, "ptp_sync", pst.sync);
  ob_kv(&o, "ptp_follow_up", pst.follow_up);
  ob_kv(&o, "ptp_unmeas", pst.unmeas);
  ob_kv(&o, "ptp_announce", pst.announce);
  ob_kv(&o, "ptp_delay_req", pst.delay_req);
  ob_kv(&o, "ptp_delay_resp", pst.delay_resp);
  ob_kv(&o, "ptp_untimed", pst.untimed);
#endif
  return (int)(o.p - buf);
}

#ifdef CFG_PROBES
/* Other servers measured against this clock: one request a second to each. */
#define PROBE_MAX 4
#define PROBE_PORT 0xC400 /* our port for server i is this plus i */
static const uint8_t probe_ip[][4] = CFG_PROBES;
#define NPROBE ((int)(sizeof probe_ip / sizeof probe_ip[0]))
_Static_assert(sizeof probe_ip / sizeof probe_ip[0] <= PROBE_MAX, "too many CFG_PROBES");
static struct { struct ntpc c; uint8_t mac[6]; int have_mac, misses; } probe[PROBE_MAX];
static int probe_i;

/* Any ARP packet from a server we measure says where it is. */
static void arp_learn(const uint8_t* f, int len) {
  const uint8_t *m, *a;
  if (!arp_sender(f, len, &m, &a)) return;
  for (int i = 0; i < NPROBE; i++) {
    if (memcmp(a, probe_ip[i], 4) != 0) continue;
    memcpy(probe[i].mac, m, 6);
    probe[i].have_mac = 1;
  }
}

/* One request to server i, or an empty slot while this clock is no reference. */
static void probe_send(int i) {
  struct ntpc* c = &probe[i].c;
  uint8_t req[48];
  struct txr r;
  uint32_t s = 0, f = 0;
  /* a server that stopped answering may have a new Ethernet address */
  if (c->pending && ++probe[i].misses >= 5) {
    probe[i].have_mac = 0;
    probe[i].misses = 0;
  }
  if (!net_ok || !(link_bits & 1) || !clk_valid() || clk_coasting()) {
    ntpc_skip(c);
  } else if (!probe[i].have_mac) {
    ntpc_skip(c);
    tx_plain(txb, build_arp_request(txb, mac, ip, probe_ip[i]), &r);
  } else {
    ntpc_request(c, req);
    int len = build_udp(txb, mac, ip, probe[i].mac, probe_ip[i], (uint16_t)(PROBE_PORT + i), 123, req, 48);
    udp_finish(txb);
    int sent = tx_plain(txb, len, &r);
    /* only a measured edge will do: a predicted one is the server's business */
    ntpc_sent(c, sent && r.meas && clk_ntp(r.s, -cal_tx_q16, &s, &f), (uint64_t)s << 32 | f);
  }
}

/* 1 if the datagram is for the client, whatever it is worth. */
static int probe_reply(const struct udp_in* u, int timed, uint32_t cap) {
  int i = u->dport - PROBE_PORT;
  if (u->sport != 123 || i < 0 || i >= NPROBE) return 0;
  if (memcmp(u->src_ip, probe_ip[i], 4) != 0) return 1;
  uint32_t s = 0, f = 0;
  int ok = timed && clk_ntp(cap, -cal_rx_q16, &s, &f);
  if (ntpc_reply(&probe[i].c, u->payload, u->plen, ok, (uint64_t)s << 32 | f)) probe[i].misses = 0;
  return 1;
}

#if DEBUG_PORT
static int probe_text(char* buf, int max) {
  struct ob o = {buf, buf + max};
  for (int i = 0; i < NPROBE; i++) {
    ob_s(&o, "target "); ob_d(&o, i);
    for (int k = 0; k < 4; k++) { ob_s(&o, k ? "." : " "); ob_d(&o, probe_ip[i][k]); }
    ob_s(&o, " "); ob_d(&o, probe[i].c.sent);
    ob_s(&o, " "); ob_d(&o, probe[i].c.ok);
    ob_s(&o, "\n");
    ntpc_text(&probe[i].c, i, &o);
  }
  return (int)(o.p - buf);
}
#endif
#endif

#if DEBUG_PORT
/* "s" and "t": the two pages of statistics. "o": other servers as measured
 * from here, with CFG_PROBES. "U...": a new image, with
 * CFG_UPDATE_KEY (update.h). Built with DEBUG_CMDS only:
 * "z" zero them, "c <rx_ns> <tx_ns>" set the calibration until the next
 * reset, "m <0|1>" measured or predicted transmit times, "d" the send log,
 * "b" the same after a burst of sends, "h <s>" ignore GPS pulses for s
 * seconds, "w" save the learned table now, "D <0|1|2>" blank, run or
 * freeze the display. */
static void debug(const struct udp_in* u) {
  static char text[1400];
  struct txr r;
  const char* s = (const char*)u->payload;
  const char* e = s + u->plen;
  /* the reply is built in the frame buffers, so keep what it needs */
  uint8_t pmac[6], pip[4];
  uint16_t pport = u->sport;
  char cmd = u->plen ? s[0] : 's';
  memcpy(pmac, u->src_mac, 6);
  memcpy(pip, u->src_ip, 4);
#ifdef CFG_UPDATE_KEY
  if (cmd == 'U') {
    upd_stir(net_cap(), ccount());
    int n = upd_cmd(u->payload, u->plen, text, sizeof text);
    int len = build_udp(txb, mac, ip, pmac, pip, DEBUG_PORT, pport, (const uint8_t*)text, n);
    udp_finish(txb);
    tx_plain(txb, len, &r);
    return;
  }
#endif
#if DEBUG_CMDS
  if (cmd == 'h') {
    int32_t a;
    if (parse_int(s + 1, e, &a) && a >= 0 && a <= 86400) pps_ignore_s = (uint32_t)a;
  }
  if (cmd == 'w') store_request();
#if CFG_DISPLAY
  if (cmd == 'D') {
    int32_t a;
    if (parse_int(s + 1, e, &a)) disp_enable(a);
  }
#endif
  if (cmd == 'm') {
    int32_t a;
    if (parse_int(s + 1, e, &a)) use_pred = a != 0;
  }
  if (cmd == 'b') {
    for (int i = 0; i < LOG_N; i++) {
      int len = build_arp_announce(txb, mac, ip, 90);
      if (!tx_plain(txb, len, &r)) return;
      if (r.meas) lg_add(0, &r);
      wdt_feed();
    }
  }
  if (cmd == 'b' || cmd == 'd') {
    struct ob o = {text, text + sizeof text};
    for (int i = 0; i < LOG_N; i++) {
      ob_x(&o, lg[i].rx); ob_s(&o, " ");
      ob_x(&o, lg[i].x);  ob_s(&o, " ");
      ob_x(&o, lg[i].s);  ob_s(&o, "\n");
    }
    int len = build_udp(txb, mac, ip, pmac, pip, DEBUG_PORT, pport,
                        (const uint8_t*)text, (int)(o.p - text));
    udp_finish(txb);
    tx_plain(txb, len, &r);
    return;
  }
  if (u->plen >= 1 && s[0] == 'c') {
    int32_t a, b;
    const char* q = parse_int(s + 1, e, &a);
    if (q && parse_int(q, e, &b) && a > -400000 && a < 400000 && b > -400000 &&
        b < 400000)
      cal_set(a, b);
  }
  if (u->plen >= 1 && s[0] == 'z') stats_reset();
#else
  (void)e;
#endif
  int n = cmd == 't' ? stats_text2(text, sizeof text) : stats_text(text, sizeof text);
#ifdef CFG_PROBES
  if (cmd == 'o') n = probe_text(text, sizeof text);
#endif
  int len = build_udp(txb, mac, ip, pmac, pip, DEBUG_PORT, pport,
                      (const uint8_t*)text, n);
  udp_finish(txb);
  tx_plain(txb, len, &r);
}
#endif

static void handle(const uint8_t* f, int len, int timed, uint32_t cap) {
  struct udp_in u;
  struct txr r;
  st.frames++;
#ifdef CFG_PROBES
  arp_learn(f, len);
#endif
  switch (frame_classify(f, len, mac, ip, &u)) {
    case F_ARP_REQ:
      st.arp++;
      tx_plain(txb, build_arp_reply(txb, f, mac, ip), &r);
      break;
    case F_ICMP_ECHO:
      st.icmp++;
      tx_plain(txb, build_icmp_reply(txb, f, len), &r);
      break;
    case F_UDP:
#ifdef CFG_PROBES
      if (probe_reply(&u, timed, cap)) break;
#endif
      if (u.dport == 123) ntp(&u, timed, cap);
#if CFG_PTP_DOMAIN >= 0
      else if (u.dport == PTP_EVENT_PORT) ptp_delay(&u, len, timed, cap);
#endif
#if DEBUG_PORT
      else if (u.dport == DEBUG_PORT) debug(&u);
#endif
      break;
    default:
      break;
  }
}

static void net_poll(void) {
  if (!net_int_low()) return;
  uint32_t cap = net_cap();
  uint8_t ir = w5_rd8(S0_IR, W5_S0);
  /* released here: from now on a new frame makes a new edge */
  if (ir) w5_wr8(S0_IR, W5_S0, ir);
  int timed = armed && (ir & IR_RECV);
  int first = 1;
  armed = 0;
  for (;;) {
    int n = w5_rx_size();
    if (n == 0) { armed = 1; return; }
    while (n > 0) {
      int used = 0;
      int len = w5_rx_frame(rxb, sizeof rxb, &used);
      if (len < 0 || used > n) { st.ring_err++; net_ok = 0; return; }
      n -= used;
      /* it was alone in the ring, so the next arrival brings its own edge;
       * set before the reply goes out, which may find otherwise */
      if (first && n == 0) armed = 1;
      if (len > 0) handle(rxb, len, timed, cap);
      if (!net_ok) return;
      timed = first = 0;
    }
    if (armed) return;
    ir = w5_rd8(S0_IR, W5_S0);
    if (ir) w5_wr8(S0_IR, W5_S0, ir);
  }
}

static void sort(int32_t* v, int n) {
  for (int i = 1; i < n; i++) {
    int32_t x = v[i];
    int j = i;
    for (; j > 0 && v[j - 1] > x; j--) v[j] = v[j - 1];
    v[j] = x;
  }
}

/* Learn the SEND-to-SENDOK time with frames nobody is waiting for. They
 * also tell the switch where this address is. */
static void seed(void) {
  static const int lens[3] = {90, 60, 150};
  for (int j = 0; j < 3; j++) {
    int32_t v[16];
    int n = 0;
    for (int i = 0; i < 32 && n < 16; i++) {
      struct txr r;
      int len = build_arp_announce(txb, mac, ip, lens[j]);
      if (!tx_plain(txb, len, &r)) return;
      if (r.meas) v[n++] = (int32_t)(r.s - r.xcap);
      wdt_feed();
      net_poll();
      if (!net_ok) return;
    }
    if (n < 8) return;
    sort(v, n);
    int32_t sum = 0;
    for (int i = n / 4; i < n - n / 4; i++) sum += v[i];
    int32_t q8 = (sum << 8) / (n - 2 * (n / 4));
    if (j == 0) {
      k_q8 = q8;
      k_valid = 1;
      k_out_run = 0;
      st.seed_spread = v[n - 1] - v[0];
    } else if (j == 1) {
      st.k60_q8 = q8;
    } else {
      st.k150_q8 = q8;
    }
  }
}

static void status_line(void) {
  static char line[160];
  struct ob o = {line, line + sizeof line - 2};
  const struct clk_stats* c = clk_get_stats();
  ob_s(&o, "up ");      ob_d(&o, st.up);
  ob_s(&o, " link ");   ob_d(&o, link_bits);
  ob_s(&o, " clk ");    ob_d(&o, c->valid);
  ob_s(&o, " n ");      ob_d(&o, c->count);
  ob_s(&o, " ppt ");    ob_d(&o, (int64_t)c->rate_q16 * 12500 / 65536);
  ob_s(&o, " rms_ps "); ob_d(&o, (int64_t)c->resid_rms_q8 * 12500 / 256);
  ob_s(&o, " req ");    ob_d(&o, st.req);
  ob_s(&o, " il ");     ob_d(&o, st.il);
  ob_s(&o, " k_ps ");   ob_d(&o, (int64_t)k_q8 * 12500 / 256);
  ob_s(&o, " untimed "); ob_d(&o, st.untimed);
  ob_s(&o, "\n");
  *o.p = 0;
  con_puts(line);
}

/* Holdover rules, as the ESP-IDF firmware has them: with a learned TCXO up to
 * 72 h, on the bare crystal one hour, and never past 10 ms of predicted error. */

static void discipline_second(void) {
  const struct rtc_stats* r = rtc_get_stats();
  const struct tcxo_stats* t = tcxo_get_stats();
  tcxo_second(clk_fit_full() && !clk_coasting() ? clk_fit_rate_q16() : 0,
              r->temp_fresh, r->temp_q4);
  int64_t hold = tcxo_hold_rate_q16();
  clk_second(ccount() + cc2cap, hold);
  if (!clk_valid()) { holdover = 0; disp_ns = 1000000000; return; }
  int64_t since = clk_coast_s();
  int64_t base = (int64_t)clk_get_stats()->resid_rms_q8 * 25 / 512 + 16000;
  if (since < 3) {
    holdover = 0;
    disp_ns = base;
    grow_ps = grown_s = 0;
    return;
  }
  holdover = 1;
  /* each second adds what the rate could have been wrong by during it */
  int64_t limit, was = grown_s;
  grown_s = since;
  if (hold) {
    int64_t floor_ppt = t->from == TCXO_FROM_FREE ? 500000 : 150000;
    grow_ps += (t->resid_ppt > floor_ppt ? t->resid_ppt : floor_ppt) * (since - was);
    limit = 72 * 3600;
  } else {
    /* 0.5 ppm per hour of drift, the fit lagging it by half its window */
    grow_ps += 139 * (FIT_N / 2) * (since - was) + 69 * (since * since - was * was);
    limit = 3600;
  }
  disp_ns = base + grow_ps / 1000;
  if (since > limit || disp_ns > 10000000) clk_unlock();
}

static void net_second(void) {
  if (!net_ok) {
    k_valid = 0;
    link_bits = 0;
    int e = w5_init(mac);
    if (e) { con_puts("w5500 init failed "); con_dec(e); con_putc('\n'); return; }
    st.reinit++;
    net_ok = 1;
    armed = 1;
    return;
  }
  link_bits = w5_link();
  if (!(link_bits & 1)) k_valid = 0; /* the latency can differ on the next link */
  else if (!k_valid) seed();
}

void bare_main(void) {
  hw_init();
  con_puts("\nesp32-ntp bare " VERSION "\n");
  cal_set(CAL_RX_NS, CAL_TX_NS);
  stats_reset();
  clk_init();
  cc2cap = hw_cc2cap();
  spi_cycles = hw_spi_cycles();
  delay_us(50000);
  cc2cap_drift = hw_cc2cap() - cc2cap;
  /* the software captures above used the channel the 32 kHz gets now */
  hw_tcxo_begin();
  tcxo_init();
  store_init();
#ifdef CFG_UPDATE_KEY
  extern const uint32_t _text_start[], _text_end[];
  upd_stir(hw_rng(), ccount());
  upd_init(CFG_UPDATE_KEY, store_get_stats()->ready, _text_start, (uint32_t)_text_start,
           (uint32_t)((const uint8_t*)_text_end - (const uint8_t*)_text_start));
#endif
  rtc_init();
#ifdef CFG_PROBES
  for (int i = 0; i < NPROBE; i++) ntpc_init(&probe[i].c, hw_rng() + ccount() + 0x9E3779B9u * (uint32_t)(i + 1));
#endif
#if CFG_PTP_DOMAIN >= 0
  ptp_port_init(&ptp, mac, CFG_PTP_DOMAIN);
#endif
#if CFG_DISPLAY
  disp_init(ccount());
#endif

  uint32_t t_feed = ccount(), t_sec = t_feed, t_mid = 0;
  uint32_t rmc_sec = 0, mid_sec = 0;
  int rmc_fresh = 0, mid_due = 0;
  for (;;) {
    uint32_t now = ccount();
    if ((uint32_t)(now - t_feed) > TICK_HZ / 8) { wdt_feed(); t_feed = now; }

    if (pps_pending()) {
      uint32_t cap = pps_take(), before = clk_get_stats()->pulses;
      /* the sentence before a pulse names the second that pulse ended */
      if (!pps_ignore_s) {
        int32_t ps = 0; /* from the edge to the second, as the receiver puts it */
        if (rmc_fresh) ubx_pulse_err(rmc_sec + 1, &ps);
        clk_pulse(cap, (int32_t)((int64_t)ps * 65536 / 12500), rmc_fresh, rmc_sec + 1);
      }
      rmc_fresh = 0;
      if (clk_get_stats()->pulses != before && clk_fit_full()) {
        /* the RTC is set and checked against whole seconds of GPS time */
        mid_sec = clk_last_sec();
        rtc_pps(mid_sec);
        t_mid = now + TICK_HZ / 2;
        mid_due = 1;
      }
    }
    if (mid_due && (int32_t)(now - t_mid) >= 0) { mid_due = 0; rtc_mid(mid_sec); }
    if (tcxo_pending()) tcxo_event(tcxo_take());
    rtc_step();
    store_step(now);
#ifdef CFG_UPDATE_KEY
    upd_step(now, TICK_HZ / 5000);
    if (upd_get_stats()->reset_due) hw_reset();
#endif
#if CFG_DISPLAY
    disp_step(now, now + cc2cap);
#endif

    for (int c; (c = gps_getc()) >= 0;)
      if (!ubx_feed((uint8_t)c) && nmea_feed((char)c, &rmc_sec)) rmc_fresh = 1;

    if ((uint32_t)(now - t_sec) >= TICK_HZ) {
      t_sec += TICK_HZ;
      st.up++;
      if (pps_ignore_s) pps_ignore_s--;
      discipline_second();
      rtc_second();
      ubx_second();
      store_second();
#ifdef CFG_UPDATE_KEY
      upd_stir(hw_rng(), now);
      upd_second();
#endif
      net_second();
#if CFG_PTP_DOMAIN >= 0
      ptp_second();
#endif
      if (st.up % 10 == 0) status_line();
#ifdef CFG_PROBES
      probe_i = 0;
#endif
    }
#ifdef CFG_PROBES
    if (probe_i < NPROBE && (uint32_t)(now - t_sec) >= (uint32_t)(probe_i + 1) * (TICK_HZ / 8))
      probe_send(probe_i++);
#endif

    if (net_ok) net_poll();
  }
}
