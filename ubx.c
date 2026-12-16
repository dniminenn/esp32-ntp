// SPDX-License-Identifier: Unlicense
#include "ubx.h"
#include "config.h"
#include "hw.h"

#define KEEP 100          /* payload bytes kept */
#define MAX_LEN 512       /* longer is a false start, not a frame */
#define QUIET_S 10        /* no TIM-TP for this long: ask, and again as often */
#define ERR_MAX_PS 30000  /* a step of the receiver's clock is 21 ns at most */
#define TP_LEN 16

static struct ubx_stats st;
static uint8_t buf[KEEP], cls, id, ca, cb;
static uint32_t pos, len;
static uint32_t quiet = QUIET_S;
/* the two newest: after a pulse the newest can already be for the next one */
static struct { uint32_t tow_ms; int32_t err_ps; uint8_t flags, have; } tp[2];

const struct ubx_stats* ubx_get_stats(void) { return &st; }

static uint32_t le32(const uint8_t* p) {
  return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void send(uint8_t c, uint8_t i, const uint8_t* p, int n) {
  uint8_t h[4] = {c, i, (uint8_t)n, 0}, a = 0, b = 0;
  gps_putc(0xB5);
  gps_putc(0x62);
  for (int k = 0; k < 4 + n; k++) {
    uint8_t v = k < 4 ? h[k] : p[k - 4];
    a = (uint8_t)(a + v);
    b = (uint8_t)(b + a);
    gps_putc(v);
  }
  gps_putc(a);
  gps_putc(b);
}

void ubx_second(void) {
  if (++quiet < QUIET_S) return;
  quiet = 0;
  /* Nothing is saved in the receiver: if it restarts it is asked again. */
  static const uint8_t timtp[3] = {0x0D, 0x01, 1}; /* each second, on this port */
  send(0x0A, 0x04, 0, 0);                          /* MON-VER */
  send(0x06, 0x01, timtp, 3);                      /* CFG-MSG */
}

static int text(int n, const uint8_t* p, int max) {
  while (max-- && *p && n < (int)sizeof st.version - 1)
    st.version[n++] = *p > ' ' && *p < 127 ? (char)*p++ : (p++, '_');
  st.version[n] = 0;
  return n;
}

static void frame(void) {
  if (cls == 0x0D && id == 0x01 && len == TP_LEN) {
    tp[1] = tp[0];
    tp[0].tow_ms = le32(buf);
    tp[0].err_ps = (int32_t)le32(buf + 8);
    tp[0].flags = buf[14];
    tp[0].have = 1;
    st.tp_n++;
    quiet = 0;
  } else if (cls == 0x05 && len == 2 && buf[0] == 0x06 && buf[1] == 0x01) {
    st.ack = id == 1 ? 1 : 2;
  } else if (cls == 0x0A && id == 0x04 && len >= 40) {
    int n = text(0, buf, 30);
    if (n < (int)sizeof st.version - 1) st.version[n++] = '/';
    text(n, buf + 30, 10);
  }
}

/* pos: 0, 1 sync; 2, 3 class and id; 4, 5 length; the payload; two sums */
int ubx_feed(uint8_t c) {
  if (pos == 0) { pos = c == 0xB5; return pos != 0; }
  if (pos == 1) { pos = c == 0x62 ? 2 : c == 0xB5; ca = cb = 0; return pos != 0; }
  if (pos >= 6 && pos >= 6 + len) {
    int first = pos == 6 + len;
    if (c != (first ? ca : cb)) { st.bad++; pos = 0; }
    else if (first) pos++;
    else { pos = 0; frame(); }
    return 1;
  }
  ca = (uint8_t)(ca + c);
  cb = (uint8_t)(cb + ca);
  if (pos == 2) cls = c;
  else if (pos == 3) id = c;
  else if (pos == 4) len = c;
  else if (pos == 5) {
    len |= (uint32_t)c << 8;
    if (len > MAX_LEN) { st.bad++; pos = 0; return 1; }
  } else if (pos - 6 < KEEP) {
    buf[pos - 6] = c;
  }
  pos++;
  return 1;
}

int ubx_pulse_err(uint32_t sec, int32_t* ps) {
  for (int i = 0; i < 2 && tp[i].have; i++) {
    /* named by time of week, which is UTC or GPS time: that began 1980-01-06
     * and is 19 s behind TAI */
    uint32_t tow = (sec - 2524953600u + (tp[i].flags & 1 ? 0 : PTP_UTC_OFFSET - 19)) % 604800u;
    if (tp[i].tow_ms != tow * 1000) continue;
    /* bit 4: the receiver does not know the error (u-blox 8 and later) */
    if (tp[i].flags & 0x10 || tp[i].err_ps > ERR_MAX_PS || tp[i].err_ps < -ERR_MAX_PS) break;
    st.paired++;
    *ps = st.err_ps = tp[i].err_ps;
    return 1;
  }
  st.unpaired++;
  return 0;
}
