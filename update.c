// SPDX-License-Identifier: Unlicense
#include "update.h"
#include "flash.h"
#include "lib.h"
#include "sha256.h"
#include <string.h>

/* One of the two otadata entries, as ESP-IDF's bootloader reads them. */
struct ota { uint32_t seq; uint8_t label[20]; uint32_t state, crc; };
_Static_assert(sizeof(struct ota) == 32, "otadata entry");
enum { OTA_NEW = 0, OTA_PENDING = 1, OTA_VALID = 2, OTA_INVALID = 3, OTA_ABORTED = 4 };
#define IDLE_LIMIT_S 120

static struct {
  uint8_t key[32];
  int ok;
  const volatile uint32_t* text;
  uint32_t text_addr, text_len;
  struct ota e[2];
  int act; /* the entry in force, -1 none */
  struct upd_stats st;
  uint8_t pool[32], nonce[8];
  uint32_t base; /* the slot being written */
  uint8_t sha[32];
  uint32_t pos;
  uint8_t buf[UPD_CHUNK];
  uint32_t buf_len, buf_pos;
  struct sha256 hash;
  struct ota w;
  uint32_t w_addr;
  int w_step;
  uint32_t idle_s, t_poll;
} u;

static uint32_t le32(const uint8_t* p) {
  return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

uint32_t upd_seq_crc(uint32_t seq) {
  uint32_t c = 0;
  for (int i = 0; i < 4; i++) {
    c ^= (seq >> (8 * i)) & 0xFF;
    for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & -(c & 1));
  }
  return ~c;
}

static int entry_ok(const struct ota* e) {
  return e->seq != 0xFFFFFFFFu && e->state != OTA_INVALID && e->state != OTA_ABORTED &&
         e->crc == upd_seq_crc(e->seq);
}

static void read_otadata(void) {
  for (int i = 0; i < 2; i++) fl_read(UPD_OTADATA + (uint32_t)i * FL_SECTOR, (uint8_t*)&u.e[i], sizeof u.e[i]);
  int a = entry_ok(&u.e[0]), b = entry_ok(&u.e[1]);
  u.act = a && b ? (u.e[1].seq > u.e[0].seq) : a ? 0 : b ? 1 : -1;
  u.st.seq = u.act < 0 ? 0 : u.e[u.act].seq;
  u.st.state = u.act < 0 ? 0xFFFFFFFFu : u.e[u.act].state;
}

static uint32_t slot_base(int slot) { return slot ? UPD_SLOT1 : UPD_SLOT0; }

/* 1 if the image in this slot carries the code that is running. */
static int is_running(uint32_t base) {
  uint8_t h[24], sh[8], b[FL_CHUNK];
  fl_read(base, h, sizeof h);
  if (h[0] != 0xE9 || h[1] == 0 || h[1] > 16) return 0;
  uint32_t off = sizeof h;
  for (int i = 0; i < h[1]; i++) {
    if (off + 8 > UPD_SLOT_SIZE) return 0;
    fl_read(base + off, sh, 8);
    uint32_t addr = le32(sh), len = le32(sh + 4);
    off += 8;
    if (len > UPD_SLOT_SIZE - off) return 0;
    if (addr != u.text_addr) { off += len; continue; }
    if (len < u.text_len) return 0;
    for (uint32_t k = 0; k < u.text_len; k += FL_CHUNK) {
      uint32_t n = u.text_len - k < FL_CHUNK ? u.text_len - k : FL_CHUNK;
      fl_read(base + off + k, b, n);
      /* the code is read in whole words: its memory allows nothing else */
      for (uint32_t j = 0; j < n; j++)
        if (b[j] != (uint8_t)(u.text[(k + j) / 4] >> (8 * ((k + j) % 4)))) return 0;
    }
    return 1;
  }
  return 0;
}

/* 1 if the board's partition table has the slots where this code writes them. */
static int layout_ok(void) {
  static const struct { uint8_t type, sub; uint32_t off, size; } want[3] = {
    {1, 0x00, UPD_OTADATA, 2 * FL_SECTOR}, {0, 0x10, UPD_SLOT0, UPD_SLOT_SIZE}, {0, 0x11, UPD_SLOT1, UPD_SLOT_SIZE}};
  int found = 0;
  for (uint32_t i = 0; i < 16; i++) {
    uint8_t p[12];
    fl_read(UPD_PARTITIONS + 32 * i, p, sizeof p);
    if (p[0] != 0xAA || p[1] != 0x50) break;
    for (int k = 0; k < 3; k++)
      if (p[2] == want[k].type && p[3] == want[k].sub && le32(p + 4) == want[k].off && le32(p + 8) == want[k].size)
        found |= 1 << k;
  }
  return found == 7;
}

static void new_nonce(void) {
  struct sha256 s;
  uint8_t d[32];
  sha256_init(&s); sha256_add(&s, u.pool, 32); sha256_add(&s, (const uint8_t*)"p", 1); sha256_end(&s, d);
  memcpy(u.pool, d, 32);
  sha256_init(&s); sha256_add(&s, u.pool, 32); sha256_add(&s, (const uint8_t*)"n", 1); sha256_end(&s, d);
  memcpy(u.nonce, d, 8);
}

void upd_stir(uint32_t a, uint32_t b) {
  struct sha256 s;
  uint32_t v[2] = {a, b};
  sha256_init(&s); sha256_add(&s, u.pool, 32); sha256_add(&s, (const uint8_t*)v, 8); sha256_end(&s, u.pool);
}

static uint32_t len_of(const char* s) {
  uint32_t n = 0;
  while (s[n]) n++;
  return n;
}

static int hexval(char c) {
  return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1;
}

/* n bytes of hex at s; the position after them, or 0. */
static const char* unhex(const char* s, const char* e, uint8_t* out, int n) {
  while (s < e && *s == ' ') s++;
  if (e - s < 2 * n) return 0;
  for (int i = 0; i < n; i++, s += 2) {
    int a = hexval(s[0]), b = hexval(s[1]);
    if (a < 0 || b < 0) return 0;
    out[i] = (uint8_t)(a << 4 | b);
  }
  return s;
}

void upd_init(const char* key_hex, int flash_ok, const volatile uint32_t* text,
              uint32_t text_addr, uint32_t text_len) {
  uint8_t pool[32];
  memcpy(pool, u.pool, 32);
  memset(&u, 0, sizeof u);
  memcpy(u.pool, pool, 32);
  u.st.slot = -1;
  u.act = -1;
  uint32_t kl = len_of(key_hex);
  if (!flash_ok || kl != 64 || !unhex(key_hex, key_hex + kl, u.key, 32) || !layout_ok()) return;
  u.ok = 1;
  u.text = text;
  u.text_addr = text_addr;
  u.text_len = text_len;
  read_otadata();
  int by_ota = u.act < 0 ? 0 : (int)((u.e[u.act].seq - 1) & 1);
  if (is_running(slot_base(by_ota))) u.st.slot = (int8_t)by_ota;
  else if (is_running(slot_base(!by_ota))) u.st.slot = (int8_t)!by_ota;
  u.st.pending = u.act >= 0 && u.st.slot == by_ota && u.e[u.act].state == OTA_PENDING;
  new_nonce();
}

static void stop(int err) {
  u.st.phase = UPD_IDLE;
  u.st.err = (uint8_t)err;
  u.buf_len = 0;
  fl_window(1, 0, 0);
  fl_window(2, 0, 0);
}

/* The entry goes into a sector of its own: erased, written, read back. */
static void write_entry(int sector, int phase) {
  u.w_addr = UPD_OTADATA + (uint32_t)sector * FL_SECTOR;
  u.w_step = 0;
  fl_window(1, u.w_addr, FL_SECTOR);
  u.st.phase = (uint8_t)phase;
}

static void entry_step(void) {
  struct ota back;
  switch (u.w_step++) {
    case 0: fl_erase_sector(u.w_addr); return;
    case 1: fl_program(u.w_addr, (const uint8_t*)&u.w, sizeof u.w); return;
    default: break;
  }
  fl_read(u.w_addr, (uint8_t*)&back, sizeof back);
  int good = memcmp(&back, &u.w, sizeof back) == 0, commit = u.st.phase == UPD_COMMIT;
  stop(good ? UPD_E_NONE : UPD_E_FLASH);
  read_otadata();
  if (!good) return;
  if (commit) u.st.reset_due = 1;
  else u.st.pending = 0;
}

void upd_step(uint32_t now, uint32_t gap) {
  if (u.st.phase == UPD_IDLE || u.st.phase == UPD_READY) return;
  if ((uint32_t)(now - u.t_poll) < gap) return;
  u.t_poll = now;
  if (fl_busy()) return;
  switch (u.st.phase) {
    case UPD_ERASE:
      if (u.pos * FL_SECTOR >= u.st.len) { u.st.phase = UPD_RECV; break; }
      fl_erase_sector(u.base + u.pos++ * FL_SECTOR);
      break;
    case UPD_RECV: {
      if (!u.buf_len) break;
      if (u.buf_pos < u.buf_len) {
        uint32_t n = u.buf_len - u.buf_pos < FL_CHUNK ? u.buf_len - u.buf_pos : FL_CHUNK;
        fl_program(u.base + u.st.next + u.buf_pos, u.buf + u.buf_pos, n);
        u.buf_pos += n;
        break;
      }
      u.st.next += u.buf_len;
      u.buf_len = 0;
      if (u.st.next == u.st.len) {
        u.st.phase = UPD_VERIFY;
        u.pos = 0;
        sha256_init(&u.hash);
      }
      break;
    }
    case UPD_VERIFY: {
      uint8_t b[FL_CHUNK], d[32];
      uint32_t n = u.st.len - u.pos < FL_CHUNK ? u.st.len - u.pos : FL_CHUNK;
      fl_read(u.base + u.pos, b, n);
      if (u.pos == 0 && b[0] != 0xE9) { stop(UPD_E_HASH); break; }
      sha256_add(&u.hash, b, n);
      u.pos += n;
      if (u.pos < u.st.len) break;
      sha256_end(&u.hash, d);
      if (memcmp(d, u.sha, 32)) stop(UPD_E_HASH);
      else u.st.phase = UPD_READY;
      break;
    }
    default:
      entry_step();
      break;
  }
}

void upd_second(void) {
  if (u.st.phase == UPD_IDLE || u.st.phase >= UPD_COMMIT) return;
  if (++u.idle_s > IDLE_LIMIT_S) stop(UPD_E_TIMEOUT);
}

/* The code for a command: HMAC of its name, the challenge and what it carries. */
static int authentic(const char* name, const uint8_t* extra, uint32_t extra_len, const uint8_t mac[32]) {
  uint8_t msg[16 + 8 + 36], want[32], diff = 0;
  uint32_t n = len_of(name);
  memcpy(msg, name, n);
  memcpy(msg + n, u.nonce, 8);
  memcpy(msg + n + 8, extra, extra_len);
  hmac_sha256(u.key, 32, msg, n + 8 + extra_len, want);
  for (int i = 0; i < 32; i++) diff |= want[i] ^ mac[i];
  return diff == 0;
}

static void begin(const char* s, const char* e) {
  int32_t len;
  uint8_t ext[36], mac[32];
  if (u.st.phase != UPD_IDLE) { u.st.err = UPD_E_PHASE; return; }
  if (u.st.slot < 0) { u.st.err = UPD_E_SLOT; return; }
  if (u.st.pending) { u.st.err = UPD_E_PENDING; return; }
  s = parse_int(s, e, &len);
  if (!s || len < 64 || (uint32_t)len > UPD_SLOT_SIZE) { u.st.err = UPD_E_SIZE; return; }
  ext[0] = (uint8_t)(len >> 24); ext[1] = (uint8_t)(len >> 16); ext[2] = (uint8_t)(len >> 8); ext[3] = (uint8_t)len;
  s = unhex(s, e, ext + 4, 32);
  if (!s || !unhex(s, e, mac, 32) || !authentic("begin", ext, 36, mac)) { u.st.err = UPD_E_AUTH; return; }
  new_nonce();
  memcpy(u.sha, ext + 4, 32);
  u.base = slot_base(!u.st.slot);
  fl_window(2, u.base, UPD_SLOT_SIZE);
  u.st.len = (uint32_t)len;
  u.st.next = 0;
  u.pos = 0;
  u.buf_len = 0;
  u.idle_s = 0;
  u.st.err = UPD_E_NONE;
  u.st.phase = UPD_ERASE;
}

static void data(const char* s, const char* e) {
  int32_t off, n;
  if (u.st.phase != UPD_RECV) return;
  s = parse_int(s, e, &off);
  if (s) s = parse_int(s, e, &n);
  if (!s || s >= e || *s != '\n' || n <= 0 || n > UPD_CHUNK || e - (s + 1) != n) return;
  if ((uint32_t)off != u.st.next || u.buf_len) return; /* a repeat, or one too early */
  if ((uint32_t)n > u.st.len - u.st.next || ((uint32_t)n != UPD_CHUNK && u.st.next + (uint32_t)n != u.st.len)) {
    u.st.err = UPD_E_OFFSET;
    return;
  }
  memcpy(u.buf, s + 1, (size_t)n);
  u.buf_pos = 0;
  u.buf_len = (uint32_t)n;
  u.idle_s = 0;
}

static void commit(const char* s, const char* e) {
  uint8_t mac[32];
  if (u.st.phase != UPD_READY) { u.st.err = UPD_E_PHASE; return; }
  if (!unhex(s, e, mac, 32) || !authentic("commit", u.sha, 32, mac)) { u.st.err = UPD_E_AUTH; return; }
  new_nonce();
  uint32_t target = (uint32_t)!u.st.slot, seq = u.act < 0 ? target + 1 : u.e[u.act].seq + 1;
  while (((seq - 1) & 1) != target) seq++;
  memset(&u.w, 0xFF, sizeof u.w);
  u.w.seq = seq;
  u.w.state = OTA_NEW;
  u.w.crc = upd_seq_crc(seq);
  write_entry(u.act < 0 ? 0 : !u.act, UPD_COMMIT);
}

static void confirm(const char* s, const char* e) {
  uint8_t mac[32];
  if (u.st.phase != UPD_IDLE || !u.st.pending) { u.st.err = UPD_E_PHASE; return; }
  if (!unhex(s, e, mac, 32) || !authentic("confirm", u.nonce, 0, mac)) { u.st.err = UPD_E_AUTH; return; }
  new_nonce();
  u.w = u.e[u.act];
  u.w.state = OTA_VALID;
  u.st.err = UPD_E_NONE;
  write_entry(u.act, UPD_CONFIRM);
}

static void abort_cmd(const char* s, const char* e) {
  uint8_t mac[32];
  if (u.st.phase == UPD_IDLE || u.st.phase >= UPD_COMMIT) { u.st.err = UPD_E_PHASE; return; }
  if (!unhex(s, e, mac, 32) || !authentic("abort", u.nonce, 0, mac)) { u.st.err = UPD_E_AUTH; return; }
  new_nonce();
  stop(UPD_E_NONE);
}

/* Back through the bootloader: an image on trial is given up this way. */
static void restart(const char* s, const char* e) {
  uint8_t mac[32];
  if (u.st.phase != UPD_IDLE) { u.st.err = UPD_E_PHASE; return; }
  if (!unhex(s, e, mac, 32) || !authentic("restart", u.nonce, 0, mac)) { u.st.err = UPD_E_AUTH; return; }
  new_nonce();
  u.st.reset_due = 1;
}

int upd_cmd(const uint8_t* p, int n, char* out, int max) {
  struct ob o = {out, out + max};
  const char *s = (const char*)p + 2, *e = (const char*)p + n;
  if (u.ok && n >= 2) switch (p[1]) {
    case 'b': begin(s, e); break;
    case 'd': data(s, e); break;
    case 'c': commit(s, e); break;
    case 'k': confirm(s, e); break;
    case 'a': abort_cmd(s, e); break;
    case 'r': restart(s, e); break;
    default: break;
  }
  ob_kv(&o, "upd_ok", u.ok);
  ob_kv(&o, "upd_slot", u.st.slot);
  ob_kv(&o, "upd_seq", u.st.seq);
  ob_kv(&o, "upd_state", u.st.state == 0xFFFFFFFFu ? -1 : (int64_t)u.st.state);
  ob_kv(&o, "upd_pending", u.st.pending);
  ob_kv(&o, "upd_phase", u.st.phase);
  ob_kv(&o, "upd_err", u.st.err);
  ob_kv(&o, "upd_len", u.st.len);
  ob_kv(&o, "upd_next", u.st.next);
  ob_kv(&o, "upd_busy", u.buf_len != 0);
  ob_s(&o, "upd_nonce ");
  for (int i = 0; i < 8; i++) {
    ob_s(&o, (const char[]){"0123456789abcdef"[u.nonce[i] >> 4], 0});
    ob_s(&o, (const char[]){"0123456789abcdef"[u.nonce[i] & 15], 0});
  }
  ob_s(&o, "\n");
  return (int)(o.p - out);
}

const struct upd_stats* upd_get_stats(void) { return &u.st; }
