// SPDX-License-Identifier: Unlicense
// The update against a flash chip in memory and the bootloader's own rules
// for choosing a slot (ESP-IDF bootloader_utility.c, built with app rollback).
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "flash.h"
#include "lib.h"
#include "sha256.h"
#include "update.h"

#define FLASH_SIZE 0x200000
static uint8_t chip[FLASH_SIZE];
static uint32_t lo[FL_WINDOWS], hi[FL_WINDOWS];
static int busy, writes;

int fl_init(uint32_t base, uint32_t size) { memset(hi, 0, sizeof hi); fl_window(0, base, size); return 1; }
void fl_window(int i, uint32_t base, uint32_t size) { lo[i] = base; hi[i] = size ? base + size : 0; }
static int writable(uint32_t a, uint32_t n) {
  for (int i = 0; i < FL_WINDOWS; i++)
    if (hi[i] && a >= lo[i] && a + n <= hi[i]) return 1;
  return 0;
}
void fl_read(uint32_t a, uint8_t* b, uint32_t n) { assert(!busy && a + n <= FLASH_SIZE); memcpy(b, chip + a, n); }
int fl_busy(void) { if (busy) { busy--; return 1; } return 0; }
void fl_erase_sector(uint32_t a) {
  assert(!busy && a % FL_SECTOR == 0);
  if (!writable(a, FL_SECTOR)) return;
  memset(chip + a, 0xFF, FL_SECTOR); busy = 3; writes++;
}
void fl_program(uint32_t a, const uint8_t* b, uint32_t n) {
  assert(!busy && n && n <= FL_CHUNK && (a & 255) + n <= 256);
  if (!writable(a, n)) return;
  for (uint32_t i = 0; i < n; i++) chip[a + i] &= b[i];
  busy = 1; writes++;
}
uint32_t fl_id(void) { return 1; }

struct ota { uint32_t seq; uint8_t label[20]; uint32_t state, crc; };
static struct ota* ent(int i) { return (struct ota*)(chip + UPD_OTADATA + i * FL_SECTOR); }
static int ent_ok(const struct ota* e) {
  return e->seq != 0xFFFFFFFFu && e->state != 3 && e->state != 4 && e->crc == upd_seq_crc(e->seq);
}

/* An image: a header, a segment of read-only data and one of code. */
#define TEXT_ADDR 0x40080000u
static uint32_t make_image(uint8_t* img, const uint32_t* text, uint32_t words, uint8_t fill) {
  uint32_t n = 0;
  memset(img, 0, 24); img[0] = 0xE9; img[1] = 2; n = 24;
  uint32_t a = 0x3F400020, l = 40;
  memcpy(img + n, &a, 4); memcpy(img + n + 4, &l, 4); memset(img + n + 8, fill, l); n += 8 + l;
  a = TEXT_ADDR; l = words * 4;
  memcpy(img + n, &a, 4); memcpy(img + n + 4, &l, 4); memcpy(img + n + 8, text, l); n += 8 + l;
  while (n % 16 != 15) img[n++] = 0;
  img[n++] = fill;
  struct sha256 s; sha256_init(&s); sha256_add(&s, img, n); sha256_end(&s, img + n);
  return n + 32;
}
/* The bootloader takes an image whose appended hash is right. */
static int image_ok(uint32_t base) {
  uint8_t d[32];
  if (chip[base] != 0xE9) return 0;
  uint32_t n = 24;
  for (int i = 0; i < chip[base + 1]; i++) { uint32_t l; memcpy(&l, chip + base + n + 4, 4); n += 8 + l; if (n > UPD_SLOT_SIZE) return 0; }
  n = (n + 16) & ~15u;
  struct sha256 s; sha256_init(&s); sha256_add(&s, chip + base, n); sha256_end(&s, d);
  return memcmp(d, chip + base + n, 32) == 0;
}
static void put_entry(int i, struct ota e) { memcpy(ent(i), &e, sizeof e); }
/* What starts after a reset: 0, 1, or -1 for nothing. */
static int boot(void) {
  int initial = 0, idx = 0;
  for (int i = 0; i < 2; i++)
    if (ent(i)->state == 1) { struct ota e = *ent(i); e.state = 4; memset(ent(i), 0xFF, FL_SECTOR); put_entry(i, e); }
  int a = ent_ok(ent(0)), b = ent_ok(ent(1));
  if (!a && !b) {
    initial = (ent(0)->seq == 0xFFFFFFFFu || ent(0)->crc != upd_seq_crc(ent(0)->seq)) &&
              (ent(1)->seq == 0xFFFFFFFFu || ent(1)->crc != upd_seq_crc(ent(1)->seq));
  } else {
    int act = a && b ? ent(1)->seq > ent(0)->seq : a ? 0 : 1;
    idx = (int)((ent(act)->seq - 1) % 2);
    if (ent(act)->state == 0) { struct ota e = *ent(act); e.state = 1; memset(ent(act), 0xFF, FL_SECTOR); put_entry(act, e); }
  }
  for (int k = 0; k < 2; k++) {
    int i = k == 0 ? idx : !idx;
    if (k == 1 && idx == 0) i = 1;
    if (!image_ok(i ? UPD_SLOT1 : UPD_SLOT0)) continue;
    if (initial) {
      struct ota e; memset(&e, 0xFF, sizeof e); e.seq = (uint32_t)i + 1; e.state = 2; e.crc = upd_seq_crc(e.seq);
      memset(ent(0), 0xFF, FL_SECTOR); put_entry(0, e);
    }
    return i;
  }
  return -1;
}

static const char KEY[] = "000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f";
static uint8_t key[32];
static char reply[600];
static uint32_t now;

static long field(const char* k) {
  char pat[40]; snprintf(pat, sizeof pat, "%s ", k);
  char* p = strstr(reply, pat); assert(p);
  return strtol(p + strlen(pat), 0, 10);
}
static void nonce(uint8_t out[8]) {
  char* p = strstr(reply, "upd_nonce "); assert(p); p += 10;
  for (int i = 0; i < 8; i++) { unsigned v; sscanf(p + 2 * i, "%2x", &v); out[i] = (uint8_t)v; }
}
static void cmd(const char* text, const uint8_t* bin, int bn) {
  static uint8_t pkt[1600];
  int n = (int)strlen(text);
  memcpy(pkt, text, n);
  if (bin) memcpy(pkt + n, bin, bn), n += bn;
  int r = upd_cmd(pkt, n, reply, sizeof reply - 1);
  reply[r] = 0;
}
static void run(int passes) { for (int i = 0; i < passes; i++) upd_step(now += 100, 50); }
static void mac_hex(char* out, const char* name, const uint8_t* extra, uint32_t el, const uint8_t* k) {
  uint8_t msg[80], n8[8], m[32];
  uint32_t n = (uint32_t)strlen(name);
  nonce(n8); memcpy(msg, name, n); memcpy(msg + n, n8, 8); memcpy(msg + n + 8, extra, el);
  hmac_sha256(k, 32, msg, n + 8 + el, m);
  for (int i = 0; i < 32; i++) sprintf(out + 2 * i, "%02x", m[i]);
}
static void begin_text(char* out, const uint8_t* img, uint32_t len, const uint8_t* k) {
  uint8_t ext[36]; char sh[65], mh[65];
  ext[0] = (uint8_t)(len >> 24); ext[1] = (uint8_t)(len >> 16); ext[2] = (uint8_t)(len >> 8); ext[3] = (uint8_t)len;
  struct sha256 s; sha256_init(&s); sha256_add(&s, img, len); sha256_end(&s, ext + 4);
  for (int i = 0; i < 32; i++) sprintf(sh + 2 * i, "%02x", ext[4 + i]);
  cmd("U?", 0, 0);
  mac_hex(mh, "begin", ext, 36, k);
  sprintf(out, "Ub %u %s %s", len, sh, mh);
}
/* The whole transfer up to the point where the slot holds the image. */
static void push(const uint8_t* img, uint32_t len, int corrupt) {
  char t[300];
  begin_text(t, img, len, key);
  cmd(t, 0, 0);
  assert(field("upd_err") == 0 && field("upd_phase") == UPD_ERASE);
  /* data is not taken while the slot is being erased */
  cmd("Ud 0 64\n", img, 64);
  run(2000);
  cmd("U?", 0, 0);
  assert(field("upd_phase") == UPD_RECV && field("upd_next") == 0);
  for (uint32_t off = 0; off < len;) {
    uint32_t n = len - off < UPD_CHUNK ? len - off : UPD_CHUNK;
    uint8_t b[UPD_CHUNK];
    memcpy(b, img + off, n);
    if (corrupt && off == 0) b[30] ^= 1;
    sprintf(t, "Ud %u %u\n", off, n);
    cmd(t, b, (int)n);
    /* sent again while it is being written: taken once */
    cmd(t, b, (int)n);
    assert(field("upd_next") == (long)off && field("upd_busy") == 1);
    run(200);
    cmd(t, b, (int)n); /* and a late repeat is not taken at all */
    assert(field("upd_next") == (long)(off + n) && field("upd_busy") == 0);
    off += n;
  }
  run(5000);
  cmd("U?", 0, 0);
}
static void commit_cmd(const uint8_t* img, uint32_t len) {
  char t[200], mh[65]; uint8_t d[32];
  struct sha256 s; sha256_init(&s); sha256_add(&s, img, len); sha256_end(&s, d);
  cmd("U?", 0, 0); mac_hex(mh, "commit", d, 32, key);
  sprintf(t, "Uc %s", mh); cmd(t, 0, 0);
}
static void simple(const char* name, char letter) {
  char t[200], mh[65];
  cmd("U?", 0, 0); mac_hex(mh, name, key, 0, key);
  sprintf(t, "U%c %s", letter, mh); cmd(t, 0, 0);
}

int main(void) {
  static uint8_t img_a[70000], img_b[70000], img_c[70000];
  static uint32_t text_a[9000], text_b[9001], text_c[8000];
  for (int i = 0; i < 32; i++) key[i] = (uint8_t)i;
  for (int i = 0; i < 9001; i++) { text_a[i % 9000] = (uint32_t)i * 2654435761u; text_b[i] = (uint32_t)i * 40503u + 7; text_c[i % 8000] = (uint32_t)i + 99; }
  uint32_t la = make_image(img_a, text_a, 9000, 0xA1), lb = make_image(img_b, text_b, 9001, 0xB2), lc = make_image(img_c, text_c, 8000, 0xC3);

  assert(upd_seq_crc(1) == 0x4743989Au); /* the value in every fresh otadata */

  /* as flashed over the serial port: one image, blank otadata */
  memset(chip, 0xFF, sizeof chip);
  memcpy(chip + UPD_SLOT0, img_a, la);
  /* a board that still has the single-application layout takes no update */
  static const uint8_t one_app[32] = {0xAA, 0x50, 0, 0, 0, 0, 1, 0, 0, 0, 0x1F, 0};
  memcpy(chip + UPD_PARTITIONS, one_app, 32);
  fl_init(0x1FE000, 2 * FL_SECTOR);
  upd_init(KEY, 1, text_a, TEXT_ADDR, sizeof text_a);
  cmd("U?", 0, 0);
  assert(field("upd_ok") == 0);
  static const uint8_t table[3][12] = {{0xAA, 0x50, 1, 0, 0, 0xD0, 0, 0, 0, 0x20, 0, 0},
                                       {0xAA, 0x50, 0, 0x10, 0, 0, 1, 0, 0, 0, 0x0F, 0},
                                       {0xAA, 0x50, 0, 0x11, 0, 0, 0x10, 0, 0, 0, 0x0F, 0}};
  for (int i = 0; i < 3; i++) { memset(chip + UPD_PARTITIONS + 32 * i, 0, 32); memcpy(chip + UPD_PARTITIONS + 32 * i, table[i], 12); }
  memcpy(chip + 0x1FE000, "table", 5);
  assert(boot() == 0 && ent(0)->seq == 1 && ent(0)->state == 2);
  fl_init(0x1FE000, 2 * FL_SECTOR);
  upd_init(KEY, 1, text_a, TEXT_ADDR, sizeof text_a);
  cmd("U?", 0, 0);
  assert(field("upd_ok") == 1 && field("upd_slot") == 0 && field("upd_pending") == 0 && field("upd_seq") == 1 && field("upd_state") == 2);

  /* without the key nothing is touched, and an old code is worth nothing later */
  char t[300], old[300];
  uint8_t wrong[32] = {9};
  writes = 0;
  begin_text(t, img_b, lb, wrong); cmd(t, 0, 0);
  assert(field("upd_err") == UPD_E_AUTH && field("upd_phase") == UPD_IDLE);
  cmd("Ub 100000000 00 00", 0, 0); assert(field("upd_err") == UPD_E_SIZE);
  cmd("Ub", 0, 0); cmd("U", 0, 0); cmd("Uc", 0, 0); cmd("Uk", 0, 0); cmd("Ua", 0, 0); cmd("Ud 0 5\nabcde", 0, 0);
  run(100);
  assert(writes == 0);
  begin_text(old, img_b, lb, key);

  /* an image that arrives damaged is not selected */
  push(img_b, lb, 1);
  assert(field("upd_phase") == UPD_IDLE && field("upd_err") == UPD_E_HASH);
  commit_cmd(img_b, lb);
  assert(field("upd_err") == UPD_E_PHASE && boot() == 0);
  cmd(old, 0, 0);
  assert(field("upd_err") == UPD_E_AUTH && field("upd_phase") == UPD_IDLE);

  /* a transfer given up, then the whole thing */
  begin_text(t, img_b, lb, key); cmd(t, 0, 0); run(50);
  simple("abort", 'a');
  assert(field("upd_phase") == UPD_IDLE && field("upd_err") == 0);
  push(img_b, lb, 0);
  assert(field("upd_phase") == UPD_READY && field("upd_err") == 0);
  assert(memcmp(chip + UPD_SLOT1, img_b, lb) == 0 && memcmp(chip + UPD_SLOT0, img_a, la) == 0);
  assert(ent(1)->seq == 0xFFFFFFFFu);
  commit_cmd(img_c, lc); /* a code for another image */
  assert(field("upd_err") == UPD_E_AUTH && field("upd_phase") == UPD_READY);
  commit_cmd(img_b, lb);
  assert(field("upd_phase") == UPD_COMMIT && !upd_get_stats()->reset_due);
  run(20);
  assert(upd_get_stats()->reset_due && ent(1)->seq == 2 && ent(1)->state == 0 && ent(1)->crc == upd_seq_crc(2));
  assert(ent(0)->seq == 1 && memcmp(chip + 0x1FE000, "table", 5) == 0);

  /* tried once; left unconfirmed, the next restart is the old image again */
  assert(boot() == 1 && ent(1)->state == 1);
  fl_init(0x1FE000, 2 * FL_SECTOR);
  upd_init(KEY, 1, text_b, TEXT_ADDR, sizeof text_b);
  cmd("U?", 0, 0);
  assert(field("upd_slot") == 1 && field("upd_pending") == 1 && field("upd_seq") == 2);
  begin_text(t, img_c, lc, key); cmd(t, 0, 0);
  assert(field("upd_err") == UPD_E_PENDING && field("upd_phase") == UPD_IDLE);
  assert(boot() == 0 && ent(1)->state == 4);
  fl_init(0x1FE000, 2 * FL_SECTOR);
  upd_init(KEY, 1, text_a, TEXT_ADDR, sizeof text_a);
  cmd("U?", 0, 0);
  assert(field("upd_slot") == 0 && field("upd_pending") == 0 && field("upd_seq") == 1);
  simple("confirm", 'k');
  assert(field("upd_err") == UPD_E_PHASE);
  cmd("Ur 00", 0, 0);
  assert(field("upd_err") == UPD_E_AUTH && !upd_get_stats()->reset_due);
  simple("restart", 'r');
  assert(upd_get_stats()->reset_due);
  fl_init(0x1FE000, 2 * FL_SECTOR);
  upd_init(KEY, 1, text_a, TEXT_ADDR, sizeof text_a);

  /* again, and confirmed this time */
  push(img_b, lb, 0);
  commit_cmd(img_b, lb); run(20);
  assert(upd_get_stats()->reset_due && ent(1)->seq == 2 && ent(1)->state == 0);
  assert(boot() == 1);
  fl_init(0x1FE000, 2 * FL_SECTOR);
  upd_init(KEY, 1, text_b, TEXT_ADDR, sizeof text_b);
  cmd("Uk 00", 0, 0); assert(field("upd_err") == UPD_E_AUTH && field("upd_pending") == 1);
  simple("confirm", 'k');
  assert(field("upd_phase") == UPD_CONFIRM);
  run(20);
  cmd("U?", 0, 0);
  assert(field("upd_pending") == 0 && field("upd_state") == 2 && field("upd_phase") == UPD_IDLE && !upd_get_stats()->reset_due);
  assert(boot() == 1 && boot() == 1);

  /* the next image goes to the first slot, with a sequence number above both */
  push(img_c, lc, 0);
  assert(memcmp(chip + UPD_SLOT0, img_c, lc) == 0 && memcmp(chip + UPD_SLOT1, img_b, lb) == 0);
  commit_cmd(img_c, lc); run(20);
  assert(ent(0)->seq == 3 && ent(0)->state == 0 && ent(1)->seq == 2);
  assert(boot() == 0);
  fl_init(0x1FE000, 2 * FL_SECTOR);
  upd_init(KEY, 1, text_c, TEXT_ADDR, sizeof text_c);
  simple("confirm", 'k'); run(20);
  assert(boot() == 0);

  /* the bootloader fell back from a slot it could not load: go by what is running */
  chip[UPD_SLOT0 + 200] ^= 0x10;
  assert(boot() == 1);
  fl_init(0x1FE000, 2 * FL_SECTOR);
  upd_init(KEY, 1, text_b, TEXT_ADDR, sizeof text_b);
  cmd("U?", 0, 0);
  assert(field("upd_slot") == 1 && field("upd_pending") == 0 && field("upd_seq") == 3);
  push(img_a, la, 0);
  assert(memcmp(chip + UPD_SLOT0, img_a, la) == 0);
  commit_cmd(img_a, la); run(20);
  assert(ent(1)->seq == 5 && boot() == 0);

  /* neither slot holds this code: nothing may be written */
  fl_init(0x1FE000, 2 * FL_SECTOR);
  upd_init(KEY, 1, text_c, TEXT_ADDR, sizeof text_c);
  begin_text(t, img_b, lb, key); cmd(t, 0, 0);
  assert(field("upd_slot") == -1 && field("upd_err") == UPD_E_SLOT);
  /* and no key, no update */
  upd_init("abc", 1, text_a, TEXT_ADDR, sizeof text_a);
  cmd("U?", 0, 0);
  assert(field("upd_ok") == 0);

  /* a transfer that stops is dropped */
  fl_init(0x1FE000, 2 * FL_SECTOR);
  upd_init(KEY, 1, text_a, TEXT_ADDR, sizeof text_a);
  simple("confirm", 'k'); run(20);
  begin_text(t, img_b, lb, key); cmd(t, 0, 0); run(2000);
  for (int i = 0; i < 125; i++) upd_second();
  cmd("U?", 0, 0);
  assert(field("upd_phase") == UPD_IDLE && field("upd_err") == UPD_E_TIMEOUT);
  printf("update tests passed\n");
  return 0;
}
