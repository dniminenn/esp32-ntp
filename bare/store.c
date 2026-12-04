// SPDX-License-Identifier: Unlicense
#include "store.h"
#include "config.h"
#include "flash.h"
#include "tcxo.h"
#include <stddef.h>
#include <string.h>

struct hdr { uint32_t magic, seq, len, crc; };
#define IMG_LEN (sizeof(struct hdr) + sizeof(struct tcxo_table))
#define IMG_CHUNKS ((IMG_LEN + FL_CHUNK - 1) / FL_CHUNK)
_Static_assert(sizeof(struct tcxo_table) == TCXO_BINS * 6 + 24 && offsetof(struct tcxo_table, global_n) == TCXO_BINS * 6 + 20,
               "table layout is the file format");
_Static_assert(IMG_LEN <= FL_SECTOR, "one sector a copy");

enum { S_IDLE, S_ERASE, S_PROG, S_VERIFY };
static struct store_stats st;
static uint8_t img[IMG_CHUNKS * FL_CHUNK];
static uint8_t state, slot, want;
static uint32_t chunk, t_poll, polls, age_s, saved_n;

const struct store_stats* store_get_stats(void) { return &st; }

uint32_t store_crc32(const uint8_t* p, uint32_t n) {
  uint32_t c = 0xFFFFFFFFu;
  while (n--) {
    c ^= *p++;
    for (int i = 0; i < 8; i++) c = (c >> 1) ^ (0xEDB88320u & -(c & 1));
  }
  return ~c;
}

/* Reads one copy into img; returns 1 if it is whole. */
static int read_slot(int s, struct hdr* h) {
  fl_read(STORE_ADDR + (uint32_t)s * FL_SECTOR, img, IMG_LEN);
  memcpy(h, img, sizeof *h);
  return h->magic == STORE_MAGIC && h->len == sizeof(struct tcxo_table) &&
         h->crc == store_crc32(img + sizeof *h, h->len);
}

void store_init(void) {
  memset(&st, 0, sizeof st);
  state = S_IDLE;
  want = 0;
  age_s = 0;
  saved_n = 0;
  slot = 0;
  if (!fl_init(STORE_ADDR, 2 * FL_SECTOR)) return;
  st.ready = 1;
  struct hdr h[2];
  int ok0 = read_slot(0, &h[0]), ok1 = read_slot(1, &h[1]);
  if (!ok0 && !ok1) return;
  int newest = ok0 && ok1 ? (int32_t)(h[1].seq - h[0].seq) > 0 : ok1;
  if (newest == 0) read_slot(0, &h[0]); /* img holds the other one */
  memcpy(tcxo_get_table(), img + sizeof(struct hdr), sizeof(struct tcxo_table));
  tcxo_table_loaded();
  st.loaded = 1;
  st.seq = h[newest].seq;
  slot = (uint8_t)newest;
  saved_n = tcxo_get_table()->global_n;
}

void store_request(void) { want = 1; }

void store_second(void) {
  if (!st.ready || state != S_IDLE) return;
  age_s++;
  uint32_t fresh = tcxo_get_table()->global_n - saved_n;
  if ((want && fresh) || (age_s >= STORE_PERIOD_S && fresh >= STORE_MIN_NEW)) {
    struct hdr h = {STORE_MAGIC, st.seq + 1, sizeof(struct tcxo_table), 0};
    memset(img, 0xFF, sizeof img);
    memcpy(img + sizeof h, tcxo_get_table(), sizeof(struct tcxo_table));
    h.crc = store_crc32(img + sizeof h, h.len);
    memcpy(img, &h, sizeof h);
    /* the older copy is the one given up; with none loaded, either */
    slot = st.seq || st.loaded ? !slot : 0;
    fl_erase_sector(STORE_ADDR + (uint32_t)slot * FL_SECTOR);
    polls = 0;
    state = S_ERASE;
    st.busy = 1;
  }
  want = 0;
}

static void done(int ok) {
  if (ok) {
    st.seq++;
    st.saves++;
    memcpy(&saved_n, img + sizeof(struct hdr) + offsetof(struct tcxo_table, global_n), 4);
  } else {
    st.errors++;
    slot = !slot; /* the good copy is still the other one */
  }
  age_s = 0;
  state = S_IDLE;
  st.busy = 0;
}

void store_step(uint32_t now) {
  if (state == S_IDLE) return;
  if ((uint32_t)(now - t_poll) < TICK_HZ / 5000) return; /* 200 us apart */
  t_poll = now;
  uint32_t base = STORE_ADDR + (uint32_t)slot * FL_SECTOR;
  if (++polls > 50000) { done(0); return; } /* ten seconds: the chip is stuck */
  if (fl_busy()) return;
  switch (state) {
    case S_ERASE:
      chunk = IMG_CHUNKS; /* the header goes last: without it the copy is void */
      state = S_PROG;
      /* fall through */
    case S_PROG:
      if (chunk == 0) { state = S_VERIFY; break; }
      chunk--;
      fl_program(base + chunk * FL_CHUNK, img + chunk * FL_CHUNK, FL_CHUNK);
      break;
    default: { /* S_VERIFY */
      uint8_t back[FL_CHUNK];
      fl_read(base + chunk * FL_CHUNK, back, FL_CHUNK);
      if (memcmp(back, img + chunk * FL_CHUNK, FL_CHUNK)) { done(0); break; }
      if (++chunk == IMG_CHUNKS) done(1);
      break;
    }
  }
}
