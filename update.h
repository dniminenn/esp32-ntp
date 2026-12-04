// SPDX-License-Identifier: Unlicense
// A new image over the network. It is written to the slot that is not running
// and checked against a hash only the holder of the key can announce. The
// bootloader then tries it once and returns to the old slot unless the new
// image is confirmed: it must be one built with app rollback.
#pragma once
#include <stdint.h>

/* the layout tools/parttable.py writes */
#define UPD_PARTITIONS 0x8000u
#define UPD_OTADATA 0xD000u
#define UPD_SLOT0 0x10000u
#define UPD_SLOT1 0x100000u
#define UPD_SLOT_SIZE 0xF0000u
#define UPD_CHUNK 1024

enum { UPD_IDLE, UPD_ERASE, UPD_RECV, UPD_VERIFY, UPD_READY, UPD_COMMIT, UPD_CONFIRM };
enum {
  UPD_E_NONE,
  UPD_E_AUTH,    /* the code does not match */
  UPD_E_PHASE,   /* not now */
  UPD_E_SIZE,
  UPD_E_OFFSET,
  UPD_E_FLASH,   /* what was written does not read back */
  UPD_E_HASH,    /* the slot does not hold the announced image */
  UPD_E_PENDING, /* the running image is on trial: confirm it first */
  UPD_E_SLOT,    /* neither slot holds what is running */
  UPD_E_TIMEOUT
};

struct upd_stats {
  int8_t slot;         /* the running slot, -1 unknown */
  uint8_t pending;     /* the running image is on trial */
  uint8_t phase, err;
  uint8_t reset_due;   /* the new slot is selected: restart */
  uint32_t seq, state; /* of the otadata entry in force */
  uint32_t len, next;
};

/* key_hex: 64 hex digits. text: the running code in memory, word by word,
 * and the address its image segment loads to. Call after fl_init(). */
void upd_init(const char* key_hex, int flash_ok, const volatile uint32_t* text,
              uint32_t text_addr, uint32_t text_len);
/* Anything unpredictable, for the challenge. */
void upd_stir(uint32_t a, uint32_t b);
/* Every pass of the main loop: at most one short flash transaction. */
void upd_step(uint32_t now_tick, uint32_t gap_ticks);
void upd_second(void);
/* A datagram that starts with 'U'. Writes the reply, returns its length. */
int upd_cmd(const uint8_t* p, int n, char* out, int max);
const struct upd_stats* upd_get_stats(void);
/* The value the bootloader expects beside a sequence number. */
uint32_t upd_seq_crc(uint32_t seq);
