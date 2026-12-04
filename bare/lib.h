// SPDX-License-Identifier: Unlicense
#pragma once
#include <stddef.h>
#include <stdint.h>

/* bounded text output: writes stop silently at the end of the buffer */
struct ob { char* p; char* e; };
void ob_s(struct ob* o, const char* s);
void ob_d(struct ob* o, int64_t v);
void ob_x(struct ob* o, uint32_t v);
void ob_kv(struct ob* o, const char* k, int64_t v);
/* Returns the position after the number, or 0 if there is none. */
const char* parse_int(const char* s, const char* e, int32_t* v);
