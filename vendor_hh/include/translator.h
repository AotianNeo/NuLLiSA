#pragma once
#include "../CEngine/include/translator.h"

// Bind immutable, page-aligned CODE ending at 4 GiB before starting workers.
// The caller owns the bytes and must quiesce translation before unbinding.
void tr_bind_xip(const uint8_t *p, uint64_t first);
const uint8_t *tr_code_at(uint64_t gpa);

enum {
    TR_TAIL_PATCHED = 1,
    TR_TAIL_INVALID = 0,
    TR_TAIL_EXHAUSTED_P0 = -1,
    TR_TAIL_EXHAUSTED_P1 = -2,
};
int tr_lookup_tail_ex(uint64_t site, uint64_t target);
