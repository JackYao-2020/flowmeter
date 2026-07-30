/**
 * @file    ringbuf.c
 * @brief   浮点环形缓冲实现
 */
#include "ringbuf.h"

void ringf_init(ringf_t *r, float *storage, uint32_t size_pow2)
{
    r->buf   = storage;
    r->size  = size_pow2;
    r->mask  = size_pow2 - 1u;
    r->head  = 0u;
    r->count = 0u;
}

void ringf_push(ringf_t *r, float v)
{
    r->buf[r->head] = v;
    r->head = (r->head + 1u) & r->mask;
    if (r->count < r->size) {
        r->count++;
    }
}

bool ringf_latest(const ringf_t *r, float *out, uint32_t n)
{
    uint32_t start;
    uint32_t i;

    if (r->count < n) {
        return false;
    }
    start = (r->head - n) & r->mask;
    for (i = 0u; i < n; i++) {
        out[i] = r->buf[(start + i) & r->mask];
    }
    return true;
}
