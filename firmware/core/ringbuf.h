/**
 * @file    ringbuf.h
 * @brief   浮点环形缓冲(单写单读, 容量为 2 的幂) - 纯 C, 平台无关
 */
#ifndef FLW_RINGBUF_H
#define FLW_RINGBUF_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float   *buf;
    uint32_t size;      /* 必须为 2 的幂 */
    uint32_t mask;
    uint32_t head;      /* 下一写入位置 */
    uint32_t count;     /* 累计写入数(饱和于 size) */
} ringf_t;

/** @brief 初始化, storage 长度必须等于 size_pow2(2 的幂) */
void ringf_init(ringf_t *r, float *storage, uint32_t size_pow2);

/** @brief 写入一个样本(满则覆盖最旧) */
void ringf_push(ringf_t *r, float v);

/**
 * @brief  拷贝最近 n 个样本(时间正序: out[0] 最旧, out[n-1] 最新)
 * @return false = 数据量不足 n
 */
bool ringf_latest(const ringf_t *r, float *out, uint32_t n);

#endif /* FLW_RINGBUF_H */
