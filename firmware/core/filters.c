/**
 * @file    filters.c
 * @brief   滤波与抽取实现
 */
#include <math.h>
#include <string.h>
#include "filters.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

void hpf1_init(hpf1_t *f, float fc_hz, float fs_hz)
{
    f->a  = 1.0f / (1.0f + 2.0f * (float)M_PI * fc_hz / fs_hz);
    f->x1 = 0.0f;
    f->y1 = 0.0f;
}

float hpf1_step(hpf1_t *f, float x)
{
    float y = f->a * (f->y1 + x - f->x1);
    f->x1 = x;
    f->y1 = y;
    return y;
}

void lpf1_init(lpf1_t *f, float fc_hz, float fs_hz)
{
    f->k = 2.0f * (float)M_PI * fc_hz / fs_hz;
    if (f->k > 1.0f) {
        f->k = 1.0f;
    }
    f->y = 0.0f;
}

float lpf1_step(lpf1_t *f, float x)
{
    f->y += f->k * (x - f->y);
    return f->y;
}

void decim_init(decim_t *d)
{
    memset(d, 0, sizeof(*d));
}

bool decim_push(decim_t *d, float x, float *y)
{
    float m1;

    /* 第一级 MA(N) */
    d->sum1 += x - d->ma1[d->i1];
    d->ma1[d->i1] = x;
    d->i1 = (uint8_t)((d->i1 + 1u) % FLW_DECIM_FACTOR);
    m1 = d->sum1 / (float)FLW_DECIM_FACTOR;

    /* 第二级 MA(N) */
    d->sum2 += m1 - d->ma2[d->i2];
    d->ma2[d->i2] = m1;
    d->i2 = (uint8_t)((d->i2 + 1u) % FLW_DECIM_FACTOR);

    /* N 倍降采样 */
    if (++d->phase >= FLW_DECIM_FACTOR) {
        d->phase = 0u;
        *y = d->sum2 / (float)FLW_DECIM_FACTOR;
        return true;
    }
    return false;
}
