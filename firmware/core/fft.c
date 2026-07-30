/**
 * @file    fft.c
 * @brief   基2迭代 FFT 实现(旋转因子用 double 递推, 8192 点误差 ~1e-5)
 */
#include <math.h>
#include "fft.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

void fft_cplx(cplx_t *a, uint32_t n, bool inverse)
{
    uint32_t i, j, len;

    /* 位反转重排 */
    j = 0u;
    for (i = 1u; i < n; i++) {
        uint32_t bit = n >> 1;
        while (j & bit) {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if (i < j) {
            cplx_t t = a[i];
            a[i] = a[j];
            a[j] = t;
        }
    }

    /* 蝶形运算 */
    for (len = 2u; len <= n; len <<= 1) {
        double ang = 2.0 * M_PI / (double)len * (inverse ? 1.0 : -1.0);
        double wr = cos(ang);
        double wi = sin(ang);

        for (i = 0u; i < n; i += len) {
            double cur_r = 1.0;
            double cur_i = 0.0;
            for (j = 0u; j < len / 2u; j++) {
                cplx_t *p = &a[i + j];
                cplx_t *q = &a[i + j + len / 2u];
                float vr = (float)(q->re * cur_r - q->im * cur_i);
                float vi = (float)(q->re * cur_i + q->im * cur_r);
                q->re = p->re - vr;
                q->im = p->im - vi;
                p->re += vr;
                p->im += vi;
                {
                    double nr = cur_r * wr - cur_i * wi;
                    cur_i = cur_r * wi + cur_i * wr;
                    cur_r = nr;
                }
            }
        }
    }

    if (inverse) {
        float s = 1.0f / (float)n;
        for (i = 0u; i < n; i++) {
            a[i].re *= s;
            a[i].im *= s;
        }
    }
}
