/**
 * @file    xcorr.c
 * @brief   GCC-PHAT 实现
 *
 * 技巧: 两条实序列打包为一条复序列 z = x' + j*y' 做单次 FFT,
 * 利用共轭对称性拆出 X、Y —— FFT 次数从 2 次降为 1 次, 且互谱就地
 * 覆盖 Z 缓冲, 全程只用一块 FLW_XCORR_FFT_N 复数工作区(64KB@8192)。
 * 嵌入式落地: H7 放 AXI SRAM; F407 需将窗口减半或改 q15。
 */
#include <math.h>
#include "flw_config.h"
#include "fft.h"
#include "xcorr.h"

static cplx_t s_work[FLW_XCORR_FFT_N];

bool xcorr_gcc_phat(const float *x, const float *y, uint32_t n,
                    uint32_t lag_min, uint32_t lag_max,
                    float *lag_out, float *rho_out)
{
    const uint32_t n2 = 2u * n;
    uint32_t i, k, k0;
    float mx = 0.0f, my = 0.0f;
    float mag_sum = 0.0f, eps;
    float peak;
    float delta = 0.0f;

    if ((n == 0u) || (n & (n - 1u)) || (n2 > FLW_XCORR_FFT_N) ||
        (lag_min >= lag_max) || (lag_max >= n) ||
        (lag_out == 0) || (rho_out == 0)) {
        return false;
    }

    /* ---- 1. 去均值并打包 z = x' + j*y', 零填充至 2n ---- */
    for (i = 0u; i < n; i++) {
        mx += x[i];
        my += y[i];
    }
    mx /= (float)n;
    my /= (float)n;
    for (i = 0u; i < n; i++) {
        s_work[i].re = x[i] - mx;
        s_work[i].im = y[i] - my;
    }
    for (i = n; i < n2; i++) {
        s_work[i].re = 0.0f;
        s_work[i].im = 0.0f;
    }

    /* ---- 2. 单次前向 FFT ---- */
    fft_cplx(s_work, n2, false);

    /* ---- 3. 拆出 X/Y, 计算互谱 G = conj(X)*Y (先不白化, 统计幅度) ----
     * X[k] = (Z[k]+conj(Z[n2-k]))/2, Y[k] = (Z[k]-conj(Z[n2-k]))/(2j)
     * 实序列 => G[n2-k] = conj(G[k]), 只需处理 k = 0..n2/2            */
    for (k = 0u; k <= n2 / 2u; k++) {
        uint32_t km = (n2 - k) & (n2 - 1u);
        float zr = s_work[k].re, zi = s_work[k].im;
        float ur = s_work[km].re, ui = s_work[km].im;
        float xr = 0.5f * (zr + ur);
        float xi = 0.5f * (zi - ui);
        float yr = 0.5f * (zi + ui);
        float yi = -0.5f * (zr - ur);
        /* G = conj(X)*Y */
        float gr = xr * yr + xi * yi;
        float gi = xr * yi - xi * yr;

        s_work[k].re = gr;
        s_work[k].im = gi;
        if (km != k) {
            s_work[km].re = gr;
            s_work[km].im = -gi;
        }
        mag_sum += sqrtf(gr * gr + gi * gi);
    }

    /* ---- 4. PHAT 白化: G /= (|G| + eps), eps 防除零兼弱抑噪 ---- */
    eps = 1.0e-3f * mag_sum / (float)(n2 / 2u + 1u) + 1.0e-20f;
    for (k = 0u; k < n2; k++) {
        float m = sqrtf(s_work[k].re * s_work[k].re +
                        s_work[k].im * s_work[k].im) + eps;
        s_work[k].re /= m;
        s_work[k].im /= m;
    }

    /* ---- 5. IFFT 得广义相关函数 r[m] (实部) ---- */
    fft_cplx(s_work, n2, true);

    /* ---- 6. 物理限幅峰值搜索 ---- */
    k0 = lag_min;
    peak = s_work[lag_min].re;
    for (k = lag_min + 1u; k <= lag_max; k++) {
        if (s_work[k].re > peak) {
            peak = s_work[k].re;
            k0 = k;
        }
    }

    /* ---- 7. 抛物线插值(亚采样精度), 边界处退化为整数滞后 ---- */
    if ((k0 > lag_min) && (k0 < lag_max)) {
        float r_m = s_work[k0 - 1u].re;
        float r_0 = s_work[k0].re;
        float r_p = s_work[k0 + 1u].re;
        float den = r_m - 2.0f * r_0 + r_p;
        if (den < -1.0e-20f) {
            delta = 0.5f * (r_m - r_p) / den;
            if (delta > 0.5f)  { delta = 0.5f;  }
            if (delta < -0.5f) { delta = -0.5f; }
        }
    }
    *lag_out = (float)k0 + delta;

    /* ---- 8. 置信度: 未白化的时域归一化互相关(在整数滞后 k0 处) ---- */
    {
        float num = 0.0f, ex = 0.0f, ey = 0.0f;
        float xv, yv;
        for (i = 0u; i + k0 < n; i++) {
            xv = x[i] - mx;
            yv = y[i + k0] - my;
            num += xv * yv;
            ex  += xv * xv;
            ey  += yv * yv;
        }
        if ((ex > 0.0f) && (ey > 0.0f)) {
            *rho_out = num / sqrtf(ex * ey);
        } else {
            *rho_out = 0.0f;
        }
    }
    return true;
}
