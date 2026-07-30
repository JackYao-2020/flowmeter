/**
 * @file    test_xcorr.c
 * @brief   PC 端单元测试: 抽取器 / GCC-PHAT / 4通道重构 / 测速 / 融合
 * @note    构建: cd firmware/tests && make
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include "flw_config.h"
#include "filters.h"
#include "ringbuf.h"
#include "recon.h"
#include "xcorr.h"
#include "velocity.h"
#include "fusion.h"

static int g_fail;

#define CHECK(cond, msg) do { \
    if (cond) { printf("  [PASS] %s\n", msg); } \
    else      { printf("  [FAIL] %s\n", msg); g_fail++; } \
} while (0)

/* xorshift 伪随机(可复现) */
static uint32_t s_rng = 0x12345678u;
static float frand(void)
{
    s_rng ^= s_rng << 13;
    s_rng ^= s_rng >> 17;
    s_rng ^= s_rng << 5;
    return ((float)(s_rng & 0xFFFFFFu) / 8388608.0f) - 1.0f; /* [-1,1) */
}

/* 生成带限噪声源(3 级 EMA 低通, 模拟奶流扰动信号) */
static void gen_bandlimited(float *dst, uint32_t n)
{
    float y1 = 0.0f, y2 = 0.0f, y3 = 0.0f;
    uint32_t i;
    for (i = 0u; i < n; i++) {
        y1 += 0.4f * (frand() - y1);
        y2 += 0.4f * (y1 - y2);
        y3 += 0.4f * (y2 - y3);
        dst[i] = y3;
    }
}

#define SRC_LEN  (FLW_XCORR_NWIN_MAX + 2048u)
static float s_src[SRC_LEN];
static float s_x[FLW_XCORR_NWIN_MAX];
static float s_y[FLW_XCORR_NWIN_MAX];

/* 构造 x 与延迟 delay(可含小数)的 y, 附加独立噪声 */
static void make_delayed_pair(float delay, float noise_amp)
{
    const uint32_t off = 1500u;   /* 保证 y 的索引不越界 */
    uint32_t i;
    uint32_t d_int = (uint32_t)delay;
    float d_frac = delay - (float)d_int;

    gen_bandlimited(s_src, SRC_LEN);
    for (i = 0u; i < FLW_XCORR_NWIN_MAX; i++) {
        float a = s_src[off + i - d_int];
        float b = s_src[off + i - d_int - 1u];
        s_x[i] = s_src[off + i] + noise_amp * frand();
        s_y[i] = (1.0f - d_frac) * a + d_frac * b + noise_amp * frand();
    }
}

static void test_integer_delay(void)
{
    float lag, rho;
    printf("1. 整数延迟 D=137, 轻噪声:\n");
    make_delayed_pair(137.0f, 0.02f);
    xcorr_gcc_phat(s_x, s_y, FLW_XCORR_NWIN_MAX, 70u, 600u, &lag, &rho);
    printf("     lag=%.3f (期望137), rho=%.3f\n", lag, rho);
    CHECK(fabsf(lag - 137.0f) < 0.15f, "延迟误差 < 0.15 样本");
    CHECK(rho > FLW_RHO_MIN, "置信度高于门限");
}

static void test_fractional_delay(void)
{
    float lag, rho;
    printf("2. 小数延迟 D=137.4 (亚采样插值):\n");
    make_delayed_pair(137.4f, 0.02f);
    xcorr_gcc_phat(s_x, s_y, FLW_XCORR_NWIN_MAX, 70u, 600u, &lag, &rho);
    printf("     lag=%.3f (期望137.4), rho=%.3f\n", lag, rho);
    CHECK(fabsf(lag - 137.4f) < 0.25f, "亚采样延迟误差 < 0.25 样本");
}

static void test_uncorrelated(void)
{
    float lag, rho;
    uint32_t i;
    printf("3. 无关信号(空管/上层无奶场景):\n");
    gen_bandlimited(s_src, SRC_LEN);
    for (i = 0u; i < FLW_XCORR_NWIN_MAX; i++) {
        s_x[i] = s_src[i];
    }
    gen_bandlimited(s_src, SRC_LEN);   /* 重新生成 -> 与 x 无关 */
    for (i = 0u; i < FLW_XCORR_NWIN_MAX; i++) {
        s_y[i] = s_src[i];
    }
    xcorr_gcc_phat(s_x, s_y, FLW_XCORR_NWIN_MAX, 70u, 600u, &lag, &rho);
    printf("     rho=%.3f (应低于门限 %.2f)\n", rho, (double)FLW_RHO_MIN);
    CHECK(rho < FLW_RHO_MIN, "无关信号置信度低于门限(可正确拒绝)");
}

static void test_decimator(void)
{
    decim_t d;
    float y = 0.0f;
    uint32_t i, outs = 0u;
    printf("4. %u:1 抽取器:\n", FLW_DECIM_FACTOR);
    decim_init(&d);
    for (i = 0u; i < 1000u; i++) {
        if (decim_push(&d, 1.0f, &y)) {
            outs++;
        }
    }
    printf("     1000 入 -> %u 出, 稳态输出=%.4f (期望1.0)\n", outs, y);
    CHECK(outs == 1000u / FLW_DECIM_FACTOR, "输出速率 = 输入/抽取比");
    CHECK(fabsf(y - 1.0f) < 1.0e-4f, "直流增益 = 1");
}

/* ---- 4 通道重构: 验证槽/字/半字索引与亮灭差分、串扰监测 ---- */
static float   s_fmem[FLW_CH_NUM][FLW_RING_FAST_SIZE];
static float   s_smem[FLW_CH_NUM][FLW_RING_SLOW_SIZE];
static ringf_t s_rbf[FLW_CH_NUM], s_rbs[FLW_CH_NUM];

static void build_frame(uint32_t *w)
{
    const uint32_t amb = 100u;
    uint32_t t;
    for (t = 0u; t < FLW_SLOTS_PER_FRAME * FLW_ADC_TRIGS_PER_SLOT; t++) {
        uint32_t slot = t / FLW_ADC_TRIGS_PER_SLOT;
        uint32_t pd[FLW_CH_NUM];
        uint32_t c;
        for (c = 0u; c < FLW_CH_NUM; c++) {
            pd[c] = (slot == 2u * c) ? (1000u + 100u * c) : amb;
        }
        pd[FLW_CH_A2] += (slot == 0u) ? 50u : 0u;   /* 注入同层串扰 */
        w[t * 2u + 0u] = pd[FLW_CH_A1] | (pd[FLW_CH_B1] << 16);
        w[t * 2u + 1u] = pd[FLW_CH_A2] | (pd[FLW_CH_B2] << 16);
    }
}

static void test_recon(void)
{
    static uint32_t frame[FLW_ADC_WORDS_PER_FRAME];
    ringf_t *pf[FLW_CH_NUM], *ps[FLW_CH_NUM];
    recon_t rc;
    uint32_t c, n;
    bool ok = true;

    printf("5. 4通道重构(槽/字索引 + 亮灭差分 + 串扰):\n");
    for (c = 0u; c < FLW_CH_NUM; c++) {
        ringf_init(&s_rbf[c], s_fmem[c], FLW_RING_FAST_SIZE);
        ringf_init(&s_rbs[c], s_smem[c], FLW_RING_SLOW_SIZE);
        pf[c] = &s_rbf[c];
        ps[c] = &s_rbs[c];
    }
    recon_init(&rc, pf, ps);
    build_frame(frame);
    for (n = 0u; n < 200u; n++) {
        recon_process_block(&rc, frame, 1u);
    }
    /* 期望差分: ch -> (1000+100c) - 100 = 900+100c; 首样本经HPF≈原值,
     * 恒定输入下HPF渐衰减, 校验首样本即可验证索引正确性 */
    for (c = 0u; c < FLW_CH_NUM; c++) {
        float exp_s = 900.0f + 100.0f * (float)c;
        float got = s_fmem[c][0];   /* 环形缓冲第一个写入值 */
        if (fabsf(got - exp_s) > 0.01f * exp_s) {
            printf("     ch%u 首样本=%.1f 期望=%.1f\n", c, got, exp_s);
            ok = false;
        }
    }
    CHECK(ok, "4 通道亮灭差分数值正确(索引无串位)");
    printf("     串扰EMA=%.1f (注入50, 200帧后期望~43)\n",
           recon_get_xtalk(&rc));
    CHECK((recon_get_xtalk(&rc) > 30.0f) && (recon_get_xtalk(&rc) <= 50.0f),
          "同层串扰监测量收敛到注入值附近");
}

static void test_velocity_pipeline(void)
{
    velocity_t vm;
    /* 高速档: fs=10kHz, nwin=2048, lag范围[34,300] */
    const uint32_t D = 200u;   /* tau = 200/10k + 50us = 20.05ms */
    const float tau_exp = (float)D / FLW_BAND_HIGH_FS + FLW_PAIR_SKEW_S;
    const float v_exp = FLW_SENSOR_SPACING_M / tau_exp;  /* ~0.4988 m/s */
    uint32_t i, c;
    bool ok;

    printf("6. 测速全链路(环形缓冲->GCC-PHAT->tau补偿->v):\n");
    for (c = 0u; c < FLW_CH_NUM; c++) {
        ringf_init(&s_rbf[c], s_fmem[c], FLW_RING_FAST_SIZE);
        ringf_init(&s_rbs[c], s_smem[c], FLW_RING_SLOW_SIZE);
    }
    velocity_init(&vm, &s_rbf[FLW_CH_A1], &s_rbf[FLW_CH_A2],
                       &s_rbs[FLW_CH_A1], &s_rbs[FLW_CH_A2]);

    make_delayed_pair((float)D, 0.02f);
    for (i = 0u; i < FLW_XCORR_NWIN_MAX; i++) {
        ringf_push(&s_rbf[FLW_CH_A1], s_x[i]);
        ringf_push(&s_rbf[FLW_CH_A2], s_y[i]);
    }
    ok = velocity_step(&vm);
    printf("     v=%.4f m/s (期望%.4f), band=%d, valid=%d\n",
           velocity_get_mps(&vm), v_exp,
           (int)velocity_get_band(&vm), (int)velocity_is_valid(&vm));
    CHECK(ok, "velocity_step 产生有效输出");
    CHECK(fabsf(velocity_get_mps(&vm) - v_exp) / v_exp < 0.02f,
          "速度误差 < 2%");
    CHECK(velocity_get_band(&vm) == FLW_BAND_HIGH, "档位保持高速档");
}

static void test_fusion(void)
{
    velocity_t vt, vb;
    float v = 0.0f;
    printf("7. 双层融合(分层流场景):\n");

    memset(&vt, 0, sizeof(vt));
    memset(&vb, 0, sizeof(vb));

    /* 场景A: 两层均有效, 按 rho 加权 */
    vt.valid = true;  vt.v_ema = 1.0f; vt.rho_last = 0.8f;
    vb.valid = true;  vb.v_ema = 0.9f; vb.rho_last = 0.4f;
    fusion_velocity(&vt, &vb, &v);
    printf("     双层有效: v=%.4f (期望%.4f)\n", v,
           (0.8f * 1.0f + 0.4f * 0.9f) / 1.2f);
    CHECK(fabsf(v - (0.8f * 1.0f + 0.4f * 0.9f) / 1.2f) < 1.0e-5f,
          "按置信度加权正确");

    /* 场景B: 低流量, 上层无奶失效 -> 由下层独立支撑 */
    vt.valid = false;
    fusion_velocity(&vt, &vb, &v);
    CHECK(fabsf(v - 0.9f) < 1.0e-5f, "上层失效时输出下层速度");

    /* 场景C: 空管, 两层均失效 */
    vb.valid = false;
    CHECK(!fusion_velocity(&vt, &vb, &v), "两层均失效时返回无效");
}

int main(void)
{
    printf("=== 红外互相关流量计 核心算法单元测试(4通道双层) ===\n");
    test_integer_delay();
    test_fractional_delay();
    test_uncorrelated();
    test_decimator();
    test_recon();
    test_velocity_pipeline();
    test_fusion();
    printf("=== %s (失败 %d 项) ===\n", g_fail ? "FAILED" : "ALL PASS",
           g_fail);
    return g_fail ? 1 : 0;
}
