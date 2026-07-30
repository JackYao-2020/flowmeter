/**
 * @file    recon.c
 * @brief   4 通道槽数据重构实现
 */
#include "recon.h"

#define XTALK_EMA_K   (0.01f)

/* 通道 ch 在打包字中的位置: 字序 = ch>>1 (A1/B1在word0, A2/B2在word1),
 * 半字 = ch&1 (0=低16位ADC1, 1=高16位ADC2) */
static float slot_avg(const uint32_t *frame_words, uint32_t ch, uint32_t slot)
{
    uint32_t acc = 0u;
    uint32_t i;
    for (i = 0u; i < FLW_AVG_COUNT; i++) {
        uint32_t trig = slot * FLW_ADC_TRIGS_PER_SLOT + FLW_AVG_START_IDX + i;
        uint32_t w = frame_words[trig * FLW_ADC_WORDS_PER_TRIG + (ch >> 1)];
        acc += (ch & 1u) ? ((w >> 16) & 0xFFFFu) : (w & 0xFFFFu);
    }
    return (float)acc / (float)FLW_AVG_COUNT;
}

void recon_init(recon_t *rc, ringf_t *rb_fast[FLW_CH_NUM],
                ringf_t *rb_slow[FLW_CH_NUM])
{
    uint32_t c;
    for (c = 0u; c < FLW_CH_NUM; c++) {
        hpf1_init(&rc->ch[c].hpf, FLW_HPF_FC_HZ, (float)FLW_FRAME_HZ);
        lpf1_init(&rc->ch[c].dc, FLW_DC_LPF_FC_HZ, (float)FLW_FRAME_HZ);
        decim_init(&rc->ch[c].dec);
        rc->ch[c].rb_fast = rb_fast[c];
        rc->ch[c].rb_slow = rb_slow[c];
    }
    rc->xtalk_ema = 0.0f;
}

void recon_process_block(recon_t *rc, const uint32_t *packed,
                         uint32_t nframes)
{
    uint32_t n, c;

    for (n = 0u; n < nframes; n++) {
        const uint32_t *fr = &packed[n * FLW_ADC_WORDS_PER_FRAME];
        float xt;

        for (c = 0u; c < FLW_CH_NUM; c++) {
            recon_ch_t *pc = &rc->ch[c];
            float s, ac, dec_out;

            /* 亮-灭差分: 一次减法扣除环境光/暗电流/失调 */
            s = slot_avg(fr, c, 2u * c) - slot_avg(fr, c, 2u * c + 1u);

            /* 直流路 */
            (void)lpf1_step(&pc->dc, s);

            /* 交流路: 高通 -> 高速缓冲 + 抽取 -> 低速缓冲 */
            ac = hpf1_step(&pc->hpf, s);
            ringf_push(pc->rb_fast, ac);
            if (decim_push(&pc->dec, ac, &dec_out)) {
                ringf_push(pc->rb_slow, dec_out);
            }
        }

        /* 同层串扰: 槽0(LED_A1亮)时 A2 接收管的响应, 扣其环境光 */
        xt = slot_avg(fr, FLW_CH_A2, 0u) - slot_avg(fr, FLW_CH_A2, 1u);
        rc->xtalk_ema += XTALK_EMA_K * (xt - rc->xtalk_ema);
    }
}

float recon_get_dc(const recon_t *rc, uint32_t ch)
{
    return rc->ch[ch].dc.y;
}

float recon_get_xtalk(const recon_t *rc)
{
    return rc->xtalk_ema;
}
