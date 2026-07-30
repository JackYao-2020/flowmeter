/**
 * @file    recon.h
 * @brief   采样部分(算法层) - 4 通道槽数据重构: 亮/灭差分 + 交直流分路 + 抽取
 *
 * 输入: bsp_acq 的 32bit 打包数据, 每次 ADC 触发 2 个字:
 *         word0 = A1 | (B1<<16),  word1 = A2 | (B2<<16)
 * 输出: 每通道 -> 高速环形缓冲(10kHz 交流路) + 低速环形缓冲(2kHz)
 *       + 直流基线(含奶率 α 用) + 串扰监测量
 *
 * 帧内槽定义(FLW-DES-003 第0/4章): 通道 ch 亮槽 = 2*ch, 灭槽 = 2*ch+1
 *   槽0: LED_A1亮  槽2: LED_B1亮  槽4: LED_A2亮  槽6: LED_B2亮
 *   奇数槽全灭 = 对应通道的环境光参考
 */
#ifndef FLW_RECON_H
#define FLW_RECON_H

#include <stdint.h>
#include "flw_config.h"
#include "filters.h"
#include "ringbuf.h"

/* 单通道处理链 */
typedef struct {
    hpf1_t   hpf;           /* 交流路: 去漂移 -> 互相关 */
    lpf1_t   dc;            /* 直流路: 含奶率 α 基线    */
    decim_t  dec;           /* 5:1 抽取 -> 低速档       */
    ringf_t *rb_fast;
    ringf_t *rb_slow;
} recon_ch_t;

typedef struct {
    recon_ch_t ch[FLW_CH_NUM];   /* 索引用 FLW_CH_A1/B1/A2/B2 */
    float      xtalk_ema;        /* LED_A1亮时 A2 接收管的响应(同层串扰) */
} recon_t;

/**
 * @brief 初始化: rb_fast/rb_slow 数组按通道索引 FLW_CH_xx 排列
 */
void recon_init(recon_t *rc, ringf_t *rb_fast[FLW_CH_NUM],
                ringf_t *rb_slow[FLW_CH_NUM]);

/**
 * @brief 处理一个 DMA 乒乓块(任务级调用, 勿放中断)
 * @param packed  bsp_acq 回调给出的打包数据
 * @param nframes 帧数
 */
void recon_process_block(recon_t *rc, const uint32_t *packed,
                         uint32_t nframes);

/** @brief 通道直流基线(ADC码值), 供含奶率 α 与 AGC 使用 */
float recon_get_dc(const recon_t *rc, uint32_t ch);

/** @brief 同层串扰水平(ADC码值), 自诊断阈值建议 < 满量程 0.5% */
float recon_get_xtalk(const recon_t *rc);

#endif /* FLW_RECON_H */
