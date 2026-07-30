/**
 * @file    velocity.h
 * @brief   速度计算部分 - 双档自适应测速状态机 (FLW-DES-003 第6章)
 *
 * 职责: 按当前档位取窗 -> GCC-PHAT -> tau(补TDM偏移) -> 中值/限幅/EMA
 *       -> v = L/tau, 并维护 高速档(10kHz)/低速档(2kHz) 切换(带滞回)。
 * 每个测量层(上层A/下层B)各实例化一个本状态机, 融合见 fusion.h。
 * 周期调用: 高速档建议 100ms, 低速档 1s(由上层任务控制)。
 */
#ifndef FLW_VELOCITY_H
#define FLW_VELOCITY_H

#include <stdint.h>
#include <stdbool.h>
#include "flw_config.h"
#include "ringbuf.h"

typedef enum {
    FLW_BAND_HIGH = 0,      /* 10kHz 全速率, tau 3.5~30ms  */
    FLW_BAND_LOW  = 1       /* 2kHz 抽取,   tau 30~600ms  */
} flw_band_t;

typedef struct {
    ringf_t   *rb_fast_up;
    ringf_t   *rb_fast_dn;
    ringf_t   *rb_slow_up;
    ringf_t   *rb_slow_dn;

    flw_band_t band;
    uint8_t    band_sw_cnt;     /* 切档连续计数(滞回) */

    float      tau_hist[5];     /* 中值滤波历史 */
    uint8_t    hist_len;
    uint8_t    hist_idx;

    float      v_ema;           /* 输出速度 EMA */
    bool       ema_valid;

    uint8_t    bad_cnt;         /* 连续低置信度计数 */
    bool       valid;           /* 测速有效标志 */

    float      tau_last;        /* 最近一次有效 tau (s), 调试/流量模块用 */
    float      rho_last;        /* 最近一次置信度 */
} velocity_t;

void velocity_init(velocity_t *vm,
                   ringf_t *rb_fast_up, ringf_t *rb_fast_dn,
                   ringf_t *rb_slow_up, ringf_t *rb_slow_dn);

/**
 * @brief  执行一次测速(上层周期调用)
 * @return true = 本次产生了新的有效速度
 * @note   缓冲数据不足或置信度不达标时返回 false, v_ema 保持
 */
bool velocity_step(velocity_t *vm);

/** @brief 当前速度输出 m/s (EMA 平滑后); valid=false 时为最后有效值 */
float velocity_get_mps(const velocity_t *vm);

/** @brief 测速是否有效(连续 FLW_RHO_BAD_LIMIT 次低置信度后失效) */
bool velocity_is_valid(const velocity_t *vm);

flw_band_t velocity_get_band(const velocity_t *vm);

#endif /* FLW_VELOCITY_H */
