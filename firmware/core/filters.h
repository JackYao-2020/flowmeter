/**
 * @file    filters.h
 * @brief   采样部分(算法层) - 一阶 IIR 高/低通与 N:1 抽取器, 纯 C
 *
 * 抽取器结构: 两级级联滑动平均 MA(FLW_DECIM_FACTOR) + 降采样(sinc^2 抗混叠)。
 * 当前配置 FLW_DECIM_FACTOR=5 (10kHz -> 2kHz)。精确减最旧样本实现, 无累积漂移。
 */
#ifndef FLW_FILTERS_H
#define FLW_FILTERS_H

#include <stdint.h>
#include <stdbool.h>
#include "flw_config.h"

/* ---- 一阶高通: y[n] = a * (y[n-1] + x[n] - x[n-1]) ---- */
typedef struct {
    float a;
    float x1;
    float y1;
} hpf1_t;

void  hpf1_init(hpf1_t *f, float fc_hz, float fs_hz);
float hpf1_step(hpf1_t *f, float x);

/* ---- 一阶低通: y[n] += k * (x[n] - y[n]) ---- */
typedef struct {
    float k;
    float y;
} lpf1_t;

void  lpf1_init(lpf1_t *f, float fc_hz, float fs_hz);
float lpf1_step(lpf1_t *f, float x);

/* ---- N:1 抽取器 (N = FLW_DECIM_FACTOR) ---- */
typedef struct {
    float   ma1[FLW_DECIM_FACTOR];
    float   ma2[FLW_DECIM_FACTOR];
    float   sum1;
    float   sum2;
    uint8_t i1;
    uint8_t i2;
    uint8_t phase;
} decim_t;

void decim_init(decim_t *d);

/**
 * @brief  推入一个高速率样本
 * @param  y 输出缓冲(仅当返回 true 时有效)
 * @return true = 本次产生一个低速率输出样本
 */
bool decim_push(decim_t *d, float x, float *y);

#endif /* FLW_FILTERS_H */
