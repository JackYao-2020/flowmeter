/**
 * @file    xcorr.h
 * @brief   速度计算部分 - GCC-PHAT 广义互相关 (FLW-DES-003 第6章)
 *
 * 流程: 去均值 -> 双实序列打包单次FFT -> 互谱 conj(X)*Y + PHAT白化
 *       -> IFFT -> 物理限幅峰值搜索 -> 抛物线插值 -> 时域归一化置信度
 *
 * 约定: y 为 x 的延迟版本(下游滞后)时, 相关峰出现在正滞后处,
 *       lag_out 单位为"样本数"(含亚采样小数部分)。
 */
#ifndef FLW_XCORR_H
#define FLW_XCORR_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief  GCC-PHAT 互相关延迟估计
 * @param  x        上游序列(长度 n)
 * @param  y        下游序列(长度 n)
 * @param  n        窗口点数, 必须为 2 的幂且 2n <= FLW_XCORR_FFT_N
 * @param  lag_min  峰值搜索下限(样本), 由物理流速范围决定
 * @param  lag_max  峰值搜索上限(样本)
 * @param  lag_out  [出] 延迟估计(样本, 含小数)
 * @param  rho_out  [出] 归一化互相关系数(非PHAT, 用作置信度, 0~1)
 * @return false = 参数非法
 * @note   置信度必须用未白化的互相关计算 —— PHAT 峰值恒尖锐, 不反映信噪比
 *         (FLW-DES-003 第10章第4条)。
 */
bool xcorr_gcc_phat(const float *x, const float *y, uint32_t n,
                    uint32_t lag_min, uint32_t lag_max,
                    float *lag_out, float *rho_out);

#endif /* FLW_XCORR_H */
