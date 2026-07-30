/**
 * @file    fft.h
 * @brief   便携复数 FFT(基2迭代) - 纯 C, 平台无关
 * @note    嵌入式目标上建议替换为 CMSIS-DSP arm_cfft_f32(接口一致性由
 *          xcorr.c 内部封装保证, 本文件保证 PC 端可编译可测试)。
 */
#ifndef FLW_FFT_H
#define FLW_FFT_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float re;
    float im;
} cplx_t;

/**
 * @brief  就地复数 FFT / IFFT
 * @param  a       数据(长度 n, 就地覆盖)
 * @param  n       点数, 必须为 2 的幂
 * @param  inverse true = IFFT(含 1/n 归一化)
 */
void fft_cplx(cplx_t *a, uint32_t n, bool inverse);

#endif /* FLW_FFT_H */
