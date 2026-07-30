/**
 * @file    bsp_acq.h
 * @brief   采样部分(硬件层) - 双 ADC 2x2 扫描采集 + DMA 乒乓 (STM32F4)
 *
 * 硬件方案(FLW-DES-003 第3章):
 *   - TIM2 @84MHz: 由 TIM1 TRGO 复位保持相位锁定, 560kHz 更新事件触发 ADC。
 *   - ADC1+ADC2 双重规则同步扫描: 每次触发各转换 2 通道(3周期采样,
 *     序列耗时 1.43us < 触发周期 1.786us):
 *       ADC1: rank1 = PD_A1, rank2 = PD_A2 (上层两接收管)
 *       ADC2: rank1 = PD_B1, rank2 = PD_B2 (下层两接收管)
 *     DMA 每触发搬 2 个 32bit 打包字:
 *       word0 = A1 | (B1<<16),  word1 = A2 | (B2<<16)
 *   - 每槽 7 次触发 x 8 槽 = 112 字/帧; 32 帧(3.2ms)为一个乒乓半区。
 *
 * 软件全程不碰采样时刻 —— 触发链: TIM1 -> TIM2 -> ADC -> DMA, 零抖动。
 */
#ifndef BSP_ACQ_H
#define BSP_ACQ_H

#include <stdint.h>

/**
 * @brief 采集块回调(DMA 半/全传输中断上下文, 只做指针交接, 勿放计算)
 * @param packed  指向 FLW_BLOCK_FRAMES 帧打包数据,
 *                布局: 帧n触发t字w = packed[n*112 + t*2 + w]
 * @param nframes 帧数(= FLW_BLOCK_FRAMES)
 */
typedef void (*acq_block_cb_t)(const uint32_t *packed, uint32_t nframes);

/**
 * @brief  初始化 TIM2 + 双 ADC + DMA(不启动)
 * @param  cb 采集块就绪回调
 * @return 0 成功, <0 失败
 */
int acq_init(acq_block_cb_t cb);

/** @brief 启动采集(须在 led_drv_start 之前调用, ADC 等待触发) */
void acq_start(void);

/** @brief 停止采集 */
void acq_stop(void);

#endif /* BSP_ACQ_H */
