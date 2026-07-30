/**
 * @file    flw_config.h
 * @brief   红外互相关流量计 - 全局配置(所有模块唯一的参数来源)
 * @note    参数依据见 docs/01~03 设计文档。修改任何时序参数前先核对 FLW-DES-003 第1/3章。
 */
#ifndef FLW_CONFIG_H
#define FLW_CONFIG_H

#include <stdint.h>

/* ============================ 物理与几何参数 ============================ */
#define FLW_SENSOR_SPACING_M     (0.010f)      /* 同层上下游光闸间距 L = 10 mm  */
#define FLW_PIPE_AREA_M2         (96.0e-6f)    /* 管道截面积 12x8 mm            */

/* ============================ 传感器布置与通道命名 ======================= */
/* 4 对红外(发射+接收对射) + 1 路空测(见 FLW-DES-003 第0章):
 *   上层: 光闸A1(上游) --10mm-- 光闸A2(下游)   -> 相关通道 TOP, 得 v_top
 *   下层: 光闸B1(上游) --10mm-- 光闸B2(下游)   -> 相关通道 BOT, 得 v_bot
 * 通道索引按 TDM 点亮顺序排列:                                             */
#define FLW_CH_A1                (0u)          /* 上层上游 */
#define FLW_CH_B1                (1u)          /* 下层上游 */
#define FLW_CH_A2                (2u)          /* 上层下游 */
#define FLW_CH_B2                (3u)          /* 下层下游 */
#define FLW_CH_NUM               (4u)

/* ============================ TDM 帧时序 ================================ */
/* 帧 100us = 8 槽 x 12.5us, 每通道有效采样率 10kHz:
 *   槽0: LED_A1亮  槽1: 全灭(A1环境光)
 *   槽2: LED_B1亮  槽3: 全灭(B1环境光)
 *   槽4: LED_A2亮  槽5: 全灭(A2环境光)
 *   槽6: LED_B2亮  槽7: 全灭(B2环境光)
 * 通道 ch 的亮槽 = 2*ch, 灭槽 = 2*ch+1。
 * 同层对内偏移: A2-A1 = B2-B1 = 4 槽 = 50us(算法中确定性补偿)。            */
#define FLW_FRAME_HZ             (10000u)      /* 帧率 = 每通道有效采样率       */
#define FLW_SLOTS_PER_FRAME      (8u)
#define FLW_LED_PULSE_US         (11.5f)       /* LED 脉宽(含建立5us+平顶采样窗) */
#define FLW_PAIR_SKEW_S          (50.0e-6f)    /* 同层上下游等效采样时刻固定差   */

/* ============================ ADC 采样参数 ============================== */
/* ADC 由 TIM2(与 TIM1 相位锁定)以 560kHz 触发。每次触发, ADC1 顺序转换
 * A1/A2, ADC2 同步顺序转换 B1/B2(双重同步, 3周期采样, 序列耗时1.43us <
 * 触发周期1.786us), DMA 每触发搬 2 个 32bit 打包字:
 *   word0 = A1 | (B1<<16),  word1 = A2 | (B2<<16)
 * 每槽 7 次触发, 槽内样本时刻 n*1.786us (n=0..6), 取建立后的 n=3..6 平均。 */
#define FLW_ADC_TRIG_HZ          (560000u)
#define FLW_ADC_TRIGS_PER_SLOT   (7u)
#define FLW_ADC_WORDS_PER_TRIG   (2u)
#define FLW_ADC_WORDS_PER_FRAME  (FLW_SLOTS_PER_FRAME * FLW_ADC_TRIGS_PER_SLOT \
                                  * FLW_ADC_WORDS_PER_TRIG)          /* 112 */
#define FLW_AVG_START_IDX        (3u)          /* 槽内平均起始触发序号           */
#define FLW_AVG_COUNT            (4u)          /* 槽内平均点数                  */

/* DMA 乒乓块: 32 帧 = 3.2ms 处理一批(每半区 32x112x4B = 14.3KB) */
#define FLW_BLOCK_FRAMES         (32u)

/* ============================ STM32 定时器派生值 ========================= */
/* TIM1 @168MHz: 帧定时器+LED_A1; TIM8 @168MHz: LED_B1 一次脉冲;
 * TIM3/TIM4 @84MHz: LED_A2 / LED_B2 一次脉冲; TIM2 @84MHz: ADC 触发     */
#define FLW_TIM1_ARR             (168000000u / FLW_FRAME_HZ - 1u)     /* 16799 */
#define FLW_TIM1_LED_A1_CCR      ((uint32_t)(FLW_LED_PULSE_US * 168.0f)) /* 1932 */
#define FLW_TIM8_B1_DELAY_CCR    (2100u)       /* 12.5us @168MHz               */
#define FLW_TIM8_ARR             (FLW_TIM8_B1_DELAY_CCR + FLW_TIM1_LED_A1_CCR)
#define FLW_TIM3_A2_DELAY_CCR    (2100u)       /* 25.0us @84MHz                */
#define FLW_TIM3_ARR             (FLW_TIM3_A2_DELAY_CCR + 966u)  /* +11.5us    */
#define FLW_TIM4_B2_DELAY_CCR    (3150u)       /* 37.5us @84MHz                */
#define FLW_TIM4_ARR             (FLW_TIM4_B2_DELAY_CCR + 966u)
#define FLW_TIM2_ARR             (84000000u / FLW_ADC_TRIG_HZ - 1u)   /* 149   */

/* ============================ LED 恒流驱动 ============================== */
#define FLW_LED_RSENSE_OHM       (1.0f)        /* 恒流采样电阻                  */
#define FLW_LED_I_DEFAULT_MA     (300.0f)      /* 默认峰值电流                  */
#define FLW_LED_I_MAX_MA         (500.0f)      /* 电流上限(器件应力保护)         */
#define FLW_DAC_VREF_V           (3.3f)
#define FLW_DAC_FULL_SCALE       (4095u)

/* ============================ 数字预处理 ================================ */
#define FLW_HPF_FC_HZ            (1.5f)        /* 交流路高通(去漂移)            */
#define FLW_DC_LPF_FC_HZ         (10.0f)       /* 直流路低通(含奶率 alpha)      */
#define FLW_DECIM_FACTOR         (5u)          /* 低速档抽取 10k -> 2k          */

/* 环形缓冲深度(2的幂): 高速 4096@10kHz=409ms, 低速 8192@2kHz=4.1s */
#define FLW_RING_FAST_SIZE       (4096u)
#define FLW_RING_SLOW_SIZE       (8192u)

/* ============================ 互相关 / 测速 ============================= */
#define FLW_XCORR_NWIN_MAX       (4096u)       /* 相关窗口点数上限              */
#define FLW_XCORR_FFT_N          (2u * FLW_XCORR_NWIN_MAX) /* 零填充防循环绕卷  */
#define FLW_RHO_MIN              (0.35f)       /* 归一化互相关置信度门限         */
#define FLW_RHO_BAD_LIMIT        (10u)         /* 连续无效次数 -> 该层测速失效   */
#define FLW_V_EMA_ALPHA          (0.30f)       /* 速度输出 EMA 系数             */
#define FLW_V_SLEW_RATIO         (0.50f)       /* 相邻更新允许的最大相对变化      */

/* 双档配置: 高速档 10kHz / 低速档 2kHz(抽取后)
 * 滞后搜索范围 m = (tau - skew) * fs                                      */
#define FLW_BAND_HIGH_FS         (10000.0f)
#define FLW_BAND_HIGH_NWIN       (2048u)       /* 窗口 204.8ms                 */
#define FLW_BAND_HIGH_LAG_MIN    (34u)         /* tau ~ 3.45ms (约15 L/min)    */
#define FLW_BAND_HIGH_LAG_MAX    (300u)        /* tau ~ 30ms                   */
#define FLW_BAND_LOW_FS          (2000.0f)
#define FLW_BAND_LOW_NWIN        (4096u)       /* 窗口 2.048s                  */
#define FLW_BAND_LOW_LAG_MIN     (60u)         /* tau ~ 30ms                   */
#define FLW_BAND_LOW_LAG_MAX     (1200u)       /* tau ~ 600ms (约0.1 L/min)    */

/* 档位切换滞回: 高->低 tau>30ms, 低->高 tau<20ms, 均需连续3次 */
#define FLW_BAND_TAU_HI2LO_S     (0.030f)
#define FLW_BAND_TAU_LO2HI_S     (0.020f)
#define FLW_BAND_SWITCH_CNT      (3u)

#endif /* FLW_CONFIG_H */
