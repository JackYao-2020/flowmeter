/**
 * @file    main_example.c
 * @brief   模块装配示例(裸机超级循环版; RTOS 移植时把三段循环体拆为任务)
 *
 * 4 通道双层架构: 上层 A1->A2 与下层 B1->B2 各一个测速状态机, 融合输出。
 * 编译目标: 定义 FLW_TARGET_STM32F4 并链接 CubeMX 生成的时钟/GPIO 初始化。
 * 任务优先级设计见 FLW-DES-003 8.1 节。
 */
#include "flw_config.h"

#if defined(FLW_TARGET_STM32F4)

#include "stm32f4xx_hal.h"
#include "bsp_led_drv.h"
#include "bsp_acq.h"
#include "ringbuf.h"
#include "recon.h"
#include "velocity.h"
#include "fusion.h"

/* ---- 环形缓冲存储(静态分配, 通道序 = FLW_CH_A1/B1/A2/B2) ---- */
static float   s_fast_mem[FLW_CH_NUM][FLW_RING_FAST_SIZE];
static float   s_slow_mem[FLW_CH_NUM][FLW_RING_SLOW_SIZE];
static ringf_t s_rb_fast[FLW_CH_NUM];
static ringf_t s_rb_slow[FLW_CH_NUM];

static recon_t    s_recon;
static velocity_t s_vel_top;    /* 上层: A1 -> A2 */
static velocity_t s_vel_bot;    /* 下层: B1 -> B2 */

/* ---- 采集块指针队列(ISR -> 任务, 4 深度足够: 块周期3.2ms) ---- */
#define BLKQ_DEPTH 4u
static const uint32_t *volatile s_blkq[BLKQ_DEPTH];
static volatile uint8_t s_blkq_w, s_blkq_r;

/* DMA 中断上下文: 只交接指针(FLW-DES-003 8.2节) */
static void on_acq_block(const uint32_t *packed, uint32_t nframes)
{
    (void)nframes;
    s_blkq[s_blkq_w % BLKQ_DEPTH] = packed;
    s_blkq_w++;
}

int main(void)
{
    ringf_t *rb_fast_p[FLW_CH_NUM];
    ringf_t *rb_slow_p[FLW_CH_NUM];
    uint32_t t_xcorr = 0u;
    uint32_t c;

    HAL_Init();
    /* SystemClock_Config() 与 GPIO 初始化由 CubeMX 生成代码提供 */

    for (c = 0u; c < FLW_CH_NUM; c++) {
        ringf_init(&s_rb_fast[c], s_fast_mem[c], FLW_RING_FAST_SIZE);
        ringf_init(&s_rb_slow[c], s_slow_mem[c], FLW_RING_SLOW_SIZE);
        rb_fast_p[c] = &s_rb_fast[c];
        rb_slow_p[c] = &s_rb_slow[c];
    }
    recon_init(&s_recon, rb_fast_p, rb_slow_p);
    velocity_init(&s_vel_top, &s_rb_fast[FLW_CH_A1], &s_rb_fast[FLW_CH_A2],
                              &s_rb_slow[FLW_CH_A1], &s_rb_slow[FLW_CH_A2]);
    velocity_init(&s_vel_bot, &s_rb_fast[FLW_CH_B1], &s_rb_fast[FLW_CH_B2],
                              &s_rb_slow[FLW_CH_B1], &s_rb_slow[FLW_CH_B2]);

    if (led_drv_init() != 0) { for (;;) {} }
    if (acq_init(on_acq_block) != 0) { for (;;) {} }

    led_drv_set_current_ma(FLW_LED_I_DEFAULT_MA);
    acq_start();          /* ADC 先武装等触发 */
    led_drv_start();      /* 主定时器起跑, 整条链开始工作 */

    for (;;) {
        /* --- 重构: 每 3.2ms 一块, 4 通道同时更新 --- */
        while (s_blkq_r != s_blkq_w) {
            const uint32_t *blk = s_blkq[s_blkq_r % BLKQ_DEPTH];
            s_blkq_r++;
            recon_process_block(&s_recon, blk, FLW_BLOCK_FRAMES);
        }

        /* --- 测速: 两层各跑一次, 再融合 --- */
        {
            uint32_t period =
                (velocity_get_band(&s_vel_bot) == FLW_BAND_HIGH) ? 100u
                                                                 : 1000u;
            if (HAL_GetTick() - t_xcorr >= period) {
                float v_fused;
                t_xcorr = HAL_GetTick();
                led_drv_agc_freeze(true);      /* 取窗+计算期间冻结AGC */
                (void)velocity_step(&s_vel_top);
                (void)velocity_step(&s_vel_bot);
                led_drv_agc_freeze(false);
                if (fusion_velocity(&s_vel_top, &s_vel_bot, &v_fused)) {
                    /* 后续: 流量模块用 v_fused 与直流路
                     * recon_get_dc(ch) 合成 Q = K*v*A*alpha */
                }
            }
        }

        /* --- 系统管理(AGC/空管/自诊断)按 1s 周期放此处, 略 --- */
    }
}

#endif /* FLW_TARGET_STM32F4 */
