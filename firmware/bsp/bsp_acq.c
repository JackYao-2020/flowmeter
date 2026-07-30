/**
 * @file    bsp_acq.c
 * @brief   采样部分(硬件层)实现 - 见 bsp_acq.h
 * @note    GPIO 假定由 CubeMX 完成:
 *          PA0 = ADC1_IN0 (PD_A1), PA2 = ADC1_IN2 (PD_A2),
 *          PA1 = ADC2_IN1 (PD_B1), PA3 = ADC2_IN3 (PD_B2)。
 *          采样时间 3 周期(前级运放低阻输出): 双通道序列
 *          2 x (3+12)/21MHz = 1.43us < 触发周期 1.786us。
 */
#include "flw_config.h"
#include "bsp_acq.h"

#if defined(FLW_TARGET_STM32F4)

#include "stm32f4xx_hal.h"

#define ACQ_HALF_WORDS  (FLW_BLOCK_FRAMES * FLW_ADC_WORDS_PER_FRAME)

static TIM_HandleTypeDef s_htim2;
static ADC_HandleTypeDef s_hadc1;
static ADC_HandleTypeDef s_hadc2;
static DMA_HandleTypeDef s_hdma_adc;

static acq_block_cb_t    s_cb;

/* DMA 乒乓缓冲: 2 个半区, 每半区 32 帧 x 112 字 = 14336B x2 */
static uint32_t s_acq_buf[2u * ACQ_HALF_WORDS];

static int tim2_init(void)
{
    TIM_MasterConfigTypeDef mc = {0};
    TIM_SlaveConfigTypeDef  sc = {0};

    __HAL_RCC_TIM2_CLK_ENABLE();

    s_htim2.Instance           = TIM2;
    s_htim2.Init.Prescaler     = 0;
    s_htim2.Init.CounterMode   = TIM_COUNTERMODE_UP;
    s_htim2.Init.Period        = FLW_TIM2_ARR;        /* 560kHz ADC 触发 */
    s_htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    if (HAL_TIM_Base_Init(&s_htim2) != HAL_OK) {
        return -1;
    }

    /* 从模式: 每帧被 TIM1 TRGO(ITR0) 复位 -> 与 LED 时序相位锁定,
     * 保证"槽内第 n 次触发"的时刻在所有帧中严格一致
     * (帧 8400 ticks = 56 触发 x 150 ticks, 整除无残差) */
    sc.SlaveMode    = TIM_SLAVEMODE_RESET;
    sc.InputTrigger = TIM_TS_ITR0;
    if (HAL_TIM_SlaveConfigSynchro(&s_htim2, &sc) != HAL_OK) {
        return -1;
    }

    /* 更新事件 -> TRGO -> ADC 外部触发 */
    mc.MasterOutputTrigger = TIM_TRGO_UPDATE;
    mc.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&s_htim2, &mc) != HAL_OK) {
        return -1;
    }
    return 0;
}

static int adc_init(void)
{
    ADC_ChannelConfTypeDef ch = {0};
    ADC_MultiModeTypeDef   mm = {0};

    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_ADC2_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();

    /* --- ADC1: 主, 上层接收 PD_A1 -> PD_A2 --- */
    s_hadc1.Instance                   = ADC1;
    s_hadc1.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4; /* 21MHz */
    s_hadc1.Init.Resolution            = ADC_RESOLUTION_12B;
    s_hadc1.Init.ScanConvMode          = ENABLE;
    s_hadc1.Init.ContinuousConvMode    = DISABLE;
    s_hadc1.Init.ExternalTrigConv      = ADC_EXTERNALTRIGCONV_T2_TRGO;
    s_hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_RISING;
    s_hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    s_hadc1.Init.NbrOfConversion       = 2;
    s_hadc1.Init.DMAContinuousRequests = ENABLE;
    if (HAL_ADC_Init(&s_hadc1) != HAL_OK) {
        return -1;
    }
    ch.SamplingTime = ADC_SAMPLETIME_3CYCLES;
    ch.Channel      = ADC_CHANNEL_0;                  /* PA0 = PD_A1 */
    ch.Rank         = 1;
    if (HAL_ADC_ConfigChannel(&s_hadc1, &ch) != HAL_OK) {
        return -1;
    }
    ch.Channel = ADC_CHANNEL_2;                       /* PA2 = PD_A2 */
    ch.Rank    = 2;
    if (HAL_ADC_ConfigChannel(&s_hadc1, &ch) != HAL_OK) {
        return -1;
    }

    /* --- ADC2: 从, 下层接收 PD_B1 -> PD_B2 --- */
    s_hadc2.Instance              = ADC2;
    s_hadc2.Init                  = s_hadc1.Init;
    s_hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;   /* 从机随主机 */
    if (HAL_ADC_Init(&s_hadc2) != HAL_OK) {
        return -1;
    }
    ch.Channel = ADC_CHANNEL_1;                       /* PA1 = PD_B1 */
    ch.Rank    = 1;
    if (HAL_ADC_ConfigChannel(&s_hadc2, &ch) != HAL_OK) {
        return -1;
    }
    ch.Channel = ADC_CHANNEL_3;                       /* PA3 = PD_B2 */
    ch.Rank    = 2;
    if (HAL_ADC_ConfigChannel(&s_hadc2, &ch) != HAL_OK) {
        return -1;
    }

    /* --- 双重规则同步 + DMA 模式2: 每对转换产出 1 个 32bit 字
     *     (低16=ADC1, 高16=ADC2), 每触发共 2 字 --- */
    mm.Mode             = ADC_DUALMODE_REGSIMULT;
    mm.DMAAccessMode    = ADC_DMAACCESSMODE_2;
    mm.TwoSamplingDelay = ADC_TWOSAMPLINGDELAY_5CYCLES;
    if (HAL_ADCEx_MultiModeConfigChannel(&s_hadc1, &mm) != HAL_OK) {
        return -1;
    }

    /* --- DMA2 Stream0 Channel0: 循环模式, 字宽 32bit --- */
    s_hdma_adc.Instance                 = DMA2_Stream0;
    s_hdma_adc.Init.Channel             = DMA_CHANNEL_0;
    s_hdma_adc.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    s_hdma_adc.Init.PeriphInc           = DMA_PINC_DISABLE;
    s_hdma_adc.Init.MemInc              = DMA_MINC_ENABLE;
    s_hdma_adc.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    s_hdma_adc.Init.MemDataAlignment    = DMA_MDATAALIGN_WORD;
    s_hdma_adc.Init.Mode                = DMA_CIRCULAR;
    s_hdma_adc.Init.Priority            = DMA_PRIORITY_HIGH;
    s_hdma_adc.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&s_hdma_adc) != HAL_OK) {
        return -1;
    }
    __HAL_LINKDMA(&s_hadc1, DMA_Handle, s_hdma_adc);

    HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
    return 0;
}

int acq_init(acq_block_cb_t cb)
{
    if (cb == 0) {
        return -1;
    }
    s_cb = cb;
    if (tim2_init() != 0) { return -2; }
    if (adc_init()  != 0) { return -3; }
    return 0;
}

void acq_start(void)
{
    HAL_ADC_Start(&s_hadc2);   /* 从机先就绪 */
    HAL_ADCEx_MultiModeStart_DMA(&s_hadc1, s_acq_buf,
                                 2u * ACQ_HALF_WORDS);
    HAL_TIM_Base_Start(&s_htim2);
}

void acq_stop(void)
{
    HAL_TIM_Base_Stop(&s_htim2);
    HAL_ADCEx_MultiModeStop_DMA(&s_hadc1);
    HAL_ADC_Stop(&s_hadc2);
}

void DMA2_Stream0_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&s_hdma_adc);
}

/* DMA 半传输: 前半区就绪 */
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc == &s_hadc1) {
        s_cb(&s_acq_buf[0], FLW_BLOCK_FRAMES);
    }
}

/* DMA 全传输: 后半区就绪 */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc == &s_hadc1) {
        s_cb(&s_acq_buf[ACQ_HALF_WORDS], FLW_BLOCK_FRAMES);
    }
}

#endif /* FLW_TARGET_STM32F4 */
