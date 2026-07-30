/**
 * @file    bsp_led_drv.c
 * @brief   驱动部分实现 - 见 bsp_led_drv.h
 * @note    GPIO/时钟树初始化假定由 CubeMX 生成代码完成:
 *          PA8 = TIM1_CH1 (LED_A1_EN), PC6 = TIM8_CH1 (LED_B1_EN),
 *          PB4 = TIM3_CH1 (LED_A2_EN), PB6 = TIM4_CH1 (LED_B2_EN),
 *          PA4 = DAC_OUT1 (恒流基准)。管脚可按板卡调整, 逻辑不变。
 */
#include "flw_config.h"
#include "bsp_led_drv.h"

#if defined(FLW_TARGET_STM32F4)

#include "stm32f4xx_hal.h"

static TIM_HandleTypeDef s_htim1;   /* 帧定时器 + LED_A1 */
static TIM_HandleTypeDef s_htim8;   /* LED_B1 延迟单脉冲 */
static TIM_HandleTypeDef s_htim3;   /* LED_A2 延迟单脉冲 */
static TIM_HandleTypeDef s_htim4;   /* LED_B2 延迟单脉冲 */
static DAC_HandleTypeDef s_hdac;    /* 恒流基准          */

static volatile bool  s_agc_frozen = false;
static float          s_i_ma       = FLW_LED_I_DEFAULT_MA;

/* mA -> DAC 码值: V = I * Rs, code = V / Vref * 4095 */
static uint32_t current_to_dac(float ma)
{
    float v = (ma / 1000.0f) * FLW_LED_RSENSE_OHM;
    float code = v / FLW_DAC_VREF_V * (float)FLW_DAC_FULL_SCALE;
    if (code < 0.0f) {
        code = 0.0f;
    }
    if (code > (float)FLW_DAC_FULL_SCALE) {
        code = (float)FLW_DAC_FULL_SCALE;
    }
    return (uint32_t)(code + 0.5f);
}

static int tim1_init(void)
{
    TIM_OC_InitTypeDef oc = {0};
    TIM_MasterConfigTypeDef mc = {0};

    __HAL_RCC_TIM1_CLK_ENABLE();

    s_htim1.Instance               = TIM1;
    s_htim1.Init.Prescaler         = 0;
    s_htim1.Init.CounterMode       = TIM_COUNTERMODE_UP;
    s_htim1.Init.Period            = FLW_TIM1_ARR;        /* 10kHz 帧 */
    s_htim1.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    s_htim1.Init.RepetitionCounter = 0;
    if (HAL_TIM_PWM_Init(&s_htim1) != HAL_OK) {
        return -1;
    }

    /* CH1: PWM1 -> 帧起点拉高, CCR 处拉低 => LED_A1 脉冲 0~11.5us */
    oc.OCMode     = TIM_OCMODE_PWM1;
    oc.Pulse      = FLW_TIM1_LED_A1_CCR;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    if (HAL_TIM_PWM_ConfigChannel(&s_htim1, &oc, TIM_CHANNEL_1) != HAL_OK) {
        return -1;
    }

    /* 更新事件 -> TRGO: TIM8/TIM3/TIM4(LED) 与 TIM2(ADC) 的相位基准 */
    mc.MasterOutputTrigger = TIM_TRGO_UPDATE;
    mc.MasterSlaveMode     = TIM_MASTERSLAVEMODE_ENABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&s_htim1, &mc) != HAL_OK) {
        return -1;
    }
    return 0;
}

/* 通用: 单脉冲从定时器, TIM1 TRGO(ITR0)触发, PWM2 输出 [delay, arr] 高电平 */
static int one_pulse_init(TIM_HandleTypeDef *h, TIM_TypeDef *inst,
                          uint32_t delay_ccr, uint32_t arr)
{
    TIM_OC_InitTypeDef oc = {0};
    TIM_SlaveConfigTypeDef sc = {0};

    h->Instance               = inst;
    h->Init.Prescaler         = 0;
    h->Init.CounterMode       = TIM_COUNTERMODE_UP;
    h->Init.Period            = arr;
    h->Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    h->Init.RepetitionCounter = 0;
    if (HAL_TIM_OnePulse_Init(h, TIM_OPMODE_SINGLE) != HAL_OK) {
        return -1;
    }

    oc.OCMode     = TIM_OCMODE_PWM2;      /* CNT >= CCR 时有效 */
    oc.Pulse      = delay_ccr;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    if (HAL_TIM_PWM_ConfigChannel(h, &oc, TIM_CHANNEL_1) != HAL_OK) {
        return -1;
    }

    sc.SlaveMode    = TIM_SLAVEMODE_TRIGGER;   /* 每帧被 TIM1 重触发 */
    sc.InputTrigger = TIM_TS_ITR0;             /* TIM8/3/4 的 ITR0 均为 TIM1 */
    if (HAL_TIM_SlaveConfigSynchro(h, &sc) != HAL_OK) {
        return -1;
    }
    return 0;
}

static int dac_init(void)
{
    DAC_ChannelConfTypeDef cfg = {0};

    __HAL_RCC_DAC_CLK_ENABLE();

    s_hdac.Instance = DAC;
    if (HAL_DAC_Init(&s_hdac) != HAL_OK) {
        return -1;
    }
    cfg.DAC_Trigger      = DAC_TRIGGER_NONE;
    cfg.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
    if (HAL_DAC_ConfigChannel(&s_hdac, &cfg, DAC_CHANNEL_1) != HAL_OK) {
        return -1;
    }
    return 0;
}

int led_drv_init(void)
{
    __HAL_RCC_TIM8_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();

    if (tim1_init() != 0) { return -1; }
    if (one_pulse_init(&s_htim8, TIM8,
                       FLW_TIM8_B1_DELAY_CCR, FLW_TIM8_ARR) != 0) {
        return -2;
    }
    if (one_pulse_init(&s_htim3, TIM3,
                       FLW_TIM3_A2_DELAY_CCR, FLW_TIM3_ARR) != 0) {
        return -3;
    }
    if (one_pulse_init(&s_htim4, TIM4,
                       FLW_TIM4_B2_DELAY_CCR, FLW_TIM4_ARR) != 0) {
        return -4;
    }
    if (dac_init() != 0) { return -5; }

    HAL_DAC_SetValue(&s_hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R,
                     current_to_dac(s_i_ma));
    HAL_DAC_Start(&s_hdac, DAC_CHANNEL_1);
    return 0;
}

void led_drv_start(void)
{
    /* 先武装 3 个从定时器输出(等待触发), 再启动主定时器 TIM1 */
    HAL_TIM_PWM_Start(&s_htim8, TIM_CHANNEL_1);
    __HAL_TIM_MOE_ENABLE(&s_htim8);            /* TIM8 为高级定时器 */
    HAL_TIM_PWM_Start(&s_htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&s_htim4, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&s_htim1, TIM_CHANNEL_1);
}

void led_drv_stop(void)
{
    HAL_TIM_PWM_Stop(&s_htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&s_htim8, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&s_htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&s_htim4, TIM_CHANNEL_1);
}

int led_drv_set_current_ma(float ma)
{
    if (s_agc_frozen) {
        return -1;                       /* 相关窗口内禁止调光 */
    }
    if (ma > FLW_LED_I_MAX_MA) {
        ma = FLW_LED_I_MAX_MA;
    }
    if (ma < 0.0f) {
        ma = 0.0f;
    }
    s_i_ma = ma;
    HAL_DAC_SetValue(&s_hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R,
                     current_to_dac(ma));
    return 0;
}

void led_drv_agc_freeze(bool freeze)
{
    s_agc_frozen = freeze;
}

float led_drv_get_current_ma(void)
{
    return s_i_ma;
}

#endif /* FLW_TARGET_STM32F4 */
