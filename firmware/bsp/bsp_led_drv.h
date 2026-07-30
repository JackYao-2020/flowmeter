/**
 * @file    bsp_led_drv.h
 * @brief   驱动部分 - 4 路 LED 恒流驱动与 TDM 硬件时序 (STM32F4)
 *
 * 硬件方案(FLW-DES-003 第1章, 传感器命名见第0章):
 *   - TIM1 @168MHz: 帧定时器 10kHz(100us)。CH1(PWM1) 输出 LED_A1 使能
 *           脉冲(0~11.5us), 更新事件作 TRGO, 同步 TIM8/TIM3/TIM4/TIM2。
 *   - TIM8 @168MHz: 单脉冲, TIM1 触发, CH1(PWM2) 输出 LED_B1 (12.5~24us)。
 *   - TIM3 @84MHz : 单脉冲, TIM1 触发, CH1(PWM2) 输出 LED_A2 (25~36.5us)。
 *   - TIM4 @84MHz : 单脉冲, TIM1 触发, CH1(PWM2) 输出 LED_B2 (37.5~49us)。
 *   - DAC  OUT1   : 恒流环基准电压, I_LED = V_DAC / Rs, 4 路共用保证一致。
 *   - 恒流电路: 运放 + NMOS + Rs(1Ω) 闭环恒流沉; 模拟开关由 LEDx_EN 控制,
 *     在 V_DAC / GND 间切换运放同相端(环路始终闭合, 开关沿干净)。
 *
 * 全部时序由定时器硬件生成, 软件仅初始化一次, 运行期零参与。
 */
#ifndef BSP_LED_DRV_H
#define BSP_LED_DRV_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief  初始化 TIM1/TIM8/TIM3/TIM4/DAC 与默认 LED 电流(不启动时序)
 * @return 0 成功, <0 失败
 */
int led_drv_init(void);

/** @brief 启动 TDM 时序(TIM1 主定时器起跑, 其余定时器被硬件带动) */
void led_drv_start(void);

/** @brief 停止时序(4 路 LED 熄灭) */
void led_drv_stop(void);

/**
 * @brief  设置 LED 峰值电流(AGC 执行接口)
 * @param  ma 目标电流 mA, 内部限幅到 [0, FLW_LED_I_MAX_MA]
 * @return 0 成功; -1 AGC 处于冻结期(互相关窗口内), 本次拒绝
 * @note   4 路 LED 共用同一基准, 保证各通道增益一致(FLW-DES-003 2.3节)
 */
int led_drv_set_current_ma(float ma);

/** @brief 互相关取窗期间必须冻结 AGC, 否则幅度台阶产生伪相关 */
void led_drv_agc_freeze(bool freeze);

/** @brief 读取当前设定电流(mA), 供直流路幅度补偿 */
float led_drv_get_current_ma(void);

#endif /* BSP_LED_DRV_H */
