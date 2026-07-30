# 红外互相关奶液流量计 - 固件

设计依据见 `../docs/`（FLW-DES-001/002/003）。代码分为**硬件层(bsp)**与**算法层(core)**，
算法层为纯 C、无平台依赖，可直接在 PC 上编译运行单元测试。

## 传感器布置（4 对双层）

```text
          流向 ──────▶
  上层:  光闸A1 ──10mm── 光闸A2     → 互相关 → v_top
  下层:  光闸B1 ──10mm── 光闸B2     → 互相关 → v_bot
  空测:  独立一路
                              fusion(ρ加权) → v → Q
```

低流量分层流时上层相关失效，由下层独立支撑；中高流量两层按置信度加权融合。

## 目录结构

```text
firmware/
├── config/
│   └── flw_config.h        全局配置(时序/滤波/互相关参数唯一来源)
├── bsp/                    硬件层(STM32F4, 需定义 FLW_TARGET_STM32F4)
│   ├── bsp_led_drv.c/.h    驱动: TIM1/8/3/4 硬件TDM + DAC恒流(4路LED)
│   └── bsp_acq.c/.h        采样: TIM2触发 双ADC 2×2同步 + DMA乒乓
├── core/                   算法层(纯C, 平台无关, 可PC单测)
│   ├── ringbuf.c/.h        浮点环形缓冲
│   ├── filters.c/.h        一阶IIR高/低通 + 5:1抽取器
│   ├── recon.c/.h          4通道槽数据重构(亮灭差分/交直流分路/串扰)
│   ├── fft.c/.h            便携复数FFT(目标板建议换CMSIS-DSP)
│   ├── xcorr.c/.h          GCC-PHAT广义互相关 + 抛物线插值 + 置信度
│   ├── velocity.c/.h       双档自适应测速状态机(每层一实例)
│   └── fusion.c/.h         上/下层速度按ρ加权融合
├── app/
│   └── main_example.c      模块装配示例(裸机超级循环)
└── tests/
    ├── test_xcorr.c        PC端单元测试
    └── Makefile
```

## 信号链与模块对应

```text
TIM1(10kHz帧) ─┬─ CH1 ──────────▶ LED_A1 (0~11.5µs)     [bsp_led_drv]
               ├─ TRGO ─▶ TIM8 ─▶ LED_B1 (12.5~24µs)
               ├─ TRGO ─▶ TIM3 ─▶ LED_A2 (25~36.5µs)
               ├─ TRGO ─▶ TIM4 ─▶ LED_B2 (37.5~49µs)
               └─ TRGO ─▶ TIM2 ─▶ 560kHz ADC触发         [bsp_acq]
ADC1(A1,A2)+ADC2(B1,B2) 双重同步扫描 ─▶ DMA乒乓(32帧/块)
  → 亮灭差分重构 → 10kHz净信号 ×4                         [recon]
  → 交流路HPF → 高速环形缓冲 ┐
  → 抽取5:1  → 低速环形缓冲 ┤                             [filters]
  → 直流路LPF → 含奶率α基线  │
                             ├→ 上层 GCC-PHAT → v_top ┐
                             └→ 下层 GCC-PHAT → v_bot ┤→ fusion → v
```

## PC 单元测试

```bash
cd tests && make
```

覆盖: 整数/小数延迟估计、无关信号拒绝、抽取器、4通道重构索引与串扰、
测速全链路、双层融合（含单层失效/双层失效场景）。

## 移植检查清单

1. CubeMX 完成时钟树(168MHz)、GPIO 复用后, 定义 `FLW_TARGET_STM32F4` 编译 bsp 与 app：
   - PA8=TIM1_CH1(LED_A1), PC6=TIM8_CH1(LED_B1), PB4=TIM3_CH1(LED_A2), PB6=TIM4_CH1(LED_B2)
   - PA4=DAC_OUT1; PA0/PA2=ADC1(A1/A2), PA1/PA3=ADC2(B1/B2)
2. `fft.c` 换成 CMSIS-DSP `arm_cfft_f32`(改 `xcorr.c` 中两处调用即可)；
3. 内存：H7 从容；F407 建议环形缓冲改 int16 + FFT 改 q15；
4. 示波器逐级验证(FLW-DES-003 第9章)后再接互相关；
5. AGC 调光必须通过 `led_drv_agc_freeze()` 与互相关取窗互斥。
