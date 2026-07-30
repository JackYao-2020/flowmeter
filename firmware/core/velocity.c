/**
 * @file    velocity.c
 * @brief   双档测速状态机实现
 */
#include <math.h>
#include <string.h>
#include "velocity.h"
#include "xcorr.h"

/* 档位参数表 */
typedef struct {
    float    fs;
    uint32_t nwin;
    uint32_t lag_min;
    uint32_t lag_max;
} band_cfg_t;

static const band_cfg_t BAND_CFG[2] = {
    { FLW_BAND_HIGH_FS, FLW_BAND_HIGH_NWIN,
      FLW_BAND_HIGH_LAG_MIN, FLW_BAND_HIGH_LAG_MAX },
    { FLW_BAND_LOW_FS,  FLW_BAND_LOW_NWIN,
      FLW_BAND_LOW_LAG_MIN,  FLW_BAND_LOW_LAG_MAX  },
};

/* 取窗工作区(上下层两个状态机顺序调用, 可安全共用; 静态分配避免栈溢出) */
static float s_wx[FLW_XCORR_NWIN_MAX];
static float s_wy[FLW_XCORR_NWIN_MAX];

void velocity_init(velocity_t *vm,
                   ringf_t *rb_fast_up, ringf_t *rb_fast_dn,
                   ringf_t *rb_slow_up, ringf_t *rb_slow_dn)
{
    memset(vm, 0, sizeof(*vm));
    vm->rb_fast_up = rb_fast_up;
    vm->rb_fast_dn = rb_fast_dn;
    vm->rb_slow_up = rb_slow_up;
    vm->rb_slow_dn = rb_slow_dn;
    vm->band       = FLW_BAND_HIGH;
}

/* 最近 hist_len 个 tau 的中值(插入排序小数组) */
static float tau_median(const velocity_t *vm)
{
    float tmp[5];
    uint8_t i, j, n = vm->hist_len;
    memcpy(tmp, vm->tau_hist, sizeof(tmp));
    for (i = 1u; i < n; i++) {
        float key = tmp[i];
        for (j = i; (j > 0u) && (tmp[j - 1u] > key); j--) {
            tmp[j] = tmp[j - 1u];
        }
        tmp[j] = key;
    }
    return tmp[n / 2u];
}

/* 档位切换状态机: 连续 FLW_BAND_SWITCH_CNT 次越界才切, 阈值带滞回 */
static void band_fsm(velocity_t *vm, float tau)
{
    bool want_switch =
        ((vm->band == FLW_BAND_HIGH) && (tau > FLW_BAND_TAU_HI2LO_S)) ||
        ((vm->band == FLW_BAND_LOW)  && (tau < FLW_BAND_TAU_LO2HI_S));

    if (want_switch) {
        if (++vm->band_sw_cnt >= FLW_BAND_SWITCH_CNT) {
            vm->band = (vm->band == FLW_BAND_HIGH) ? FLW_BAND_LOW
                                                   : FLW_BAND_HIGH;
            vm->band_sw_cnt = 0u;
            vm->hist_len = 0u;      /* 换档后中值历史作废 */
            vm->hist_idx = 0u;
        }
    } else {
        vm->band_sw_cnt = 0u;
    }
}

bool velocity_step(velocity_t *vm)
{
    const band_cfg_t *cfg = &BAND_CFG[vm->band];
    ringf_t *ru = (vm->band == FLW_BAND_HIGH) ? vm->rb_fast_up
                                              : vm->rb_slow_up;
    ringf_t *rd = (vm->band == FLW_BAND_HIGH) ? vm->rb_fast_dn
                                              : vm->rb_slow_dn;
    float lag, rho, tau, tau_med, v_new;

    /* 1. 取最近 N 点窗口(数据不足直接返回) */
    if (!ringf_latest(ru, s_wx, cfg->nwin) ||
        !ringf_latest(rd, s_wy, cfg->nwin)) {
        return false;
    }

    /* 2. GCC-PHAT 延迟估计 */
    if (!xcorr_gcc_phat(s_wx, s_wy, cfg->nwin,
                        cfg->lag_min, cfg->lag_max, &lag, &rho)) {
        return false;
    }

    /* 3. 置信度门限: 不达标保持上次值, 连续超限置失效 */
    vm->rho_last = rho;
    if (rho < FLW_RHO_MIN) {
        if (vm->bad_cnt < 0xFFu) {
            vm->bad_cnt++;
        }
        if (vm->bad_cnt >= FLW_RHO_BAD_LIMIT) {
            vm->valid = false;
        }
        return false;
    }
    vm->bad_cnt = 0u;

    /* 4. 样本滞后 -> 物理延迟: 补偿同层对内 TDM 固定偏移 50us */
    tau = lag / cfg->fs + FLW_PAIR_SKEW_S;
    vm->tau_last = tau;

    /* 5. 中值滤波(抗单次野值) */
    vm->tau_hist[vm->hist_idx] = tau;
    vm->hist_idx = (uint8_t)((vm->hist_idx + 1u) % 5u);
    if (vm->hist_len < 5u) {
        vm->hist_len++;
    }
    tau_med = tau_median(vm);

    /* 6. tau -> v, 变化率限幅 + EMA 平滑 */
    v_new = FLW_SENSOR_SPACING_M / tau_med;
    if (vm->ema_valid) {
        float lo = vm->v_ema * (1.0f - FLW_V_SLEW_RATIO);
        float hi = vm->v_ema * (1.0f + FLW_V_SLEW_RATIO);
        if (v_new < lo) { v_new = lo; }
        if (v_new > hi) { v_new = hi; }
        vm->v_ema += FLW_V_EMA_ALPHA * (v_new - vm->v_ema);
    } else {
        vm->v_ema    = v_new;
        vm->ema_valid = true;
    }
    vm->valid = true;

    /* 7. 档位状态机(用中值 tau, 带滞回) */
    band_fsm(vm, tau_med);
    return true;
}

float velocity_get_mps(const velocity_t *vm)
{
    return vm->v_ema;
}

bool velocity_is_valid(const velocity_t *vm)
{
    return vm->valid;
}

flw_band_t velocity_get_band(const velocity_t *vm)
{
    return vm->band;
}
