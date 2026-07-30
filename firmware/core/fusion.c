/**
 * @file    fusion.c
 * @brief   双层速度融合实现
 */
#include "fusion.h"

bool fusion_velocity(const velocity_t *v_top, const velocity_t *v_bot,
                     float *v_out)
{
    float wt = 0.0f;
    float wb = 0.0f;
    float wsum;

    if (velocity_is_valid(v_top) && (v_top->rho_last > 0.0f)) {
        wt = v_top->rho_last;
    }
    if (velocity_is_valid(v_bot) && (v_bot->rho_last > 0.0f)) {
        wb = v_bot->rho_last;
    }
    wsum = wt + wb;
    if (wsum <= 0.0f) {
        return false;
    }
    *v_out = (wt * velocity_get_mps(v_top) +
              wb * velocity_get_mps(v_bot)) / wsum;
    return true;
}
