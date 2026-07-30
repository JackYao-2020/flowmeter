/**
 * @file    fusion.h
 * @brief   速度计算部分 - 上/下层双通道速度融合
 *
 * 物理背景(FLW-DES-003 第0章): 挤奶管路为分层/段塞两相流。
 *   - 低流量: 奶只在管底流动, 上层光闸看到的是空气 -> 上层相关失效,
 *     速度由下层通道独立支撑;
 *   - 中高流量(段塞/满管): 两层都有有效相关, 按置信度加权提高鲁棒性。
 */
#ifndef FLW_FUSION_H
#define FLW_FUSION_H

#include <stdbool.h>
#include "velocity.h"

/**
 * @brief  融合上层(v_top)与下层(v_bot)的速度估计
 * @param  v_top  上层测速状态机(光闸 A1->A2)
 * @param  v_bot  下层测速状态机(光闸 B1->B2)
 * @param  v_out  [出] 融合速度 m/s
 * @return false = 两层均无效(如空管), v_out 不写入
 * @note   权重 = 各层最近一次归一化互相关系数 rho(仅统计有效层)
 */
bool fusion_velocity(const velocity_t *v_top, const velocity_t *v_bot,
                     float *v_out);

#endif /* FLW_FUSION_H */
