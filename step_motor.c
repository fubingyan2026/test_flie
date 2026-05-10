//
// Created by fubingyan on 25-4-5.
//

/**
 * @file    step_motor.c
 * @author  fubingyan
 * @version V1.0.0
 * @date    2025-04-05
 * @brief   步进电机控制主模块实现
 * @attention
 *
 * Copyright (c) 2025 Company Name.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 *
 */

/* Includes ------------------------------------------------------------------*/
#include "step_motor.h"
#include "step_motor_math.h"
#include "step_motor_driver.h"
#include "step_motor_fsm.h"

#include <math.h>
#include <string.h>

/* Private constants ---------------------------------------------------------*/

#define DEFAULT_SWING_AMPLITUDE (3.14159265359f / 6.0f)  /**< 默认摆动幅度：PI/6 */
#define DEFAULT_CONTROL_FREQ_HZ 2000                      /**< 默认控制频率：2kHz */
#define DEFAULT_DWELL_TIME_MS 20                          /**< 默认驻留时间：20ms */
#define DEFAULT_DEAD_ZONE_DEG 0.5f                        /**< 默认死区：0.5度 */
#define DEFAULT_K_COMP 0.5f                               /**< 默认补偿系数 */
#define DEFAULT_POLE_PAIRS 50.0f                          /**< 默认极对数 */

/* Private variables ---------------------------------------------------------*/

static step_motor_context_t s_motor_ctx;                  /**< 步进电机上下文实例 */

/* Exported functions --------------------------------------------------------*/

step_motor_context_t* step_motor_get_context(void) {
  return &s_motor_ctx;
}

step_motor_error_t step_motor_init(step_motor_context_t* ctx,
                                   const step_motor_config_t* config) {
  // 检查参数有效性
  if (!ctx) {
    return STEP_MOTOR_ERROR_NULL_PTR;
  }

  // 如果已初始化，先反初始化
  if (ctx->initialized) {
    step_motor_deinit(ctx);
  }

  // 清零上下文
  memset(ctx, 0, sizeof(step_motor_context_t));

  // 保存配置或使用默认值
  if (config) {
    ctx->config = *config;
  } else {
    ctx->config.center_angle = 0.0f;
    ctx->config.swing_amplitude = DEFAULT_SWING_AMPLITUDE;
    ctx->config.control_freq_hz = DEFAULT_CONTROL_FREQ_HZ;
    ctx->config.dwell_time_ms = DEFAULT_DWELL_TIME_MS;
    ctx->config.dead_zone_rad = DEFAULT_DEAD_ZONE_DEG * 3.14159265359f / 180.0f;
    ctx->config.k_comp = DEFAULT_K_COMP;
    ctx->config.pole_pairs = DEFAULT_POLE_PAIRS;
  }

  // 初始化运行状态
  ctx->target_center = ctx->config.center_angle;
  ctx->mech_angle = 0.0f;
  ctx->elec_angle = 0.0f;
  ctx->last_error = 0.0f;
  ctx->comp_accum = 0.0f;
  ctx->dwell_counter = 0;
  ctx->center_shift_req = false;

  // 初始化轨迹规划器
  step_motor_traj_init(&ctx->traj);

  // 初始化状态机
  step_motor_fsm_init();

  // 标记初始化完成
  ctx->initialized = true;

  return STEP_MOTOR_OK;
}

void step_motor_deinit(step_motor_context_t* ctx) {
  if (!ctx) {
    return;
  }

  // 反初始化轨迹规划器
  step_motor_traj_init(&ctx->traj);

  // 重置状态
  ctx->initialized = false;
}

bool step_motor_is_initialized(const step_motor_context_t* ctx) {
  return (ctx && ctx->initialized);
}

step_motor_error_t step_motor_set_center(step_motor_context_t* ctx,
                                         float new_center) {
  // 检查参数有效性
  if (!ctx) {
    return STEP_MOTOR_ERROR_NULL_PTR;
  }

  // 检查是否已初始化
  if (!ctx->initialized) {
    return STEP_MOTOR_ERROR_UNINITIALIZED;
  }

  // 归一化并设置新中心
  ctx->target_center = step_motor_math_normalize_angle(new_center);
  ctx->center_shift_req = true;

  // 请求状态转换
  fsm_request_transition(&ctx->fsm_ctx, STEP_MOTOR_STATE_SHIFT_CENTER);

  return STEP_MOTOR_OK;
}

step_motor_error_t step_motor_set_swing_amplitude(step_motor_context_t* ctx,
                                                  float amplitude) {
  // 检查参数有效性
  if (!ctx) {
    return STEP_MOTOR_ERROR_NULL_PTR;
  }

  // 检查是否已初始化
  if (!ctx->initialized) {
    return STEP_MOTOR_ERROR_UNINITIALIZED;
  }

  // 设置幅度（确保非负）
  ctx->config.swing_amplitude = (amplitude >= 0.0f) ? amplitude : 0.0f;

  return STEP_MOTOR_OK;
}

void step_motor_run(step_motor_context_t* ctx) {
  // 检查参数有效性
  if (!ctx) {
    return;
  }

  // 检查是否已初始化
  if (!ctx->initialized) {
    return;
  }

  // 更新状态机
  step_motor_fsm_update();
}

void step_motor_timer_isr(step_motor_context_t* ctx) {
  // 检查参数有效性
  if (!ctx) {
    return;
  }

  // 检查是否已初始化
  if (!ctx->initialized) {
    return;
  }

  // 计算机械角度
  if (ctx->traj.is_running) {
    ctx->mech_angle = ctx->config.center_angle + ctx->traj.current_pos;
  } else {
    ctx->mech_angle = ctx->config.center_angle;
  }

  // 计算控制周期
  float control_period_s = 1.0f / ctx->config.control_freq_hz;

  // 更新电气角度（通过速度积分确保连续性）
  float delta_mech = ctx->traj.current_vel * control_period_s;
  ctx->elec_angle += delta_mech * ctx->config.pole_pairs;
  ctx->elec_angle = step_motor_math_normalize_angle(ctx->elec_angle);

  // 更新驱动器输出
  step_motor_driver_update(ctx->elec_angle);
}
