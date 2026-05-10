//
// Created by fubingyan on 25-4-5.
//

/**
 * @file    step_motor_traj.c
 * @author  fubingyan
 * @version V1.0.0
 * @date    2025-04-05
 * @brief   步进电机轨迹规划器实现（梯形加减速）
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
#include "step_motor_traj.h"

#include <math.h>
#include <string.h>

/* Private constants ---------------------------------------------------------*/

#define DEFAULT_MAX_VEL 10.0f
#define DEFAULT_ACCEL   50.0f
#define DEFAULT_DECEL   50.0f

/* Exported functions --------------------------------------------------------*/

step_motor_traj_error_t step_motor_traj_init(step_motor_traj_context_t* ctx) {
  // 检查参数有效性
  if (!ctx) {
    return STEP_MOTOR_TRAJ_ERROR_NULL_PTR;
  }

  // 清零上下文
  memset(ctx, 0, sizeof(step_motor_traj_context_t));

  // 设置默认值
  ctx->max_vel = DEFAULT_MAX_VEL;
  ctx->accel = DEFAULT_ACCEL;
  ctx->decel = DEFAULT_DECEL;
  ctx->phase = STEP_MOTOR_TRAJ_PHASE_IDLE;
  ctx->is_running = false;

  return STEP_MOTOR_TRAJ_OK;
}

step_motor_traj_error_t step_motor_traj_set_target(
    step_motor_traj_context_t* ctx, float displacement) {
  // 检查参数有效性
  if (!ctx) {
    return STEP_MOTOR_TRAJ_ERROR_NULL_PTR;
  }

  // 设置目标参数
  ctx->target_disp = displacement;
  ctx->start_pos = ctx->current_pos;
  ctx->phase = STEP_MOTOR_TRAJ_PHASE_ACCEL;
  ctx->is_running = true;

  // 根据方向设置速度符号
  if (displacement < 0.0f) {
    ctx->max_vel = -fabsf(DEFAULT_MAX_VEL);
  } else {
    ctx->max_vel = fabsf(DEFAULT_MAX_VEL);
  }

  return STEP_MOTOR_TRAJ_OK;
}

bool step_motor_traj_update(step_motor_traj_context_t* ctx, float dt) {
  // 检查参数有效性
  if (!ctx) {
    return true;
  }

  // 未运行状态直接返回完成
  if (!ctx->is_running) {
    return true;
  }

  // 计算剩余位移
  float remaining = ctx->target_disp - (ctx->current_pos - ctx->start_pos);

  switch (ctx->phase) {
    case STEP_MOTOR_TRAJ_PHASE_ACCEL: {
      // 加速阶段
      int direction = (ctx->target_disp > 0) ? 1 : -1;
      ctx->current_vel += ctx->accel * dt * direction;

      // 检查是否达到最大速度
      if ((ctx->target_disp > 0 && ctx->current_vel >= ctx->max_vel) ||
          (ctx->target_disp < 0 && ctx->current_vel <= ctx->max_vel)) {
        ctx->current_vel = ctx->max_vel;
        ctx->phase = STEP_MOTOR_TRAJ_PHASE_CRUISE;
      }

      // 检查是否需要开始减速
      float decel_dist = (ctx->current_vel * ctx->current_vel) / (2.0f * ctx->decel);
      if (fabsf(remaining) <= decel_dist) {
        ctx->phase = STEP_MOTOR_TRAJ_PHASE_DECEL;
      }
      break;
    }

    case STEP_MOTOR_TRAJ_PHASE_CRUISE: {
      // 匀速阶段
      ctx->current_vel = ctx->max_vel;

      // 检查是否需要开始减速
      float decel_dist = (ctx->current_vel * ctx->current_vel) / (2.0f * ctx->decel);
      if (fabsf(remaining) <= decel_dist) {
        ctx->phase = STEP_MOTOR_TRAJ_PHASE_DECEL;
      }
      break;
    }

    case STEP_MOTOR_TRAJ_PHASE_DECEL: {
      // 减速阶段
      int direction = (ctx->target_disp > 0) ? 1 : -1;
      ctx->current_vel -= ctx->decel * dt * direction;

      // 检查是否到达目标
      if ((ctx->target_disp > 0 && ctx->current_vel <= 0.0f) ||
          (ctx->target_disp < 0 && ctx->current_vel >= 0.0f)) {
        ctx->current_vel = 0.0f;
        ctx->current_pos = ctx->start_pos + ctx->target_disp;
        ctx->phase = STEP_MOTOR_TRAJ_PHASE_IDLE;
        ctx->is_running = false;
        return true;
      }
      break;
    }

    case STEP_MOTOR_TRAJ_PHASE_IDLE:
    default:
      ctx->current_vel = 0.0f;
      ctx->is_running = false;
      return true;
  }

  // 更新位置
  ctx->current_pos += ctx->current_vel * dt;

  return false;
}

step_motor_traj_error_t step_motor_traj_set_limits(step_motor_traj_context_t* ctx,
                                                   float max_vel,
                                                   float accel,
                                                   float decel) {
  // 检查参数有效性
  if (!ctx) {
    return STEP_MOTOR_TRAJ_ERROR_NULL_PTR;
  }

  // 设置速度限制
  ctx->max_vel = max_vel;
  ctx->accel = accel;
  ctx->decel = decel;

  return STEP_MOTOR_TRAJ_OK;
}
