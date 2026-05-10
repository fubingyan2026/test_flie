//
// Created by fubingyan on 25-4-5.
//

/**
 * @file    step_motor_fsm.c
 * @author  fubingyan
 * @version V1.0.0
 * @date    2025-04-05
 * @brief   步进电机状态机实现（使用通用FSM框架）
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
#include "step_motor_fsm.h"
#include "step_motor.h"
#include "step_motor_math.h"
#include "step_motor_traj.h"
#include "step_motor_hal.h"

#include <math.h>
#include <string.h>

/* Private constants ---------------------------------------------------------*/

#define CONTROL_FREQ_HZ 2000                      /**< 控制频率：2kHz */
#define CONTROL_PERIOD_S (1.0f / CONTROL_FREQ_HZ) /**< 控制周期 */
#define DWELL_TIME_MS 20                          /**< 驻留时间：20ms */
#define DWELL_TICKS (DWELL_TIME_MS * CONTROL_FREQ_HZ / 1000) /**< 驻留tick数 */
#define DEAD_ZONE_DEG 0.5f                        /**< 死区角度：0.5度 */
#define DEAD_ZONE_RAD (DEAD_ZONE_DEG * 3.14159265359f / 180.0f) /**< 死区弧度 */
#define K_COMP 0.5f                               /**< 补偿系数 */

// 摆动频率调节（用户可修改此值）
#define SWING_TARGET_FREQ_HZ    2.0f    /**< 目标摆动频率（Hz） */
#define SWING_AMPLITUDE_RAD     (3.14159265359f / 6.0f)  /**< 摆动幅度（rad） */

// 根据目标频率自动计算运动参数
// 周期 = 1/freq，单程时间 = 周期/2 - 驻留时间
// 使用三角形速度曲线：s = 0.5 * a * t²，v = a * t
#define SWING_HALF_PERIOD_MS    (1000.0f / SWING_TARGET_FREQ_HZ / 2.0f)
#define SWING_MOTION_TIME_MS    (SWING_HALF_PERIOD_MS - DWELL_TIME_MS)
#define SWING_MOTION_TIME_S     (SWING_MOTION_TIME_MS / 1000.0f)

// 自动计算加速度和最大速度（三角形曲线）
// s = 0.5 * a * (t/2)² * 2 = a * t² / 4  =>  a = 4s / t²
// v = a * t/2 = 2s / t
#define SWING_AUTO_ACCEL        (4.0f * SWING_AMPLITUDE_RAD / \
                                 (SWING_MOTION_TIME_S * SWING_MOTION_TIME_S))
#define SWING_AUTO_MAX_VEL      (2.0f * SWING_AMPLITUDE_RAD / SWING_MOTION_TIME_S)

/* Private variables ---------------------------------------------------------*/

static const char* s_state_names[] = {
    "INIT",
    "SWING_FWD",
    "DWELL_SAMPLE_FWD",
    "SWING_REV",
    "DWELL_SAMPLE_REV",
    "SHIFT_CENTER"
};

/* Private function prototypes -----------------------------------------------*/

static fsm_state_t fsm_handler_init(fsm_context_t* ctx);
static fsm_state_t fsm_handler_swing_fwd(fsm_context_t* ctx);
static fsm_state_t fsm_handler_dwell_sample_fwd(fsm_context_t* ctx);
static fsm_state_t fsm_handler_swing_rev(fsm_context_t* ctx);
static fsm_state_t fsm_handler_dwell_sample_rev(fsm_context_t* ctx);
static fsm_state_t fsm_handler_shift_center(fsm_context_t* ctx);
static void handle_dwell_sample(step_motor_context_t* motor, bool is_forward);

/* Private functions ---------------------------------------------------------*/

/**
 * @brief 处理驻留采样逻辑
 * @param motor 步进电机上下文指针
 * @param is_forward true表示正向，false表示反向
 */
static void handle_dwell_sample(step_motor_context_t* motor, bool is_forward) {
  motor->dwell_counter++;

  if (motor->dwell_counter >= DWELL_TICKS) {
    // 读取编码器
    float encoder_angle = step_motor_hal_read_encoder();

    // 计算目标角度（使用动态摆动幅度）
    float target_angle = motor->config.center_angle +
                         (is_forward ? motor->config.swing_amplitude
                                     : -motor->config.swing_amplitude);
    target_angle = step_motor_math_normalize_angle(target_angle);

    // 计算误差
    float error = step_motor_math_get_shortest_path(target_angle, encoder_angle);

    // 死区过滤
    if (fabsf(error) < DEAD_ZONE_RAD) {
      error = 0.0f;
    }

    // 保存误差和补偿值
    motor->last_error = error;
    motor->comp_accum = error * K_COMP;
    motor->dwell_counter = 0;
  }
}

/**
 * @brief INIT状态处理器
 */
static fsm_state_t fsm_handler_init(fsm_context_t* ctx) {
  step_motor_context_t* motor = (step_motor_context_t*)fsm_get_user_data(ctx);

  // 初始化运行状态
  motor->target_center = 0.0f;
  motor->mech_angle = 0.0f;
  motor->elec_angle = 0.0f;
  motor->last_error = 0.0f;
  motor->comp_accum = 0.0f;
  motor->dwell_counter = 0;
  motor->center_shift_req = false;

  // 初始化轨迹规划器
  step_motor_traj_init(&motor->traj);

  // 设置轨迹规划器速度/加速度限制（根据目标频率）
  step_motor_traj_set_limits(&motor->traj,
                             SWING_AUTO_MAX_VEL,
                             SWING_AUTO_ACCEL,
                             SWING_AUTO_ACCEL);

  return STEP_MOTOR_STATE_SWING_FWD;
}

/**
 * @brief SWING_FWD状态处理器
 */
static fsm_state_t fsm_handler_swing_fwd(fsm_context_t* ctx) {
  step_motor_context_t* motor = (step_motor_context_t*)fsm_get_user_data(ctx);

  // 如果摆动幅度为0，直接跳到采样状态（纯闭环模式）
  if (motor->config.swing_amplitude == 0.0f) {
    motor->dwell_counter = 0;
    return STEP_MOTOR_STATE_DWELL_SAMPLE_FWD;
  }

  if (!motor->traj.is_running) {
    // 设置正向摆动目标（使用动态幅度）
    float displacement = motor->config.swing_amplitude + motor->comp_accum;
    step_motor_traj_set_target(&motor->traj, displacement);
    motor->comp_accum = 0.0f;
  } else {
    // 更新轨迹
    bool finished = step_motor_traj_update(&motor->traj, CONTROL_PERIOD_S);
    if (finished) {
      motor->dwell_counter = 0;
      return STEP_MOTOR_STATE_DWELL_SAMPLE_FWD;
    }
  }

  return STEP_MOTOR_STATE_SWING_FWD;
}

/**
 * @brief DWELL_SAMPLE_FWD状态处理器
 */
static fsm_state_t fsm_handler_dwell_sample_fwd(fsm_context_t* ctx) {
  step_motor_context_t* motor = (step_motor_context_t*)fsm_get_user_data(ctx);

  handle_dwell_sample(motor, true);

  // 检查是否完成驻留
  if (motor->dwell_counter == 0 && motor->last_error != 0.0f) {
    return STEP_MOTOR_STATE_SWING_REV;
  }

  return STEP_MOTOR_STATE_DWELL_SAMPLE_FWD;
}

/**
 * @brief SWING_REV状态处理器
 */
static fsm_state_t fsm_handler_swing_rev(fsm_context_t* ctx) {
  step_motor_context_t* motor = (step_motor_context_t*)fsm_get_user_data(ctx);

  // 如果摆动幅度为0，直接跳到采样状态（纯闭环模式）
  if (motor->config.swing_amplitude == 0.0f) {
    motor->dwell_counter = 0;
    return STEP_MOTOR_STATE_DWELL_SAMPLE_REV;
  }

  if (!motor->traj.is_running) {
    // 设置反向摆动目标（使用动态幅度）
    float displacement = -motor->config.swing_amplitude - motor->comp_accum;
    step_motor_traj_set_target(&motor->traj, displacement);
    motor->comp_accum = 0.0f;
  } else {
    // 更新轨迹
    bool finished = step_motor_traj_update(&motor->traj, CONTROL_PERIOD_S);
    if (finished) {
      motor->dwell_counter = 0;
      return STEP_MOTOR_STATE_DWELL_SAMPLE_REV;
    }
  }

  return STEP_MOTOR_STATE_SWING_REV;
}

/**
 * @brief DWELL_SAMPLE_REV状态处理器
 */
static fsm_state_t fsm_handler_dwell_sample_rev(fsm_context_t* ctx) {
  step_motor_context_t* motor = (step_motor_context_t*)fsm_get_user_data(ctx);

  handle_dwell_sample(motor, false);

  // 检查是否完成驻留
  if (motor->dwell_counter == 0 && motor->last_error != 0.0f) {
    return STEP_MOTOR_STATE_SWING_FWD;
  }

  return STEP_MOTOR_STATE_DWELL_SAMPLE_REV;
}

/**
 * @brief SHIFT_CENTER状态处理器
 */
static fsm_state_t fsm_handler_shift_center(fsm_context_t* ctx) {
  step_motor_context_t* motor = (step_motor_context_t*)fsm_get_user_data(ctx);

  if (motor->center_shift_req) {
    // 计算最短路径
    float shortest_path = step_motor_math_get_shortest_path(
        motor->target_center, motor->config.center_angle);

    if (!motor->traj.is_running) {
      step_motor_traj_set_target(&motor->traj, shortest_path);
    } else {
      bool finished = step_motor_traj_update(&motor->traj, CONTROL_PERIOD_S);
      if (finished) {
        motor->config.center_angle = motor->target_center;
        motor->center_shift_req = false;
        return STEP_MOTOR_STATE_SWING_FWD;
      }
    }
  } else {
    return STEP_MOTOR_STATE_SWING_FWD;
  }

  return STEP_MOTOR_STATE_SHIFT_CENTER;
}

/* Exported functions --------------------------------------------------------*/

void step_motor_fsm_init(void) {
  step_motor_context_t* motor = step_motor_get_context();

  // 初始化FSM上下文
  fsm_init(&motor->fsm_ctx, STEP_MOTOR_STATE_INIT, motor);

  // 注册状态处理器
  fsm_register_handler(&motor->fsm_ctx, STEP_MOTOR_STATE_INIT,
                       fsm_handler_init);
  fsm_register_handler(&motor->fsm_ctx, STEP_MOTOR_STATE_SWING_FWD,
                       fsm_handler_swing_fwd);
  fsm_register_handler(&motor->fsm_ctx, STEP_MOTOR_STATE_DWELL_SAMPLE_FWD,
                       fsm_handler_dwell_sample_fwd);
  fsm_register_handler(&motor->fsm_ctx, STEP_MOTOR_STATE_SWING_REV,
                       fsm_handler_swing_rev);
  fsm_register_handler(&motor->fsm_ctx, STEP_MOTOR_STATE_DWELL_SAMPLE_REV,
                       fsm_handler_dwell_sample_rev);
  fsm_register_handler(&motor->fsm_ctx, STEP_MOTOR_STATE_SHIFT_CENTER,
                       fsm_handler_shift_center);

  // 添加转换规则
  fsm_add_transition(&motor->fsm_ctx, STEP_MOTOR_STATE_INIT,
                     STEP_MOTOR_STATE_SWING_FWD, NULL);
  fsm_add_transition(&motor->fsm_ctx, STEP_MOTOR_STATE_SWING_FWD,
                     STEP_MOTOR_STATE_DWELL_SAMPLE_FWD, NULL);
  fsm_add_transition(&motor->fsm_ctx, STEP_MOTOR_STATE_DWELL_SAMPLE_FWD,
                     STEP_MOTOR_STATE_SWING_REV, NULL);
  fsm_add_transition(&motor->fsm_ctx, STEP_MOTOR_STATE_SWING_REV,
                     STEP_MOTOR_STATE_DWELL_SAMPLE_REV, NULL);
  fsm_add_transition(&motor->fsm_ctx, STEP_MOTOR_STATE_DWELL_SAMPLE_REV,
                     STEP_MOTOR_STATE_SWING_FWD, NULL);
  fsm_add_transition(&motor->fsm_ctx, STEP_MOTOR_STATE_SWING_FWD,
                     STEP_MOTOR_STATE_SHIFT_CENTER, NULL);
  fsm_add_transition(&motor->fsm_ctx, STEP_MOTOR_STATE_SWING_REV,
                     STEP_MOTOR_STATE_SHIFT_CENTER, NULL);
  fsm_add_transition(&motor->fsm_ctx, STEP_MOTOR_STATE_DWELL_SAMPLE_FWD,
                     STEP_MOTOR_STATE_SHIFT_CENTER, NULL);
  fsm_add_transition(&motor->fsm_ctx, STEP_MOTOR_STATE_DWELL_SAMPLE_REV,
                     STEP_MOTOR_STATE_SHIFT_CENTER, NULL);
  fsm_add_transition(&motor->fsm_ctx, STEP_MOTOR_STATE_SHIFT_CENTER,
                     STEP_MOTOR_STATE_SWING_FWD, NULL);

#if FSM_ENABLE_DEBUG
  fsm_set_state_names(&motor->fsm_ctx, s_state_names, 6);
#endif
}

void step_motor_fsm_update(void) {
  step_motor_context_t* motor = step_motor_get_context();
  fsm_step(&motor->fsm_ctx);
}
