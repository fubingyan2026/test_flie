//
// Created by fubingyan on 25-4-5.
//

#ifndef __STEP_MOTOR_TRAJ_H
#define __STEP_MOTOR_TRAJ_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 轨迹规划器错误码枚举
 */
typedef enum {
  STEP_MOTOR_TRAJ_OK = 0,                 /**< 操作成功 */
  STEP_MOTOR_TRAJ_ERROR_NULL_PTR,         /**< 空指针错误 */
  STEP_MOTOR_TRAJ_ERROR_INVALID_PARAM,    /**< 无效参数 */
} step_motor_traj_error_t;

/**
 * @brief 轨迹规划阶段枚举
 */
typedef enum {
  STEP_MOTOR_TRAJ_PHASE_IDLE = 0,         /**< 空闲状态 */
  STEP_MOTOR_TRAJ_PHASE_ACCEL,            /**< 加速阶段 */
  STEP_MOTOR_TRAJ_PHASE_CRUISE,           /**< 匀速阶段 */
  STEP_MOTOR_TRAJ_PHASE_DECEL,            /**< 减速阶段 */
} step_motor_traj_phase_t;

/**
 * @brief 轨迹规划器上下文结构体
 */
typedef struct {
  float target_disp;                      /**< 目标位移 */
  float start_pos;                        /**< 起始位置 */
  float current_pos;                      /**< 当前位置 */
  float current_vel;                      /**< 当前速度 */
  float max_vel;                          /**< 最大速度 */
  float accel;                            /**< 加速度 */
  float decel;                            /**< 减速度 */
  step_motor_traj_phase_t phase;          /**< 当前阶段 */
  bool is_running;                        /**< 运行标志 */
} step_motor_traj_context_t;

/* Exported functions prototypes ---------------------------------------------*/

/**
 * @brief 初始化轨迹规划器
 * @param ctx 轨迹规划器上下文指针
 * @return 操作结果错误码
 */
step_motor_traj_error_t step_motor_traj_init(step_motor_traj_context_t* ctx);

/**
 * @brief 设置目标位移
 * @param ctx 轨迹规划器上下文指针
 * @param displacement 目标位移量
 * @return 操作结果错误码
 */
step_motor_traj_error_t step_motor_traj_set_target(
    step_motor_traj_context_t* ctx, float displacement);

/**
 * @brief 更新轨迹规划器（每控制周期调用）
 * @param ctx 轨迹规划器上下文指针
 * @param dt 时间步长（秒）
 * @return true表示轨迹完成，false表示进行中
 */
bool step_motor_traj_update(step_motor_traj_context_t* ctx, float dt);

/**
 * @brief 设置轨迹规划器速度限制
 * @param ctx 轨迹规划器上下文指针
 * @param max_vel 最大速度（rad/s）
 * @param accel 加速度（rad/s²）
 * @param decel 减速度（rad/s²）
 * @return 操作结果错误码
 */
step_motor_traj_error_t step_motor_traj_set_limits(step_motor_traj_context_t* ctx,
                                                   float max_vel,
                                                   float accel,
                                                   float decel);

#ifdef __cplusplus
}
#endif

#endif /* __STEP_MOTOR_TRAJ_H */
