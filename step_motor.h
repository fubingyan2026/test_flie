//
// Created by fubingyan on 25-4-5.
//

#ifndef __STEP_MOTOR_H
#define __STEP_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "fsm.h"
#include "step_motor_traj.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 步进电机错误码枚举
 */
typedef enum {
  STEP_MOTOR_OK = 0,                      /**< 操作成功 */
  STEP_MOTOR_ERROR_NULL_PTR,              /**< 空指针错误 */
  STEP_MOTOR_ERROR_INVALID_PARAM,         /**< 无效参数 */
  STEP_MOTOR_ERROR_UNINITIALIZED,         /**< 未初始化 */
} step_motor_error_t;

/**
 * @brief 步进电机配置结构体
 */
typedef struct {
  float center_angle;                     /**< 摆动中心角度（弧度） */
  float swing_amplitude;                  /**< 摆动幅度（弧度） */
  uint32_t control_freq_hz;               /**< 控制频率（Hz） */
  uint32_t dwell_time_ms;                 /**< 驻留时间（ms） */
  float dead_zone_rad;                    /**< 死区角度（弧度） */
  float k_comp;                           /**< 补偿系数 */
  float pole_pairs;                       /**< 电机极对数 */
} step_motor_config_t;

/**
 * @brief 步进电机上下文结构体前向声明
 */
typedef struct step_motor_context step_motor_context_t;

/**
 * @brief 步进电机上下文结构体
 */
struct step_motor_context {
  step_motor_config_t config;             /**< 配置参数 */

  fsm_context_t fsm_ctx;                  /**< FSM上下文 */
  float target_center;                    /**< 目标中心角度 */
  float mech_angle;                       /**< 机械角度 */
  float elec_angle;                       /**< 电气角度 */
  float last_error;                       /**< 上次误差 */
  float comp_accum;                       /**< 累积补偿值 */
  uint32_t dwell_counter;                 /**< 驻留计数器 */
  bool center_shift_req;                  /**< 中心切换请求标志 */
  bool initialized;                       /**< 初始化标志 */
  step_motor_traj_context_t traj;         /**< 轨迹规划器上下文 */
};

/* Exported functions prototypes ---------------------------------------------*/

/**
 * @brief 获取步进电机上下文（单例模式）
 * @return 步进电机上下文指针
 */
step_motor_context_t* step_motor_get_context(void);

/**
 * @brief 初始化步进电机模块
 * @param ctx 步进电机上下文指针
 * @param config 配置结构体指针
 * @return 操作结果错误码
 */
step_motor_error_t step_motor_init(step_motor_context_t* ctx,
                                   const step_motor_config_t* config);

/**
 * @brief 反初始化步进电机模块
 * @param ctx 步进电机上下文指针
 */
void step_motor_deinit(step_motor_context_t* ctx);

/**
 * @brief 检查步进电机模块是否已初始化
 * @param ctx 步进电机上下文指针
 * @return true表示已初始化，false表示未初始化
 */
bool step_motor_is_initialized(const step_motor_context_t* ctx);

/**
 * @brief 设置摆动中心角度
 * @param ctx 步进电机上下文指针
 * @param new_center 新的中心角度（弧度）
 * @return 操作结果错误码
 */
step_motor_error_t step_motor_set_center(step_motor_context_t* ctx,
                                         float new_center);

/**
 * @brief 设置摆动幅度
 * @param ctx 步进电机上下文指针
 * @param amplitude 摆动幅度（弧度），0表示纯角度闭环模式
 * @return 操作结果错误码
 */
step_motor_error_t step_motor_set_swing_amplitude(step_motor_context_t* ctx,
                                                  float amplitude);

/**
 * @brief 运行步进电机状态机（主循环调用）
 * @param ctx 步进电机上下文指针
 */
void step_motor_run(step_motor_context_t* ctx);

/**
 * @brief 步进电机定时器中断服务函数
 * @param ctx 步进电机上下文指针
 */
void step_motor_timer_isr(step_motor_context_t* ctx);

#ifdef __cplusplus
}
#endif

#endif /* __STEP_MOTOR_H */
