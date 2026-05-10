//
// Created by fubingyan on 25-4-5.
//

#ifndef __STEP_MOTOR_FSM_H
#define __STEP_MOTOR_FSM_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "fsm.h"
#include <stdint.h>

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 步进电机状态枚举
 */
typedef enum {
  STEP_MOTOR_STATE_INIT = 0,              /**< 初始化状态 */
  STEP_MOTOR_STATE_SWING_FWD,             /**< 正向摆动 */
  STEP_MOTOR_STATE_DWELL_SAMPLE_FWD,      /**< 正向驻留采样 */
  STEP_MOTOR_STATE_SWING_REV,             /**< 反向摆动 */
  STEP_MOTOR_STATE_DWELL_SAMPLE_REV,      /**< 反向驻留采样 */
  STEP_MOTOR_STATE_SHIFT_CENTER,          /**< 切换中心点 */
} step_motor_state_t;

/* Exported functions prototypes ---------------------------------------------*/

/**
 * @brief 初始化步进电机状态机
 */
void step_motor_fsm_init(void);

/**
 * @brief 更新步进电机状态机（主循环调用）
 */
void step_motor_fsm_update(void);

#ifdef __cplusplus
}
#endif

#endif /* __STEP_MOTOR_FSM_H */
