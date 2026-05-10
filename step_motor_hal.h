//
// Created by fubingyan on 25-4-5.
//

#ifndef __STEP_MOTOR_HAL_H
#define __STEP_MOTOR_HAL_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>

/* Exported functions prototypes ---------------------------------------------*/

/**
 * @brief 读取编码器角度
 * @return 编码器当前角度（弧度，范围[-PI, PI]）
 */
float step_motor_hal_read_encoder(void);

/**
 * @brief 设置PWM占空比
 * @param duty_a A相占空比（-1.0 ~ 1.0）
 * @param duty_b B相占空比（-1.0 ~ 1.0）
 */
void step_motor_hal_set_pwm_duty(float duty_a, float duty_b);

/**
 * @brief 获取系统tick计数
 * @return 当前tick值
 */
uint32_t step_motor_hal_get_tick(void);

#ifdef __cplusplus
}
#endif

#endif /* __STEP_MOTOR_HAL_H */
