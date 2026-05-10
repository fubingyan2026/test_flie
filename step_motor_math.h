//
// Created by fubingyan on 25-4-5.
//

#ifndef __STEP_MOTOR_MATH_H
#define __STEP_MOTOR_MATH_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>

/* Exported functions prototypes ---------------------------------------------*/

/**
 * @brief 将角度归一化到[-PI, PI]范围
 * @param angle 输入角度（弧度）
 * @return 归一化后的角度
 */
float step_motor_math_normalize_angle(float angle);

/**
 * @brief 计算两个角度的最短路径差值
 * @param target 目标角度
 * @param current 当前角度
 * @return 最短差值（范围[-PI, PI]）
 */
float step_motor_math_get_shortest_path(float target, float current);

#ifdef __cplusplus
}
#endif

#endif /* __STEP_MOTOR_MATH_H */
