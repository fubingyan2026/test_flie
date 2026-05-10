//
// Created by fubingyan on 25-4-5.
//

/**
 * @file    step_motor_math.c
 * @author  fubingyan
 * @version V1.0.0
 * @date    2025-04-05
 * @brief   步进电机数学工具函数实现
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
#include "step_motor_math.h"

/* Private constants ---------------------------------------------------------*/

#define PI 3.14159265359f
#define TWO_PI (2.0f * PI)
#define INV_TWO_PI (1.0f / TWO_PI)

/* Exported functions --------------------------------------------------------*/

float step_motor_math_normalize_angle(float angle) {
  // 快速约减：先减去整数个2π，将角度缩小到[-2π, 2π]范围
  // 使用乘法替代除法，避免fmodf函数调用
  int n = (int)(angle * INV_TWO_PI);
  angle -= n * TWO_PI;

  // 调整到[-π, π]范围，最多需要一次加减
  if (angle > PI) {
    angle -= TWO_PI;
  } else if (angle < -PI) {
    angle += TWO_PI;
  }

  return angle;
}

float step_motor_math_get_shortest_path(float target, float current) {
  float diff = target - current;
  diff = step_motor_math_normalize_angle(diff);
  return diff;
}
