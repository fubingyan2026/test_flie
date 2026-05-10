//
// Created by fubingyan on 25-4-5.
//

/**
 * @file    step_motor_driver.c
 * @author  fubingyan
 * @version V1.0.0
 * @date    2025-04-05
 * @brief   步进电机微步驱动器实现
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
#include "step_motor_driver.h"
#include "step_motor_hal.h"

#include <math.h>

/* Private constants ---------------------------------------------------------*/

#define PWM_MAX_DUTY 0.95f

/* Exported functions --------------------------------------------------------*/

void step_motor_driver_update(float theta_elec) {
  float sin_val = sinf(theta_elec);
  float cos_val = cosf(theta_elec);

  float duty_a = sin_val * PWM_MAX_DUTY;
  float duty_b = cos_val * PWM_MAX_DUTY;

  step_motor_hal_set_pwm_duty(duty_a, duty_b);
}
