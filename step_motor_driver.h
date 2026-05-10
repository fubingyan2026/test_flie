//
// Created by fubingyan on 25-4-5.
//

#ifndef __STEP_MOTOR_DRIVER_H
#define __STEP_MOTOR_DRIVER_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>

/* Exported functions prototypes ---------------------------------------------*/

/**
 * @brief 更新微步驱动器输出
 * @param theta_elec 电气角度（弧度）
 */
void step_motor_driver_update(float theta_elec);

#ifdef __cplusplus
}
#endif

#endif /* __STEP_MOTOR_DRIVER_H */
