# 步进电机摆动幅度动态设置功能计划

## 需求分析

增加 `swing_amplitude` 动态设置功能：
1. 添加 `step_motor_set_swing_amplitude()` 函数用于设置摆动幅度
2. 当 `swing_amplitude = 0` 时，系统变为**纯角度闭环控制模式**（只进行位置补偿，不做往复摆动）

## 当前设计

当前 `swing_amplitude` 存储在 `step_motor_config_t` 中：
```c
typedef struct {
  float center_angle;
  float swing_amplitude;  // 当前摆动幅度
  // ...
} step_motor_config_t;
```

当前状态机逻辑（在 `step_motor_fsm.c` 中）：
- `SWING_FWD`: 正向摆动 `+SWING_AMPLITUDE`
- `SWING_REV`: 反向摆动 `-SWING_AMPLITUDE`

## 实施方案

### 阶段1: 添加设置函数 (step_motor.h/c)

在 `step_motor.h` 中添加函数声明：
```c
/**
 * @brief 设置摆动幅度
 * @param ctx 步进电机上下文指针
 * @param amplitude 摆动幅度（弧度），0表示纯角度闭环模式
 * @return 操作结果错误码
 */
step_motor_error_t step_motor_set_swing_amplitude(step_motor_context_t* ctx,
                                                  float amplitude);
```

在 `step_motor.c` 中实现：
```c
step_motor_error_t step_motor_set_swing_amplitude(step_motor_context_t* ctx,
                                                  float amplitude) {
  // 检查参数
  if (!ctx) {
    return STEP_MOTOR_ERROR_NULL_PTR;
  }
  if (!ctx->initialized) {
    return STEP_MOTOR_ERROR_UNINITIALIZED;
  }
  
  // 设置幅度（确保非负）
  ctx->config.swing_amplitude = (amplitude >= 0.0f) ? amplitude : 0.0f;
  
  return STEP_MOTOR_OK;
}
```

### 阶段2: 修改状态机逻辑 (step_motor_fsm.c)

修改状态处理器，使用 `motor->config.swing_amplitude` 替代 `SWING_AMPLITUDE` 宏：

**SWING_FWD 处理器：**
```c
static fsm_state_t fsm_handler_swing_fwd(fsm_context_t* ctx) {
  step_motor_context_t* motor = (step_motor_context_t*)fsm_get_user_data(ctx);
  
  // 如果摆动幅度为0，直接跳到采样状态（纯闭环模式）
  if (motor->config.swing_amplitude == 0.0f) {
    return STEP_MOTOR_STATE_DWELL_SAMPLE_FWD;
  }
  
  if (!motor->traj.is_running) {
    float displacement = motor->config.swing_amplitude + motor->comp_accum;
    step_motor_traj_set_target(&motor->traj, displacement);
    motor->comp_accum = 0.0f;
  } else {
    bool finished = step_motor_traj_update(&motor->traj, CONTROL_PERIOD_S);
    if (finished) {
      motor->dwell_counter = 0;
      return STEP_MOTOR_STATE_DWELL_SAMPLE_FWD;
    }
  }
  return STEP_MOTOR_STATE_SWING_FWD;
}
```

**SWING_REV 处理器：**
```c
static fsm_state_t fsm_handler_swing_rev(fsm_context_t* ctx) {
  step_motor_context_t* motor = (step_motor_context_t*)fsm_get_user_data(ctx);
  
  // 如果摆动幅度为0，直接跳到采样状态（纯闭环模式）
  if (motor->config.swing_amplitude == 0.0f) {
    return STEP_MOTOR_STATE_DWELL_SAMPLE_REV;
  }
  
  if (!motor->traj.is_running) {
    float displacement = -motor->config.swing_amplitude - motor->comp_accum;
    step_motor_traj_set_target(&motor->traj, displacement);
    motor->comp_accum = 0.0f;
  } else {
    bool finished = step_motor_traj_update(&motor->traj, CONTROL_PERIOD_S);
    if (finished) {
      motor->dwell_counter = 0;
      return STEP_MOTOR_STATE_DWELL_SAMPLE_REV;
    }
  }
  return STEP_MOTOR_STATE_SWING_REV;
}
```

### 阶段3: 修改采样逻辑 (step_motor_fsm.c)

修改 `handle_dwell_sample()` 函数，使用动态幅度：
```c
static void handle_dwell_sample(step_motor_context_t* motor, bool is_forward) {
  motor->dwell_counter++;
  
  if (motor->dwell_counter >= DWELL_TICKS) {
    float encoder_angle = step_motor_hal_read_encoder();
    
    // 使用动态摆动幅度
    float target_angle = motor->config.center_angle +
                         (is_forward ? motor->config.swing_amplitude 
                                     : -motor->config.swing_amplitude);
    target_angle = step_motor_math_normalize_angle(target_angle);
    
    float error = step_motor_math_get_shortest_path(target_angle, encoder_angle);
    
    if (fabsf(error) < DEAD_ZONE_RAD) {
      error = 0.0f;
    }
    
    motor->last_error = error;
    motor->comp_accum = error * K_COMP;
    motor->dwell_counter = 0;
  }
}
```

### 阶段4: 纯闭环模式行为

当 `swing_amplitude = 0` 时：
1. `SWING_FWD` 状态直接跳到 `DWELL_SAMPLE_FWD`
2. `DWELL_SAMPLE_FWD` 采样当前位置误差
3. 由于幅度为0，目标角度就是 `center_angle`
4. 误差补偿后进入 `SWING_REV`
5. `SWING_REV` 同样直接跳到 `DWELL_SAMPLE_REV`
6. 形成循环：在中心点进行离散位置补偿

**纯闭环模式工作流程：**
```
INIT → SWING_FWD → DWELL_SAMPLE_FWD → SWING_REV → DWELL_SAMPLE_REV → SWING_FWD ...
         (跳过)      (采样中心点)        (跳过)       (采样中心点)
```

## 文件变更清单

| 文件 | 变更内容 |
|------|----------|
| `step_motor.h` | 添加 `step_motor_set_swing_amplitude()` 声明 |
| `step_motor.c` | 实现 `step_motor_set_swing_amplitude()` |
| `step_motor_fsm.c` | 1. 使用 `motor->config.swing_amplitude` 替代宏<br>2. 添加幅度为0时的跳过逻辑 |

## 使用示例

```c
// 初始化
step_motor_context_t* motor = step_motor_get_context();
step_motor_init(motor, NULL);

// 设置为纯角度闭环模式（幅度为0）
step_motor_set_swing_amplitude(motor, 0.0f);

// 或者设置为摆动模式（幅度PI/6）
step_motor_set_swing_amplitude(motor, 3.14159265359f / 6.0f);

// 运行
while (1) {
  step_motor_run(motor);
}
```

## 注意事项

1. **动态切换**：可以在运行时动态切换摆动幅度
2. **幅度限制**：函数内部确保幅度非负
3. **状态切换**：幅度改变后，下一个状态周期生效
4. **纯闭环模式**：幅度为0时，系统只在中心点进行离散位置补偿，不做往复运动
