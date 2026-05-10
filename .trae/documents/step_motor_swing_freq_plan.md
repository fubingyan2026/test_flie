# 步进电机摆动频率可调功能计划

## 目标
将摆动频率（周期）通过宏定义可调节，使用户能够方便地调整电机摆动速度。

## 当前频率相关参数分析

当前影响摆动频率的参数分布在两个文件中：

### 1. step_motor_traj.c（轨迹规划器）
```c
#define DEFAULT_MAX_VEL 10.0f   // 最大速度 10 rad/s
#define DEFAULT_ACCEL   50.0f   // 加速度 50 rad/s²
#define DEFAULT_DECEL   50.0f   // 减速度 50 rad/s²
```

### 2. step_motor_fsm.c（状态机）
```c
#define DWELL_TIME_MS 20        // 驻留时间 20ms
```

### 3. 当前摆动周期计算（以幅度 π/6 为例）
- 由于加速距离 > 位移，实际为三角形速度曲线
- 单程运动时间 = 2 × √(位移/加速度) = 2 × √(0.524/50) ≈ 204ms
- 一个完整周期 = 204ms × 2 + 20ms × 2 = 448ms
- **频率 ≈ 2.23 Hz**

## 实施方案

### 方案：添加目标频率宏，自动计算运动参数

在 `step_motor_fsm.c` 中添加目标频率宏，根据目标频率和摆动幅度自动计算合适的速度和加速度。

### 阶段1: 在 step_motor_fsm.c 添加频率调节宏

```c
/* Private constants ---------------------------------------------------------*/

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
```

### 阶段2: 修改轨迹规划器初始化

修改 `step_motor_traj.c`，添加设置速度和加速度的函数：

**step_motor_traj.h 添加：**
```c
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
```

**step_motor_traj.c 实现：**
```c
step_motor_traj_error_t step_motor_traj_set_limits(step_motor_traj_context_t* ctx,
                                                   float max_vel,
                                                   float accel,
                                                   float decel) {
  if (!ctx) {
    return STEP_MOTOR_TRAJ_ERROR_NULL_PTR;
  }
  
  ctx->max_vel = max_vel;
  ctx->accel = accel;
  ctx->decel = decel;
  
  return STEP_MOTOR_TRAJ_OK;
}
```

### 阶段3: 在状态机初始化时应用频率参数

修改 `step_motor_fsm.c` 中的 `fsm_handler_init()`：

```c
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
```

### 阶段4: 添加运行时频率调节函数（可选）

如果需要运行时动态调节频率，添加以下函数：

**step_motor.h 添加：**
```c
/**
 * @brief 设置摆动频率
 * @param ctx 步进电机上下文指针
 * @param freq_hz 目标频率（Hz）
 * @return 操作结果错误码
 */
step_motor_error_t step_motor_set_swing_freq(step_motor_context_t* ctx,
                                             float freq_hz);
```

**step_motor.c 实现：**
```c
step_motor_error_t step_motor_set_swing_freq(step_motor_context_t* ctx,
                                             float freq_hz) {
  if (!ctx) {
    return STEP_MOTOR_ERROR_NULL_PTR;
  }
  if (!ctx->initialized) {
    return STEP_MOTOR_ERROR_UNINITIALIZED;
  }
  if (freq_hz <= 0.0f) {
    return STEP_MOTOR_ERROR_INVALID_PARAM;
  }
  
  // 根据新频率计算运动参数
  float half_period_ms = 1000.0f / freq_hz / 2.0f;
  float motion_time_ms = half_period_ms - ctx->config.dwell_time_ms;
  
  if (motion_time_ms <= 0.0f) {
    return STEP_MOTOR_ERROR_INVALID_PARAM;  // 频率过高，驻留时间太长
  }
  
  float motion_time_s = motion_time_ms / 1000.0f;
  float amplitude = ctx->config.swing_amplitude;
  
  float accel = 4.0f * amplitude / (motion_time_s * motion_time_s);
  float max_vel = 2.0f * amplitude / motion_time_s;
  
  // 更新轨迹规划器限制
  step_motor_traj_set_limits(&ctx->traj, max_vel, accel, accel);
  
  return STEP_MOTOR_OK;
}
```

## 使用示例

### 编译时调节（通过宏定义）

```c
// 在 step_motor_fsm.c 中修改宏定义
#define SWING_TARGET_FREQ_HZ    5.0f    // 设置目标频率为 5Hz
```

### 运行时调节（通过函数）

```c
// 初始化
step_motor_context_t* motor = step_motor_get_context();
step_motor_init(motor, NULL);

// 设置摆动频率为 3Hz
step_motor_set_swing_freq(motor, 3.0f);

// 运行
while (1) {
  step_motor_run(motor);
}
```

## 频率范围限制

最大频率受以下因素限制：

1. **驻留时间限制**: `1/(2 * dwell_time_ms)`
   - 20ms驻留 → 最大约 25Hz

2. **电机物理限制**: 取决于电机最大速度和加速度

3. **控制周期限制**: 2000Hz控制频率，每个周期至少更新一次

## 文件变更清单

| 文件 | 变更内容 |
|------|----------|
| `step_motor_fsm.c` | 1. 添加频率相关宏定义<br>2. 修改 `fsm_handler_init()` 应用自动计算参数 |
| `step_motor_traj.h` | 添加 `step_motor_traj_set_limits()` 声明 |
| `step_motor_traj.c` | 实现 `step_motor_traj_set_limits()` 函数 |
| `step_motor.h` | （可选）添加 `step_motor_set_swing_freq()` 声明 |
| `step_motor.c` | （可选）实现 `step_motor_set_swing_freq()` 函数 |

## 推荐频率值

| 应用场景 | 推荐频率 | 说明 |
|----------|----------|------|
| 低速摆动 | 1-2 Hz | 平稳，低噪声 |
| 中速摆动 | 2-5 Hz | 平衡性能 |
| 高速摆动 | 5-10 Hz | 快速响应 |
| 超高速 | >10 Hz | 需减小驻留时间 |
