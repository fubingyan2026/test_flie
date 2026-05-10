# 步进电机控制代码重构计划 - 遵循 MODULE_CODING_GUIDE 规范

## 目标
按照 `/home/fubingyan/桌面/test_flie/MODULE_CODING_GUIDE.md` 编码规范，重构步进电机控制模块（除 fsm.c/h 库之外的所有文件）。

## 编码规范关键要求

### 1. 文件结构
- 头文件：标准模板，包含 `__cplusplus` 保护
- 源文件：标准文件头注释 + 代码组织顺序（Includes → Private constants → Private variables → Private prototypes → Exported functions → Private functions）

### 2. 命名规范
- 模块前缀：`step_motor_`
- 类型定义：前缀 + 蛇形命名 + `_t` 后缀
- 枚举值：大写蛇形，模块前缀开头，第一个值为 `OK = 0`
- 函数：公共函数用模块前缀，私有静态函数用功能描述
- 变量：局部小写蛇形，全局/静态加 `s_` 前缀

### 3. 类型设计
- 配置结构体：`step_motor_config_t`，包含所有配置参数
- 上下文结构体：`step_motor_context_t`，嵌套配置结构体，包含运行时状态
- 错误码枚举：`step_motor_error_t`

### 4. 代码格式
- 2空格缩进
- 大括号不换行
- 单行不超过100字符
- 所有公共API使用中文注释

### 5. 错误处理
- 参数检查（空指针、未初始化、无效参数）
- 未使用参数用 `(void)` 标记
- 动态分配内存必须初始化为零

## 重构范围

需要重构的文件：
1. `step_motor.h` - 主头文件
2. `step_motor.c` - 主实现文件
3. `step_motor_math.h` - 数学工具头文件
4. `step_motor_math.c` - 数学工具实现
5. `step_motor_driver.h` - 驱动器头文件
6. `step_motor_driver.c` - 驱动器实现
7. `step_motor_traj.h` - 轨迹规划头文件
8. `step_motor_traj.c` - 轨迹规划实现
9. `step_motor_fsm.h` - 状态机头文件
10. `step_motor_fsm.c` - 状态机实现
11. `step_motor_hal.h` - 硬件抽象头文件

## 重构实施计划

### 阶段1: 重构 step_motor_hal.h
**任务**: 规范硬件抽象接口

**变更内容**:
1. 添加标准文件头
2. 函数添加 `step_motor_` 前缀
3. 使用中文注释

```c
// 变更前
float HAL_Read_Encoder(void);
void Set_PWM_Duty(float duty_a, float duty_b);
uint32_t HAL_GetTick(void);

// 变更后
float step_motor_hal_read_encoder(void);
void step_motor_hal_set_pwm_duty(float duty_a, float duty_b);
uint32_t step_motor_hal_get_tick(void);
```

### 阶段2: 重构 step_motor_math.h/c
**任务**: 规范数学工具模块

**变更内容**:
1. 添加标准文件头
2. 函数添加 `step_motor_math_` 前缀
3. 使用中文注释
4. 2空格缩进

```c
// step_motor_math.h
float step_motor_math_normalize_angle(float angle);
float step_motor_math_get_shortest_path(float target, float current);
```

### 阶段3: 重构 step_motor_driver.h/c
**任务**: 规范驱动器模块

**变更内容**:
1. 添加标准文件头
2. 函数添加 `step_motor_driver_` 前缀
3. 使用中文注释
4. 2空格缩进

```c
// step_motor_driver.h
void step_motor_driver_update(float theta_elec);
```

### 阶段4: 重构 step_motor_traj.h/c
**任务**: 规范轨迹规划模块

**变更内容**:
1. 添加标准文件头
2. 类型添加 `step_motor_traj_` 前缀
3. 函数添加 `step_motor_traj_` 前缀
4. 使用中文注释
5. 2空格缩进
6. 错误码枚举

```c
// 类型定义
typedef enum {
  STEP_MOTOR_TRAJ_OK = 0,
  STEP_MOTOR_TRAJ_ERROR_NULL_PTR,
} step_motor_traj_error_t;

typedef enum {
  STEP_MOTOR_TRAJ_PHASE_IDLE,
  STEP_MOTOR_TRAJ_PHASE_ACCEL,
  STEP_MOTOR_TRAJ_PHASE_CRUISE,
  STEP_MOTOR_TRAJ_PHASE_DECEL,
} step_motor_traj_phase_t;

typedef struct {
  float target_disp;
  float start_pos;
  float current_pos;
  float current_vel;
  float max_vel;
  float accel;
  float decel;
  step_motor_traj_phase_t phase;
  bool is_running;
} step_motor_traj_context_t;

// 函数声明
step_motor_traj_error_t step_motor_traj_init(step_motor_traj_context_t* ctx);
step_motor_traj_error_t step_motor_traj_set_target(
    step_motor_traj_context_t* ctx, float displacement);
bool step_motor_traj_update(step_motor_traj_context_t* ctx, float dt);
```

### 阶段5: 重构 step_motor_fsm.h/c
**任务**: 规范状态机模块

**变更内容**:
1. 添加标准文件头
2. 函数添加 `step_motor_` 前缀
3. 使用中文注释
4. 2空格缩进
5. 状态处理器函数改为静态私有

```c
// 公共函数
void step_motor_fsm_init(void);
void step_motor_fsm_update(void);
```

### 阶段6: 重构 step_motor.h/c（主模块）
**任务**: 规范主控制模块

**变更内容**:
1. 添加标准文件头
2. 创建配置结构体
3. 创建上下文结构体（嵌套配置）
4. 创建错误码枚举
5. 函数添加 `step_motor_` 前缀
6. 使用中文注释
7. 2空格缩进
8. 添加参数检查

```c
// step_motor.h

typedef enum {
  STEP_MOTOR_OK = 0,
  STEP_MOTOR_ERROR_NULL_PTR,
  STEP_MOTOR_ERROR_UNINITIALIZED,
} step_motor_error_t;

typedef struct {
  float center_angle;
  float swing_amplitude;
  uint32_t control_freq_hz;
  uint32_t dwell_time_ms;
  float dead_zone_rad;
  float k_comp;
} step_motor_config_t;

typedef struct step_motor_context step_motor_context_t;

struct step_motor_context {
  step_motor_config_t config;
  
  fsm_context_t fsm_ctx;
  float target_center;
  float mech_angle;
  float elec_angle;
  float last_error;
  float comp_accum;
  uint32_t dwell_counter;
  bool center_shift_req;
  bool initialized;
  step_motor_traj_context_t traj;
};

step_motor_error_t step_motor_init(step_motor_context_t* ctx,
                                   const step_motor_config_t* config);
void step_motor_deinit(step_motor_context_t* ctx);
bool step_motor_is_initialized(const step_motor_context_t* ctx);
step_motor_error_t step_motor_set_center(step_motor_context_t* ctx,
                                         float new_center);
void step_motor_run(step_motor_context_t* ctx);
void step_motor_timer_isr(step_motor_context_t* ctx);
```

## 文件依赖关系

```
step_motor_hal.h
    ↓
step_motor_math.h → step_motor_math.c
    ↓
step_motor_driver.h → step_motor_driver.c
    ↓
step_motor_traj.h → step_motor_traj.c
    ↓
fsm.h
    ↓
step_motor_fsm.h → step_motor_fsm.c
    ↓
step_motor.h → step_motor.c
```

## 重构顺序

1. **step_motor_hal.h** - 最底层，无依赖
2. **step_motor_math.h/c** - 依赖 hal
3. **step_motor_driver.h/c** - 依赖 hal
4. **step_motor_traj.h/c** - 独立模块
5. **step_motor_fsm.h/c** - 依赖 fsm.h, traj, math
6. **step_motor.h/c** - 顶层，依赖所有其他模块

## 关键变更点总结

| 项目 | 变更前 | 变更后 |
|------|--------|--------|
| 缩进 | 4空格 | 2空格 |
| 大括号 | 换行 | 不换行 |
| 函数前缀 | 无/不一致 | `step_motor_` |
| 类型后缀 | 部分有 `_t` | 全部有 `_t` |
| 错误码 | 无 | 完整枚举 |
| 配置结构体 | 无 | `step_motor_config_t` |
| 上下文结构体 | 直接定义 | 前向声明 + 嵌套配置 |
| 注释 | 部分中文 | 全部中文 |
| 参数检查 | 无 | 完整检查 |
