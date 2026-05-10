# 步进电机状态机重构计划 - 使用通用FSM库

## 目标
将现有的自定义状态机实现迁移到使用 `/home/fubingyan/桌面/test_flie/fsm.c` 通用有限状态机框架。

## 通用FSM库特性分析

### 核心API
- `fsm_init()` - 初始化状态机上下文
- `fsm_register_handler()` - 注册状态处理器函数
- `fsm_add_transition()` - 添加状态转换规则（支持条件判断）
- `fsm_step()` - 执行状态机单步
- `fsm_request_transition()` - 请求强制状态转换
- `fsm_set_callbacks()` - 设置进入/退出回调
- `fsm_set_state_names()` - 设置调试状态名称

### 关键特性
1. **邻接矩阵转换验证** - O(1)查询转换是否有效
2. **状态处理器模式** - 每个状态对应一个处理函数，返回下一个状态
3. **条件转换** - 支持带条件的转换规则
4. **进入/退出回调** - 状态切换时自动触发
5. **用户数据指针** - 支持上下文数据传递

## 重构实施计划

### 阶段1: 更新头文件 (step_motor.h)
**任务**: 修改状态枚举和主控制结构体以适配FSM库

**具体变更**:
1. 保留 `MotorState_t` 枚举（INIT, SWING_FWD, DWELL_SAMPLE_FWD, SWING_REV, DWELL_SAMPLE_REV, SHIFT_CENTER）
2. 修改 `StepMotorCtrl_t` 结构体：
   - 添加 `fsm_context_t fsm_ctx` 成员
   - 移除 `state` 字段（由FSM库管理）
   - 保留其他业务数据（center_angle, target_center, mech_angle, elec_angle等）
3. 添加FSM库头文件引用

### 阶段2: 创建状态处理器函数 (step_motor_fsm.c)
**任务**: 为每个状态实现FSM处理器函数

**处理器函数签名**:
```c
fsm_state_t state_handler_INIT(fsm_context_t *ctx);
fsm_state_t state_handler_SWING_FWD(fsm_context_t *ctx);
fsm_state_t state_handler_DWELL_SAMPLE_FWD(fsm_context_t *ctx);
fsm_state_t state_handler_SWING_REV(fsm_context_t *ctx);
fsm_state_t state_handler_DWELL_SAMPLE_REV(fsm_context_t *ctx);
fsm_state_t state_handler_SHIFT_CENTER(fsm_context_t *ctx);
```

**处理器逻辑**:
1. 通过 `fsm_get_user_data(ctx)` 获取 `StepMotorCtrl_t*`
2. 执行状态业务逻辑
3. 返回下一个状态（或当前状态以保持）

### 阶段3: 定义状态转换规则 (step_motor_fsm.c)
**任务**: 使用 `fsm_add_transition()` 定义所有合法转换

**转换矩阵**:
| 从状态 | 到状态 | 条件 |
|--------|--------|------|
| INIT | SWING_FWD | 无条件 |
| SWING_FWD | DWELL_SAMPLE_FWD | 轨迹完成 |
| DWELL_SAMPLE_FWD | SWING_REV | 延时完成 |
| SWING_REV | DWELL_SAMPLE_REV | 轨迹完成 |
| DWELL_SAMPLE_REV | SWING_FWD | 延时完成 |
| * | SHIFT_CENTER | 中心切换请求 |
| SHIFT_CENTER | SWING_FWD | 切换完成 |

### 阶段4: 实现状态进入/退出回调 (可选)
**任务**: 利用FSM库的回调机制处理状态切换时的通用逻辑

**回调函数**:
- `on_entry()` - 状态进入时重置相关计数器
- `on_exit()` - 状态退出时保存状态

### 阶段5: 重构主控制逻辑 (step_motor.c & step_motor_fsm.c)
**任务**: 更新初始化、运行和ISR函数

**StepMotor_Init() 变更**:
1. 调用 `fsm_init(&g_motor.fsm_ctx, STATE_INIT, &g_motor)`
2. 注册所有状态处理器
3. 添加所有转换规则
4. 可选：设置回调和状态名称

**StepMotor_Run() 变更**:
1. 调用 `fsm_step(&g_motor.fsm_ctx)` 替代原FSM更新逻辑

**StepMotor_TimerISR() 变更**:
- 保持不变（继续更新轨迹和PWM）

### 阶段6: 删除旧代码
**任务**: 清理不再使用的代码

**删除内容**:
1. 原 `step_motor_fsm.c` 中的 switch-case 实现
2. 原 `handle_dwell_sample()` 静态函数（逻辑移至处理器）

## 文件变更清单

| 文件 | 操作 | 说明 |
|------|------|------|
| step_motor.h | 修改 | 添加fsm_ctx成员，移除state字段 |
| step_motor_fsm.h | 修改 | 更新函数声明 |
| step_motor_fsm.c | 重写 | 使用FSM库实现状态机 |
| step_motor.c | 修改 | 更新初始化和运行函数 |

## 关键代码示例

### 状态处理器实现
```c
fsm_state_t state_handler_SWING_FWD(fsm_context_t *ctx) {
    StepMotorCtrl_t *motor = (StepMotorCtrl_t*)fsm_get_user_data(ctx);
    
    if (!motor->traj.is_running) {
        float displacement = SWING_AMPLITUDE + motor->comp_accum;
        traj_planner_set_target(&motor->traj, displacement);
        motor->comp_accum = 0.0f;
    } else {
        bool finished = traj_planner_update(&motor->traj, CONTROL_PERIOD_S);
        if (finished) {
            return STATE_DWELL_SAMPLE_FWD;  // 请求转换
        }
    }
    return STATE_SWING_FWD;  // 保持当前状态
}
```

### 初始化流程
```c
void StepMotor_Init(void) {
    // 初始化业务数据...
    
    // 初始化FSM
    fsm_init(&g_motor.fsm_ctx, STATE_INIT, &g_motor);
    
    // 注册处理器
    fsm_register_handler(&g_motor.fsm_ctx, STATE_INIT, state_handler_INIT);
    fsm_register_handler(&g_motor.fsm_ctx, STATE_SWING_FWD, state_handler_SWING_FWD);
    // ... 其他状态
    
    // 添加转换规则
    fsm_add_transition(&g_motor.fsm_ctx, STATE_INIT, STATE_SWING_FWD, NULL);
    fsm_add_transition(&g_motor.fsm_ctx, STATE_SWING_FWD, STATE_DWELL_SAMPLE_FWD, NULL);
    // ... 其他转换
}
```

## 优势
1. **标准化** - 使用经过验证的通用FSM框架
2. **可维护性** - 状态逻辑更清晰，转换规则集中管理
3. **调试支持** - 利用FSM库的调试功能（状态名称、转换日志）
4. **可扩展性** - 易于添加新状态和转换
