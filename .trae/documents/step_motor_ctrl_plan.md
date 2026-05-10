# 步进电机控制软件架构设计计划

## 项目概述
基于MCU的步进电机开环微步细分驱动系统，采用"开环微步电压驱动 + 零速点离散位置补偿"策略。

## 硬件规格
- **电机**: 50极对步进电机，机械角:电角度 = 1:50
- **驱动**: 2个H桥，4路PWM控制A、B两相电压，无电流环
- **传感器**: 单圈绝对值编码器，输出范围[-PI, PI]，高速有噪声
- **控制周期**: 2kHz定时器中断

## 核心需求
1. 常规动作：±PI/6 范围内往复摆动（总行程PI/3）
2. 动态切向：可随时改变摆动中心，>180度用最短路径
3. 全程防失步：所有位移经S型/梯形加减速规划
4. 离散误差补偿：零速点采样，20ms驻留，死区过滤，误差叠加到下一次行程

## 实施计划

### 阶段1: 宏定义与数据结构 (文件: step_motor.h)
**任务**: 创建头文件，定义所有常量和数据结构

**具体内容**:
1. 定义PI常量、极对数(50)、PWM最大占空比
2. 定义系统主状态机枚举：
   - INIT: 初始化状态
   - SWING_FWD: 正向摆动
   - DWELL_SAMPLE_FWD: 正向驻留采样
   - SWING_REV: 反向摆动
   - DWELL_SAMPLE_REV: 反向驻留采样
   - SHIFT_CENTER: 切换中心点
3. 定义轨迹规划器结构体（目标位移、当前位置、速度、加速度等）
4. 定义系统全局状态结构体

### 阶段2: 数学与辅助函数 (文件: step_motor_math.c)
**任务**: 实现角度处理工具函数

**具体内容**:
1. `normalize_angle(float angle)`: 将角度归一化到[-PI, PI]
2. `get_shortest_path(float target, float current)`: 计算两角度最短差值
   - 考虑角度环绕问题
   - 返回值在[-PI, PI]之间

### 阶段3: 开环微步驱动器 (文件: step_motor_driver.c)
**任务**: 实现PWM驱动输出

**具体内容**:
1. 正弦 lookup table 或 sin/cos 计算
2. `microstep_driver_update(float theta_elec)`: 
   - 输入电气角度
   - 计算A、B相占空比：PWM_A = sin(theta_elec), PWM_B = cos(theta_elec)
   - 调用抽象接口 `Set_PWM_Duty(PWM_A, PWM_B)`

### 阶段4: 运动轨迹生成器 (文件: step_motor_traj.c)
**任务**: 实现梯形加减速规划器

**具体内容**:
1. 定义轨迹规划器结构体：
   - 目标位移、起始位置
   - 最大速度、加速度、减速度
   - 当前状态（加速/匀速/减速）
   - 当前位置、速度
2. `traj_planner_init()`: 初始化规划器
3. `traj_planner_set_target(float displacement)`: 设置目标位移
4. `traj_planner_update()`: 每个控制周期调用
   - 根据当前状态计算新速度
   - 更新位置
   - 返回是否到达目标

### 阶段5: 主控制状态机 (文件: step_motor_fsm.c)
**任务**: 实现核心控制逻辑

**具体内容**:
1. **定时器中断 `Timer_ISR()`**:
   - 调用轨迹生成器更新
   - 机械角度 × 50 → 电气角度
   - 调用微步驱动器
   - 确保theta_elec连续无跳变

2. **主循环状态机 `Main_FSM()`**:
   - **INIT**: 系统初始化，进入SWING_FWD
   - **SWING_FWD**: 
     - 设置目标位移为 +PI/6 + 误差补偿
     - 轨迹完成后进入DWELL_SAMPLE_FWD
   - **DWELL_SAMPLE_FWD**:
     - 延时20ms（40个控制周期）
     - 读取编码器 `HAL_Read_Encoder()`
     - 计算误差，死区过滤（<0.5度忽略）
     - 误差 × K_COMP(0.5) 保存
     - 进入SWING_REV
   - **SWING_REV**:
     - 设置目标位移为 -PI/6 - 误差补偿
     - 轨迹完成后进入DWELL_SAMPLE_REV
   - **DWELL_SAMPLE_REV**:
     - 延时20ms
     - 读取编码器
     - 计算误差
     - 进入SWING_FWD
   - **SHIFT_CENTER**:
     - 处理中心点切换请求
     - 使用最短路径计算目标
     - 完成后恢复正常摆动

### 阶段6: 抽象硬件接口 (文件: step_motor_hal.h)
**任务**: 定义硬件抽象层接口

**具体内容**:
1. `Set_PWM_Duty(float duty_a, float duty_b)`: 设置PWM占空比
2. `HAL_Read_Encoder(void)`: 读取编码器角度
3. `HAL_GetTick(void)`: 获取系统tick

### 阶段7: 整合与入口 (文件: step_motor.c)
**任务**: 整合所有模块，提供统一接口

**具体内容**:
1. `StepMotor_Init()`: 系统初始化
2. `StepMotor_SetCenter(float new_center)`: 设置新中心点
3. `StepMotor_Run()`: 主循环调用

## 状态机流转图

```
                    ┌─────────────┐
                    │    INIT     │
                    └──────┬──────┘
                           │
                           ▼
              ┌────────────────────────┐
              │      SWING_FWD         │◄─────────────────────────┐
              │  (目标: +PI/6 + 补偿)   │                          │
              └───────────┬────────────┘                          │
                          │ 轨迹完成                               │
                          ▼                                        │
              ┌────────────────────────┐                          │
              │   DWELL_SAMPLE_FWD     │                          │
              │   (驻留20ms + 采样)     │                          │
              └───────────┬────────────┘                          │
                          │ 延时完成                               │
                          ▼                                        │
              ┌────────────────────────┐                          │
              │      SWING_REV         │                          │
              │  (目标: -PI/6 - 补偿)   │                          │
              └───────────┬────────────┘                          │
                          │ 轨迹完成                               │
                          ▼                                        │
              ┌────────────────────────┐                          │
              │   DWELL_SAMPLE_REV     │                          │
              │   (驻留20ms + 采样)     │                          │
              └───────────┬────────────┘                          │
                          │ 延时完成                               │
                          └──────────────────────────────────────┘

              ┌────────────────────────┐
              │     SHIFT_CENTER       │◄── 外部指令
              │   (最短路径切换中心)    │
              └────────────────────────┘
```

## 文件结构
```
/home/fubingyan/桌面/test_flie/
├── step_motor.h          # 头文件、宏定义、数据结构
├── step_motor_math.c     # 数学工具函数
├── step_motor_math.h
├── step_motor_driver.c   # 微步驱动器
├── step_motor_driver.h
├── step_motor_traj.c     # 轨迹规划器
├── step_motor_traj.h
├── step_motor_fsm.c      # 主状态机
├── step_motor_fsm.h
├── step_motor_hal.h      # 硬件抽象接口
└── step_motor.c          # 整合入口
```

## 关键算法说明

### 1. 最短路径计算
```c
// 计算目标与当前角度的最短差值
// 处理角度环绕：例如从 170° 到 -170°，最短路径是 20° 而非 -340°
float get_shortest_path(float target, float current) {
    float diff = target - current;
    // 归一化到 [-PI, PI]
    while (diff > PI) diff -= 2*PI;
    while (diff < -PI) diff += 2*PI;
    return diff;
}
```

### 2. 离散误差补偿
```c
// 在零速点（DWELL状态）执行：
// 1. 延时20ms消除机械震荡
// 2. 读取编码器实际位置
// 3. 计算误差 = 理论位置 - 实际位置
// 4. 死区过滤：if (fabs(error) < 0.5°) error = 0
// 5. 补偿值 = error * K_COMP (如0.5)
// 6. 将补偿值叠加到下一次相反方向行程的目标中
```

### 3. 轨迹规划器
```c
// 梯形加减速：
// - 加速段：速度 += accel * dt
// - 匀速段：速度保持 max_vel
// - 减速段：速度 -= decel * dt
// 每个周期更新位置：position += velocity * dt
```

## 风险控制
1. **角度连续性**: 电气角度theta_elec必须通过积分计算，不能直接从机械角度映射，避免跳变
2. **误差累积**: 补偿系数K_COMP < 1，避免过补偿导致振荡
3. **死区过滤**: 消除编码器噪声导致的无效补偿
4. **最短路径**: 中心点切换时使用归一化算法，避免>180度旋转
