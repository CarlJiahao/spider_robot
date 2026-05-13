# STM32 四足蜘蛛机器人技术文档

> **项目版本**: v2.0 (含智能自适应平衡控制)  
> **更新日期**: 2026-04-29  
> **硬件平台**: STM32F103ZE (Cortex-M3, 72MHz)  
> **开发环境**: Keil MDK-ARM v5 + J-Link调试器

---

## 📋 目录

- [1. 项目概述](#1-项目概述)
- [2. 系统架构](#2-系统架构)
- [3. 硬件配置](#3-硬件配置)
- [4. 软件模块](#4-软件模块)
- [5. 核心功能](#5-核心功能)
- [6. API接口说明](#6-api接口说明)
- [7. 最新功能：智能自适应平衡控制](#7-最新功能智能自适应平衡控制)
- [8. 步态与运动控制](#8-步态与运动控制)
- [9. 传感器系统](#9-传感器系统)
- [10. 调试与优化](#10-调试与优化)
- [11. 常见问题](#11-常见问题)
- [12. 扩展建议](#12-扩展建议)

---

## 1. 项目概述

### 1.1 项目简介

本项目是一个基于**STM32F103ZE微控制器**的12自由度四足蜘蛛机器人运动控制系统。系统采用模块化设计，实现了完整的机器人运动控制功能，包括：

- ✅ **逆运动学解算**：从笛卡尔坐标到关节角度的精确转换
- ✅ **多模式步态**：前进、后退、转向、平移等多种运动模式
- ✅ **智能平衡控制**：基于MPU6050和FSR的自适应姿态调节
- ✅ **触地检测**：实时监测每条腿的支撑状态
- ✅ **无线遥控**：HC-05蓝牙模块实现远程操控
- ✅ **状态显示**：OLED实时显示系统信息

### 1.2 技术亮点

| 特性 | 说明 |
|------|------|
| **单腿独立调节** | 每条腿根据姿态误差独立计算调整量，避免对角线耦合 |
| **FSR实时检测** | 已触地的腿进行平衡调整，悬空的腿优先触地 |
| **智能策略判断** | 根据FSR状态自动切换调整模式 |
| **高度记忆步态** | 自适应不同地形，自动记录和调整足端高度 |
| **双缓冲机制** | 期望位置与当前位置分离，运动平滑稳定 |

### 1.3 应用场景

- 🎓 机器人教育与科研
- 🔬 仿生机器人研究
- 💻 嵌入式系统教学
- 🧪 运动控制算法验证
- 🏔️ 复杂地形适应研究

---

## 2. 系统架构

### 2.1 整体架构图

```
┌─────────────────────────────────────────────────┐
│                  应用层 (Application)             │
│  ┌──────────┐  ┌──────────┐  ┌──────────────┐  │
│  │蓝牙遥控  │  │按键控制  │  │自主行走      │  │
│  └────┬─────┘  └────┬─────┘  └──────┬───────┘  │
└───────┼──────────────┼────────────────┼─────────┘
        │              │                │
┌───────▼──────────────▼────────────────▼─────────┐
│              运动控制层 (Motion Control)          │
│  ┌──────────────┐  ┌──────────────────────────┐ │
│  │步态规划引擎  │  │智能平衡控制系统          │ │
│  │- 高度记忆    │  │- Smart_Adaptive_Balance  │ │
│  │- 轨迹插值    │  │- Balance_Control_PID     │ │
│  └──────┬───────┘  └──────────┬───────────────┘ │
└─────────┼─────────────────────┼─────────────────┘
          │                     │
┌─────────▼─────────────────────▼─────────────────┐
│            算法层 (Algorithm Layer)               │
│  ┌──────────────┐  ┌──────────────────────────┐ │
│  │逆运动学解算  │  │PID控制器                 │ │
│  │cartesian_    │  │- Pitch PID               │ │
│  │to_polar()    │  │- Roll PID                │ │
│  └──────┬───────┘  └──────────┬───────────────┘ │
└─────────┼─────────────────────┼─────────────────┘
          │                     │
┌─────────▼─────────────────────▼─────────────────┐
│            驱动层 (Driver Layer)                  │
│  ┌──────┐ ┌──────┐ ┌──────┐ ┌──────┐ ┌──────┐  │
│  │SG90  │ │MPU   │ │FSR   │ │OLED  │ │HC-05 │  │
│  │舵机  │ │6050  │ │传感器│ │显示  │ │蓝牙  │  │
│  └──┬───┘ └──┬───┘ └──┬───┘ └──┬───┘ └──┬───┘  │
└─────┼────────┼────────┼────────┼────────┼──────┘
      │        │        │        │        │
┌─────▼────────▼────────▼────────▼────────▼──────┐
│         硬件抽象层 (HAL - STM32F10x)             │
│  TIM2/TIM3 │ USART1 │ I2C2 │ ADC │ GPIO │ NVIC │
└─────────────────────────────────────────────────┘
```

### 2.2 软件模块结构

```
USER/ (主目录)
├── main.c                          # 主程序入口
├── SYSTEM/                         # 系统底层驱动
│   ├── sys.c/h                     # 系统配置（位带操作、中断控制）
│   ├── delay.c/h                   # 延时函数（SysTick实现）
│   └── usart.c/h                   # 串口通信驱动
├── HARDWARE/                       # 硬件驱动层
│   ├── Robot_trol/                 # ⭐ 机器人运动控制（核心模块）
│   │   ├── robot_trol.c            # 1828行完整实现
│   │   └── robot_trol.h            # API接口声明
│   ├── MPU6050/                    # 姿态传感器
│   │   ├── MPU6050.c               # I2C驱动+互补滤波
│   │   ├── MPU6050.h
│   │   └── MPU6050_Reg.h           # 寄存器定义
│   ├── LU9685/                     # 舵机驱动系统
│   │   ├── pca9685.c               # PCA9685 PWM驱动芯片
│   │   └── sg90.c                  # SG90舵机控制
│   ├── OLED/                       # 显示与ADC
│   │   ├── OLED.c/h                # OLED显示屏驱动
│   │   └── AD.c/h                  # ADC电压检测
│   ├── Bluetooth/                  # 蓝牙通信
│   │   ├── HC05.c/h                # HC-05模块驱动
│   │   └── Serial.c/h              # 串口协议解析
│   ├── KEY/                        # 按键输入
│   │   └── key.c/h
│   └── TIMER/                      # 定时器控制
│       └── timer.c/h
├── CORE/                           # ARM内核文件
│   ├── core_cm3.c                  # Cortex-M3内核支持
│   └── startup_stm32f10x_hd.s      # 启动文件
└── STM32F10x_FWLib/                # 标准外设库
    └── src/                        # 外设驱动源码
```

---

## 3. 硬件配置

### 3.1 主控芯片

| 参数 | 规格 |
|------|------|
| **型号** | STM32F103ZET6 |
| **内核** | ARM Cortex-M3 |
| **主频** | 72 MHz |
| **Flash** | 512 KB |
| **SRAM** | 64 KB |
| **GPIO** | 112个（含复用功能） |
| **定时器** | 8个（TIM1-TIM8） |
| **通信接口** | 3×USART, 2×I2C, 2×SPI, 1×USB |
| **ADC** | 3×12位ADC，16通道 |

### 3.2 执行机构

#### 舵机系统
- **型号**: SG90数字舵机 × 12个
- **扭矩**: 1.6 kg·cm @ 4.8V
- **速度**: 0.12秒/60° @ 4.8V
- **角度范围**: 0-180°
- **驱动方式**: PCA9685（16路PWM，I2C接口）

#### 腿部结构
```
单腿配置：3自由度 (3-DOF)
├── 关节1 (γ): 髋关节前摆 - 绕Z轴旋转（肩部）
├── 关节2 (α): 大腿运动 - 绕Y轴旋转（肘部）
└── 关节3 (β): 小腿屈伸 - 绕X轴旋转（脚部）

整机配置：4腿 × 3自由度 = 12自由度
├── 右前腿 (RF, Leg 0): 舵机 0-2
├── 左前腿 (LF, Leg 2): 舵机 3-5
├── 右后腿 (RH, Leg 1): 舵机 6-8
└── 左后腿 (LH, Leg 3): 舵机 9-11
```

#### 连杆参数
| 参数 | 数值 | 说明 |
|------|------|------|
| `length_a` | 37 mm | 大腿长度 |
| `length_b` | 83 mm | 小腿长度 |
| `length_c` | 23 mm | 胯宽 |
| `front_side` | 70 mm | 正面边长 |
| `broad_side` | 49 mm | 侧面边长 |
| `z_absolute` | -28 mm | Z轴基准高度 |

### 3.3 传感器系统

#### MPU6050六轴传感器
- **类型**: 三轴加速度计 + 三轴陀螺仪
- **通信**: I2C (50kHz)
- **加速度计量程**: ±16g (灵敏度 2048 LSB/g)
- **陀螺仪量程**: ±2000°/s (灵敏度 16.4 LSB/°/s)
- **姿态解算**: 互补滤波算法 (α=0.85, DT=10ms)
- **输出**: Pitch(俯仰角), Roll(横滚角)

#### FSR压力传感器
- **数量**: 4个（每腿1个）
- **类型**: 数字输入（阈值检测）
- **返回值**: 0=触地，非0=悬空
- **用途**: 实时触地检测、自适应步态

#### ADC电压检测
- **通道**: ADC_Channel_0
- **分压比**: 11:1
- **计算公式**: `Voltage = ADC_Value × 11 × 3.3 / 4095`
- **精度**: 0.1V
- **用途**: 电池电量监测

### 3.4 人机交互

#### OLED显示屏
- **类型**: 0.96寸 SSD1306驱动
- **分辨率**: 128×64像素
- **接口**: SPI/I2C
- **显示内容**: 电池电压、姿态角、FSR状态等

#### HC-05蓝牙模块
- **通信**: USART1 (9600bps, 8N1)
- **协议**: 十六进制命令
- **控制模式**: 前进、后退、转向、平移等
- **有效距离**: ~10米

#### 按键输入
- **数量**: 若干（预留扩展）
- **功能**: 本地调试、模式切换

### 3.5 电源系统

| 项目 | 规格 |
|------|------|
| **供电方式** | 7.4V锂电池 (2S) 或 USB 5V |
| **舵机电流** | 单舵机峰值 ~500mA |
| **总电流** | 最大 ~6A (12舵机同时动作) |
| **低压保护** | ADC实时监测，OLED显示 |

---

## 4. 软件模块

### 4.1 主程序流程

```c
int main(void) {
    // 1. 硬件初始化
    OLED_Init();
    delay_init();
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    HC05_Init();
    KEY_Init();
    FSR_Init();
    SG90_Init();
    AD_Init();
    MPU6050_Init();
    TIM3_Int_Init(499, 7199);  // 50ms周期
    TIM2_Init();                // MPU6050姿态解算
    
    // 2. 系统初始化
    PID_Init();                 // PID控制器初始化
    QuadRobot_Init();           // 四足机器人系统初始化
    
    // 3. 主循环
    while(1) {
        // 显示电池电压
        OLED_ShowfloatNum(1, 6, AD_GetValue(ADC_Channel_0)*11*3.3/4095, 1, 1);
        
        // 处理蓝牙命令
        QuadRobot_Process();
        
        // 智能自适应平衡控制（⭐ 最新功能）
        Smart_Adaptive_Balance(Pitch, Roll);
        
        // FSR触地检测
        FSR_Get(0); FSR_Get(1); FSR_Get(2); FSR_Get(3);
        
        // 更新显示
        OLED_all_show();
        delay_ms(50);  // 主循环周期 ~50ms
    }
}
```

### 4.2 定时器配置

| 定时器 | 用途 | 配置 | 中断周期 |
|--------|------|------|----------|
| **TIM2** | MPU6050姿态解算 | - | 10ms |
| **TIM3** | 通用定时任务 | 预分频7199, 重装载499 | 50ms |

### 4.3 中断优先级

```c
NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
// 2位抢占优先级，2位响应优先级
// 范围：抢占 0-3，响应 0-3
```

---

## 5. 核心功能

### 5.1 逆运动学解算

#### 函数原型
```c
void cartesian_to_polar(float *alpha, float *beta, float *gamma, 
                        float x, float y, float z);
```

#### 功能说明
将笛卡尔坐标 (x, y, z) 转换为关节角度 (α, β, γ)：
- **α (alpha)**: 肘部关节角度
- **β (beta)**: 足部关节角度  
- **γ (gamma)**: 肩部关节角度

#### 数学模型
采用几何法求解，包含完整的三角函数运算：
1. 计算足端到髋关节的距离
2. 使用余弦定理求解膝关节角度
3. 使用反正切函数求解髋关节角度
4. 角度范围限制和物理中值校准

### 5.2 舵机控制系统

#### 双缓冲机制
```c
typedef struct {
    float site_now[4][3];      // 每条腿末端的实时坐标
    float site_expect[4][3];   // 每条腿末端的期望坐标
    float temp_speed[4][3];    // 各轴的速度
} service_status_t;
```

#### 工作流程
1. **设置期望位置**: `set_site(leg, x, y, z)`
2. **计算速度**: 根据距离和时间计算temp_speed
3. **逐步更新**: `servos_service()` 每周期更新当前位置
4. **坐标转换**: 笛卡尔 → 极坐标 → 舵机角度
5. **PWM输出**: PCA9685生成控制信号

#### 优势
- ✅ 运动平滑，无突变
- ✅ 支持多腿协同运动
- ✅ 易于实现复杂轨迹

### 5.3 PID控制器

#### 控制器结构
```c
typedef struct {
    float Kp;              // 比例系数
    float Ki;              // 积分系数
    float Kd;              // 微分系数
    float last_error;      // 上次误差
    float integral;        // 积分累积
    float max_integral;    // 积分限幅
} PID_Controller;
```

#### 初始化参数
```c
void PID_Init(void) {
    // Pitch PID
    pitch_pid.Kp = 10.0f;
    pitch_pid.Ki = 0.0f;
    pitch_pid.Kd = 5.0f;
    pitch_pid.max_integral = 50.0f;
    
    // Roll PID
    roll_pid.Kp = 10.0f;
    roll_pid.Ki = 0.0f;
    roll_pid.Kd = 0.0f;
    roll_pid.max_integral = 50.0f;
}
```

#### PID计算公式
```
P = Kp × error
I = Ki × ∫error·dt  (带限幅)
D = Kd × (error - last_error) / dt
Output = P + I + D
```

---

## 6. API接口说明

### 6.1 系统初始化

| 函数 | 功能 | 调用时机 |
|------|------|----------|
| `QuadRobot_Init()` | 四足机器人系统初始化 | main开头 |
| `PID_Init()` | PID控制器初始化 | main开头 |
| `MPU6050_Init()` | MPU6050传感器初始化 | main开头 |
| `FSR_Init()` | FSR压力传感器初始化 | main开头 |
| `SG90_Init()` | 舵机系统初始化 | main开头 |

### 6.2 运动控制

#### 基础运动
```c
// 前进/后退
void step_forward(unsigned int step);
void step_back(unsigned int step);

// 左右平移
void step_left(unsigned int step);
void step_right(unsigned int step);

// 原地转向
void turn_left(unsigned int step);
void turn_right(unsigned int step);
```

#### 高度记忆步态（⭐ 推荐）
```c
// 带FSR触地检测的智能步态
void height_memory_forward(unsigned int step);
void height_memory_left(unsigned int step);
void height_memory_right(unsigned int step);
```

#### 姿态控制
```c
// 站立/坐下
void stand(void);
void sit(void);

// 身体初始化
void b_init(void);

// 初始位到前进准备
void step_start(void);
```

#### 重心调整
```c
void body_left(int i);      // 重心左移 i mm
void body_right(int i);     // 重心右移 i mm
void body_forward(int i);   // 重心前移 i mm
void body_back(int i);      // 重心后移 i mm
void body_up(int i);        // 重心上移 i mm
void body_down(int i);      // 重心下移 i mm
```

### 6.3 平衡控制

#### 三种平衡控制方式

| 函数 | 特点 | 适用场景 |
|------|------|----------|
| `Smart_Adaptive_Balance(Pitch, Roll)` | ⭐ **单腿独立+FSR检测** | **复杂地形（推荐）** |
| `Balance_Control_PID(Pitch, Roll)` | 对角线耦合+PID | 平坦地面 |
| `Balance_Control(Pitch, Roll)` | 简化版比例控制 | 已废弃 |

#### 使用示例
```c
// 在主循环中调用
while(1) {
    MPU6050_GetAngles(&Pitch, &Roll);  // 获取姿态角
    
    // 方式1：智能自适应平衡（推荐）
    Smart_Adaptive_Balance(Pitch, Roll);
    
    // 方式2：传统PID平衡
    // Balance_Control_PID(Pitch, Roll);
    
    delay_ms(50);
}
```

### 6.4 传感器读取

#### MPU6050姿态角
```c
float Pitch, Roll;
MPU6050_GetAngles(&Pitch, &Roll);
// Pitch: 俯仰角（向前为负，向后为正）
// Roll: 横滚角（向左为负，向右为正）
```

#### FSR触地状态
```c
uint8_t is_touching;
is_touching = !FSR_Get(leg_id);  // leg_id: 0-3
// 返回值: 1=触地, 0=悬空
```

#### 电池电压
```c
float voltage;
voltage = AD_GetValue(ADC_Channel_0) * 11 * 3.3 / 4095;
```

### 6.5 辅助函数

```c
// 等待单腿到达目标位置
void wait_reach(int leg);

// 等待所有腿到达目标位置
void wait_all_reach(void);

// 设置腿的期望位置（非阻塞）
void set_site(int leg, float x, float y, float z);

// 判断是否处于站立状态
bool is_stand(void);

// 舵机服务函数（在主循环或定时器中调用）
void servos_service(void);

// 动作命令处理（蓝牙命令解析）
void action_cmd(void);
void servos_cmd(int action_mode, int n_step);
```

---

## 7. 最新功能：智能自适应平衡控制

### 7.1 功能概述

**`Smart_Adaptive_Balance`** 是本项目最新实现的智能平衡控制方案，融合了FSR触地检测和单腿独立调节策略。

#### 核心特性

✅ **单腿独立调节**
- 每条腿根据姿态误差独立计算调整量
- 避免原有对角线耦合方式导致的过度调整
- 更精细的控制，适应复杂地形

✅ **FSR实时检测**
- 已触地的腿：进行PID平衡调整
- 悬空的腿：优先触地，缓慢下降
- 确保机器人始终有稳定支撑

✅ **智能策略判断**
```c
if (is_touching) {
    // 已触地 → 平衡调整
    target_z = current_z + dz[i];
} else {
    // 悬空 → 优先触地
    target_z = current_z - 2.0f;  // 缓慢下降2mm
}
```

### 7.2 工作原理

#### 调整逻辑流程
```
MPU6050姿态数据
    ↓
Pitch + Roll
    ↓
PID控制器计算输出
    ↓
单腿独立调整量计算：
├── 右前(RF): dz[0] = +pitch - roll
├── 左前(LF): dz[2] = +pitch + roll
├── 右后(RH): dz[1] = -pitch - roll
└── 左后(LH): dz[3] = -pitch + roll
    ↓
FSR触地状态检测
    ↓
智能应用调整：
├── 已触地 → 执行平衡调整（限位保护）
└── 悬空 → 缓慢下降加速触地
```

#### 腿编号映射

| 腿编号 | 位置 | Pitch影响 | Roll影响 | 调整公式 |
|--------|------|-----------|----------|----------|
| 0 | 右前 (RF) | +pitch (抵抗前倾) | -roll (抵抗右倾) | `dz[0] = +pitch - roll` |
| 2 | 左前 (LF) | +pitch (抵抗前倾) | +roll (抵抗左倾) | `dz[2] = +pitch + roll` |
| 1 | 右后 (RH) | -pitch (抵抗后倾) | -roll (抵抗右倾) | `dz[1] = -pitch - roll` |
| 3 | 左后 (LH) | -pitch (抵抗后倾) | +roll (抵抗左倾) | `dz[3] = -pitch + roll` |

### 7.3 函数原型

```c
/**
 * @brief  智能自适应平衡控制（融合FSR检测+单腿独立调节）
 * @param  Pitch: 俯仰角（度），向前为负，向后为正
 * @param  Roll: 横滚角（度），向左为负，向右为正
 * @retval 无
 * @note   核心特性：
 *         1. 单腿独立调节，避免对角线耦合
 *         2. 结合FSR实时触地检测
 *         3. 智能判断每条腿的调整策略
 */
void Smart_Adaptive_Balance(float Pitch, float Roll);
```

### 7.4 可调参数

#### 1. 死区范围
```c
if (fabs(Pitch) < 2.0f && fabs(Roll) < 2.0f)
```
- **当前值**: ±2°
- **建议范围**: 1°~5°
- **影响**: 越小越灵敏，越大越稳定

#### 2. 悬空腿下降速度
```c
target_z = current_z - 2.0f;  // 每次下降2mm
```
- **当前值**: 2mm/周期
- **建议范围**: 1~5mm
- **影响**: 越大触地越快，但可能冲击大

#### 3. Z轴限位
```c
if (target_z > -40.0f) target_z = -40.0f;   // 最高限制
if (target_z < -95.0f) target_z = -95.0f;   // 最低限制
```
- **根据实际机械结构调整**

#### 4. 响应速度
```c
move_speed = 8;  // 已触地：快速响应
move_speed = 4;  // 悬空：慢速下降
```

### 7.5 使用示例

```c
#include "robot_trol.h"

float Pitch, Roll;

int main(void) {
    // ... 初始化代码 ...
    
    while(1) {
        // 获取姿态角
        MPU6050_GetAngles(&Pitch, &Roll);
        
        // 使用智能自适应平衡控制
        Smart_Adaptive_Balance(Pitch, Roll);
        
        // 其他任务...
        delay_ms(50);
    }
}
```

### 7.6 与原方案对比

| 特性 | Balance_Control_PID | Smart_Adaptive_Balance |
|------|---------------------|------------------------|
| **调节方式** | 对角线耦合 | 单腿独立 |
| **FSR检测** | ❌ 无 | ✅ 实时检测 |
| **悬空处理** | 统一调整 | 优先触地 |
| **适应性** | 一般地形 | 复杂地形 |
| **稳定性** | 较好 | 更好 |
| **代码改动** | - | 新增函数，不修改原代码 |

---

## 8. 步态与运动控制

### 8.1 步态参数

```c
// 默认位置参数
const float z_default = -80;    // 默认站立高度
const float z_up = -50;         // 抬腿高度
const float z_boot = -28;       // 初始高度

const float x_default = 55;     // X轴默认位置
const float y_default = 55;     // Y轴默认位置

// 步进参数
const float x_step = 40;        // X轴步进距离
const float y_step = 40;        // Y轴步进距离

// 速度参数
float move_speed = 1.4;         // 移动速度
float speed_multiple = 0.2;     // 速度倍数
const float spot_turn_speed = 4;    // 原地转向速度
const float leg_move_speed = 8;     // 腿部移动速度
const float body_move_speed = 3;    // 身体移动速度
```

### 8.2 运动模式

#### 1. 前进 (Forward)
- **函数**: `step_forward(step)` / `height_memory_forward(step)`
- **步态**: 对角线交替迈步
- **顺序**: 右前 → 身体前移 → 左后 → 左前 → 身体前移 → 右后

#### 2. 后退 (Backward)
- **函数**: `step_back(step)`
- **步态**: 前进的反向序列

#### 3. 左转/右转 (Turn Left/Right)
- **函数**: `turn_left(step)` / `turn_right(step)`
- **函数**: `height_memory_left(step)` / `height_memory_right(step)`
- **步态**: 原地旋转，身体不动

#### 4. 左移/右移 (Left/Right)
- **函数**: `step_left(step)` / `step_right(step)`
- **步态**: 横向平移

### 8.3 高度记忆步态原理

#### 工作流程
```
1. 抬腿到安全高度
   Z_target = Z_current + (z_up - z_default)

2. XY平面移动到目标位置

3. ⭐ 下落并触地检测
   Z_target = z_up
   while (FSR_Get(leg)) {  // 悬空则继续下降
       Z_target -= DETECT_STEP;  // 每次下降0.5mm
       set_site(leg, X, Y, Z_target);
       delay_ms(DETECT_DELAY);   // 等待10ms
       
       if (Z_target < Z_MIN_LIMIT) break;  // 安全检查
   }

4. 触地后微调
   Z_target -= SOFT_LANDING_OFFSET;  // 再下降5mm确保稳定

5. 更新记忆高度
   Z_now[leg] = Z_target;
```

#### 优势
- ✅ 自适应不平地面
- ✅ 自动补偿地面高度差
- ✅ 防止踏空或过度压迫

### 8.4 足端轨迹规划

采用**三次样条插值**算法，实现平滑的抬腿-前进-落地动作：

- **抬腿阶段** (0-33%): Z轴抬升至STEP_HEIGHT
- **前进阶段** (33%-66%): X/Y轴前进STEP_LENGTH
- **落地阶段** (66%-100%): Z轴下降回原位

---

## 9. 传感器系统

### 9.1 MPU6050姿态传感器

#### 初始化配置
```c
MPU6050_WriteReg(MPU6050_PWR_MGMT_1, 0x01);  // 唤醒传感器
MPU6050_WriteReg(MPU6050_PWR_MGMT_2, 0x00);
MPU6050_WriteReg(MPU6050_SMPLRT_DIV, 0x09);   // 采样率分频
MPU6050_WriteReg(MPU6050_CONFIG, 0x06);       // 低通滤波
MPU6050_WriteReg(MPU6050_GYRO_CONFIG, 0x18);  // ±2000°/s
MPU6050_WriteReg(MPU6050_ACCEL_CONFIG, 0x18); // ±16g
```

#### 互补滤波算法
```c
// 从加速度计计算姿态角
AccPitch = atan2(AccX_g, AccZ_g) * 180.0f / π;
AccRoll = atan2(AccY_g, AccZ_g) * 180.0f / π;

// 从陀螺仪计算角速度
GyroPitchRate = GyroY_dps;
GyroRollRate = GyroX_dps;

// 互补滤波公式
g_Pitch = α × (g_Pitch + GyroPitchRate × DT) + (1-α) × AccPitch;
g_Roll = α × (g_Roll + GyroRollRate × DT) + (1-α) × AccRoll;

// 参数
α = 0.85   // 滤波系数
DT = 0.01s // 采样周期
```

#### 优势
- ✅ 加速度计：长期稳定，消除漂移
- ✅ 陀螺仪：短期精确，响应快速
- ✅ 互补融合：兼顾稳定性和动态性能

### 9.2 FSR压力传感器

#### 硬件连接
- **类型**: 数字输入（通过比较器或阈值电路）
- **数量**: 4个（每腿1个）
- **引脚**: GPIO输入

#### 软件接口
```c
// 初始化
void FSR_Init(void);

// 读取触地状态
uint8_t FSR_Get(uint8_t leg_id);
// 返回值: 0=触地, 非0=悬空
// leg_id: 0=右前, 2=左前, 1=右后, 3=左后
```

#### 应用场景
1. **高度记忆步态**: 触地检测，自适应地形
2. **智能平衡控制**: 区分已触地和悬空的腿
3. **步态同步**: 确保腿在正确时机落地

### 9.3 ADC电压检测

#### 硬件电路
```
电池(7.4V) → 分压电阻(10:1) → ADC_Channel_0 → STM32
```

#### 软件接口
```c
// 读取原始ADC值
uint16_t adc_value = AD_GetValue(ADC_Channel_0);

// 转换为实际电压
float voltage = adc_value * 11 * 3.3 / 4095;

// 显示
OLED_ShowfloatNum(1, 6, voltage, 1, 1);
```

#### 低压保护建议
```c
if (voltage < 6.5f) {
    // 警告：电量不足
    OLED_ShowString(2, 1, "LOW BAT!");
    // 可选：自动停止运动
}
```

---

## 10. 调试与优化

### 10.1 PID参数整定

#### 整定步骤

**Step 1: 初始化Ki=0, Kd=0**
```c
pitch_pid.Kp = 5.0f;   // 从较小值开始
pitch_pid.Ki = 0.0f;
pitch_pid.Kd = 0.0f;
```

**Step 2: 调整Kp**
- 逐渐增大Kp，直到出现轻微振荡
- 然后减小到振荡消失的70%
- 典型范围: 5.0 ~ 15.0

**Step 3: 调整Kd**
- 逐渐增大Kd，抑制超调和振荡
- 不要过大，否则会引起高频抖动
- 典型范围: 2.0 ~ 8.0

**Step 4: 调整Ki（可选）**
- 如果存在稳态误差，适当增加Ki
- 注意积分饱和问题
- 典型范围: 0.0 ~ 2.0

#### 常见问题及解决

| 现象 | 原因 | 解决方法 |
|------|------|----------|
| 振荡 | Kp过大 | 减小Kp |
| 响应慢 | Kp过小 | 增大Kp |
| 超调大 | Kd过小 | 增大Kd |
| 高频抖动 | Kd过大 | 减小Kd |
| 稳态误差 | Ki过小 | 增大Ki |
| 积分饱和 | Ki过大 | 减小Ki或增大max_integral |

### 10.2 平衡控制调试

#### 调试技巧

**1. 添加可视化调试信息**
```c
void Smart_Adaptive_Balance(float Pitch, float Roll) {
    // ... 原有代码 ...
    
    // 调试显示
    OLED_ShowNum(3, 1, FSR_Get(0), 1);  // FSR状态
    OLED_ShowNum(3, 3, FSR_Get(1), 1);
    OLED_ShowNum(3, 5, FSR_Get(2), 1);
    OLED_ShowNum(3, 7, FSR_Get(3), 1);
    
    OLED_ShowfloatNum(4, 1, dz[0], 1, 1);  // 调整量
    OLED_ShowfloatNum(4, 5, dz[1], 1, 1);
}
```

**2. 临时切换到原有方式对比**
```c
// 测试新方案
Smart_Adaptive_Balance(Pitch, Roll);

// 对比旧方案
// Balance_Control_PID(Pitch, Roll);
```

**3. 单独测试每条腿**
```c
// 注释掉其他腿，只测试一条
for (i = 0; i < 4; i++) {
    if (i != 0) continue;  // 只测试腿0
    // ... 调整代码 ...
}
```

### 10.3 步态调试

#### 参数调整

**1. 调整步高和步长**
```c
// 在robot_trol.c中修改
const float z_up = -50;      // 抬腿高度（越小越高）
const float x_step = 40;     // 步长
const float y_step = 40;     // 步宽
```

**2. 调整速度**
```c
float move_speed = 1.4;          // 整体速度
float speed_multiple = 0.2;      // 速度倍数
const float leg_move_speed = 8;  // 腿部速度
```

**3. 调整触地检测参数**
```c
const float DETECT_STEP = 0.5f;       // 每次下降步长
const uint16_t DETECT_DELAY = 10;     // 检测延迟(ms)
const float SOFT_LANDING_OFFSET = 5.0f; // 触地微调量
const float Z_MIN_LIMIT = -95.0f;     // 最小高度限制
```

### 10.4 性能优化

#### 1. 减少浮点运算
```c
// 优化前
float result = a * b / c;

// 优化后（如果可能）
float result = a * (1.0f / c) * b;
```

#### 2. 使用查表法
对于常用的三角函数值，可以预先计算并存入数组。

#### 3. 优化中断服务
```c
// 中断中只做最少的工作
void TIM2_IRQHandler(void) {
    if (TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET) {
        // 只设置标志位
        mpu6050_update_flag = 1;
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
    }
}

// 在主循环中处理
if (mpu6050_update_flag) {
    MPU6050_GetAngles(&Pitch, &Roll);
    mpu6050_update_flag = 0;
}
```

---

## 11. 常见问题

### 11.1 硬件问题

#### Q1: 舵机抖动严重
**原因**:
- 电源电流不足
- PWM信号干扰
- 机械结构松动

**解决**:
1. 检查电源是否能提供足够电流（≥6A）
2. 添加电容滤波（1000μF电解电容）
3. 检查PCA9685接线
4. 紧固机械结构

#### Q2: MPU6050读数异常
**原因**:
- I2C通信故障
- 传感器未正确初始化
- 电磁干扰

**解决**:
1. 检查I2C上拉电阻（4.7kΩ）
2. 确认MPU6050_Init()成功执行
3. 远离电机和电源线
4. 使用`MPU6050_GetID()`验证通信

#### Q3: FSR检测不准确
**原因**:
- 阈值设置不当
- 传感器安装位置不对
- 机械结构影响

**解决**:
1. 调整比较器阈值
2. 确保FSR安装在足端正下方
3. 检查是否有机械干涉

### 11.2 软件问题

#### Q4: 机器人无法站立
**原因**:
- 舵机中值未校准
- 逆运动学参数错误
- 坐标系定义不一致

**解决**:
1. 重新校准每个舵机的物理中值
2. 检查`length_a`, `length_b`等参数
3. 验证坐标系方向（右手定则）

#### Q5: 平衡控制振荡
**原因**:
- PID参数不合适
- 采样周期不匹配
- 死区设置过小

**解决**:
1. 重新整定PID参数
2. 确认DT与实际循环周期一致
3. 增大死区范围（如±3°）

#### Q6: 步态不协调
**原因**:
- 时序问题
- 速度参数不匹配
- 等待函数未正确执行

**解决**:
1. 检查`wait_all_reach()`是否正确阻塞
2. 调整各阶段的速度参数
3. 增加适当的delay_ms()

### 11.3 通信问题

#### Q7: 蓝牙连接失败
**原因**:
- 波特率不匹配
- 接线错误
- 模块未配对

**解决**:
1. 确认HC-05波特率为9600
2. 检查TX/RX交叉连接
3. 重新配对蓝牙设备

#### Q8: OLED不显示
**原因**:
- 初始化失败
- 接线错误
- 地址冲突

**解决**:
1. 检查OLED_Init()返回值
2. 确认SPI/I2C接线正确
3. 验证器件地址

---

## 12. 扩展建议

### 12.1 传感器扩展

#### IMU升级
- **建议**: 使用BNO055或MPU9250
- **优势**: 内置传感器融合，直接输出欧拉角
- **接口**: I2C兼容

#### 距离传感器
- **建议**: HC-SR04超声波或VL53L0X激光
- **用途**: 避障、地形测绘
- **接口**: GPIO或I2C

#### 电流检测
- **建议**: INA219电流传感器
- **用途**: 实时监控舵机电流，过载保护
- **接口**: I2C

### 12.2 功能扩展

#### 视觉导航
- **硬件**: OpenMV或ESP32-CAM
- **功能**: 颜色追踪、二维码识别、SLAM
- **通信**: UART或WiFi

#### 语音控制
- **硬件**: LD3320语音识别模块
- **功能**: 语音指令控制
- **接口**: UART

#### 自主充电
- **硬件**: 充电触点+红外引导
- **功能**: 低电量自动返回充电站
- **算法**: 红外信标追踪

### 12.3 算法优化

#### 强化学习步态
- **框架**: TensorFlow Lite for Microcontrollers
- **目标**: 自主学习最优步态
- **挑战**: 资源受限，需要量化压缩

#### 模型预测控制(MPC)
- **优势**: 考虑未来状态，更优控制
- **应用**: 复杂地形适应、动态平衡
- **难度**: 计算量大，需要优化

#### 全身控制(WBC)
- **概念**: 同时优化所有关节
- **优势**: 更高效、更稳定
- **应用**: 高速奔跑、跳跃

### 12.4 结构改进

#### 轻量化
- **材料**: 碳纤维、3D打印(PLA/PETG)
- **目标**: 降低重量，提高续航
- **注意**: 保持结构强度

#### 模块化设计
- **思路**: 腿部模块可快速更换
- **优势**: 便于维修和升级
- **接口**: 标准化电气和机械接口

#### 防水防尘
- **等级**: IP54或以上
- **方法**: 密封圈、灌封胶
- **应用**: 户外探索

---

## 附录

### A. 蓝牙命令协议

| 命令码 | 功能 | 参数 |
|--------|------|------|
| 0x01 | 前进 | step数 |
| 0x05 | 后退 | step数 |
| 0x07 | 左平移 | step数 |
| 0x03 | 右平移 | step数 |
| 0x08 | 左转 | step数 |
| 0x02 | 右转 | step数 |
| 0x10 | 身体初始化 | - |
| 0x11 | 坐下 | - |
| 0x12 | 站立 | - |
| 0x20 | 前进准备 | - |
| 0x21 | 高度记忆前进 | step数 |
| 0x22 | 高度记忆左转 | step数 |
| 0x23 | 高度记忆右转 | step数 |

### B. 关键常量定义

```c
// 机器人尺寸
const float length_a = 37;      // 大腿长度(mm)
const float length_b = 83;      // 小腿长度(mm)
const float length_c = 23;      // 胯宽(mm)

// 位置参数
const float z_default = -80;    // 默认站立高度
const float z_up = -50;         // 抬腿高度
const float x_default = 55;     // X默认位置
const float y_default = 55;     // Y默认位置

// 步进参数
const float x_step = 40;        // X步进距离
const float y_step = 40;        // Y步进距离

// 触地检测
const float DETECT_STEP = 0.5f;           // 下降步长
const uint16_t DETECT_DELAY = 10;         // 检测延迟(ms)
const float SOFT_LANDING_OFFSET = 5.0f;   // 触地微调
const float Z_MIN_LIMIT = -95.0f;         // 最小高度

// PID参数
const float PID_KP = 10.0f;
const float PID_KI = 0.0f;
const float PID_KD = 5.0f;
const float PID_MAX_INTEGRAL = 50.0f;
```

### C. 参考文献

1. STM32F103 Reference Manual
2. MPU6050 Register Map and Descriptions
3. PCA9685 16-channel 12-bit PWM Fm+ I2C-bus LED controller
4. "Introduction to Autonomous Mobile Robots" - Roland Siegwart
5. "Modern Robotics: Mechanics, Planning, and Control" - Kevin M. Lynch

### D. 版本历史

| 版本 | 日期 | 更新内容 |
|------|------|----------|
| v1.0 | 2026-03-09 | 初始版本，基本运动控制 |
| v1.5 | 2026-03-15 | 添加PID平衡控制 |
| v2.0 | 2026-04-29 | 智能自适应平衡控制(Smart_Adaptive_Balance) |

---

## 联系方式

如有问题或建议，欢迎交流！

**项目维护**: AI代码助手  
**最后更新**: 2026-04-29

---

**© 2026 STM32四足机器人项目. All rights reserved.**
