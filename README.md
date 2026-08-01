<div align="center">

# Omni Wheel Chassis

基于 **STM32H723** 与 **DJI M3508 / C620** 的四轮 X 型全向底盘控制工程

![MCU](https://img.shields.io/badge/MCU-STM32H723VGT6-03234B?logo=stmicroelectronics)
![Language](https://img.shields.io/badge/Language-C11-A8B9CC?logo=c)
![Build](https://img.shields.io/badge/Build-CMake%20%2B%20Ninja-064F8C?logo=cmake)
![Framework](https://img.shields.io/badge/Framework-STM32%20HAL-1F6FEB)

</div>

## 项目简介

Omni Wheel Chassis 是一个面向机器人竞赛与移动机器人开发的四轮全向底盘控制工程。项目以 STM32H723VGT6 为主控，通过 FDCAN 驱动四个 DJI M3508 电机，并提供从底盘运动解算到电机闭环控制的一组可复用模块。

工程支持 X 型 45° 安装的四轮全向底盘，包含逆运动学、逆动力学、速度限幅、力矩限幅、PID 控制、功率管理、底盘跟随、小陀螺模式、坡度补偿、阻力补偿和输入策略等功能。

> [!IMPORTANT]
> 当前 `main.c` 默认运行的是四电机速度交替测试：目标角速度在 `2 rad/s` 与 `15 rad/s` 之间切换。全向底盘逆运动学调用已保留在主循环中，但默认被注释。上车测试前请先架空底盘、检查轮序与转向，并根据实际机械参数和电机响应重新整定 PID。

## 主要特性

- 四轮 X 型全向底盘逆运动学与逆动力学解算
- 等比例缩放限幅，保持合成速度或受力方向
- DJI M3508 电机与 C620 电调的 CAN 通信和状态反馈
- 角度、速度、扭矩三种电机控制接口
- 带积分限幅、积分分离等能力的 PID 控制器
- 基础功率估计与 Maclaurin 模型功率控制
- 底盘跟随云台和小陀螺运动模式
- 坡度识别、上坡前馈与运动阻力补偿
- 斜坡规划、滤波、有限状态机、定时器和队列等基础组件
- 键鼠输入到整车状态及底盘目标的策略映射
- STM32CubeMX `.ioc` 配置与 CMake Debug / Release 预设

## 硬件与软件环境

### 硬件

| 项目 | 配置 |
| --- | --- |
| 主控 | STM32H723VGT6，Cortex-M7，LQFP100 |
| 底盘结构 | 四轮 X 型全向底盘，车轮安装角 45° |
| 驱动电机 | DJI M3508 × 4 |
| 电调 | DJI C620 × 4 |
| 电机总线 | FDCAN1，Classic CAN，1 Mbps |
| 电机反馈 ID | `0x201`、`0x202`、`0x203`、`0x204` |
| 调试接口 | SWD；工程内提供 `MicroLink_H7.cfg` |

工程还配置了 FDCAN2、FDCAN3、SPI2、SPI6、UART5、TIM6、TIM7、DMA 和独立看门狗，实际应用时可按外设接线与业务需求启用。

### 开发工具

- CMake 3.22 或更高版本
- Ninja
- Arm GNU Toolchain（`arm-none-eabi-gcc`）
- CLion（可选）
- STM32CubeMX（修改引脚、时钟或外设配置时使用）
- OpenOCD 或调试器配套下载工具

## 软件结构

```text
Omni_Wheel_Chassis/
├── Core/
│   ├── Inc/                    # STM32CubeMX 生成的核心头文件
│   └── Src/                    # 主程序、中断与 HAL 初始化
├── Drivers/
│   ├── CMSIS/                  # CMSIS 与 STM32H7 设备支持
│   └── STM32H7xx_HAL_Driver/   # STM32 HAL 驱动
├── HLY/
│   ├── Inc/                    # 自定义驱动、算法与应用接口
│   └── Src/                    # 自定义模块实现
├── cmake/
│   ├── stm32cubemx/            # CubeMX 源文件与构建配置
│   └── gcc-arm-none-eabi.cmake # Arm GCC 工具链配置
├── CMakeLists.txt
├── CMakePresets.json
├── Omni_Wheel_Chassis.ioc
├── STM32H723XG_FLASH.ld
└── MicroLink_H7.cfg
```

### 自定义模块

| 模块 | 说明 |
| --- | --- |
| `alg_omni_wheel_chassis` | 四轮全向底盘逆运动学、逆动力学与防饱和限幅 |
| `dvc_DJI_M3508` | M3508/C620 初始化、反馈解析、存活检测及闭环控制 |
| `drv_can` | FDCAN 过滤器、收发管理与周期发送 |
| `alg_PID` | 通用 PID 控制器 |
| `alg_power_management` | 电机功率估计和功率衰减控制 |
| `alg_chassis_following` | 底盘跟随云台控制 |
| `alg_spin_top` | 小陀螺模式目标速度计算 |
| `alg_rotation_matrix` | 姿态旋转矩阵与坡度方向计算 |
| `alg_torque_compensation` | 上坡前馈及运动阻力补偿 |
| `alg_slope_constrained_planner` | 目标值斜坡约束 |
| `alg_filter` | Fourier 与 Kalman 滤波 |
| `alg_finite_state_machine` | 通用有限状态机 |
| `app_keyboard_control` | 键鼠输入和整车策略映射 |

## 控制流程

```mermaid
flowchart LR
    A["遥控器 / 键鼠 / 上层控制器"] --> B["目标速度 vx、vy、ω"]
    B --> C["底盘跟随 / 小陀螺 / 斜坡规划"]
    C --> D["四轮全向底盘逆运动学"]
    D --> E["四轮目标角速度"]
    E --> F["M3508 速度 PID"]
    F --> G["FDCAN1 / C620"]
    G --> H["四个 M3508 电机"]
    H --> I["编码器、转速、扭矩、温度反馈"]
    I --> F
```

## 快速开始

### 1. 获取工程

```bash
git clone <repository-url>
cd Omni_Wheel_Chassis
```

### 2. 准备工具链

确认以下程序已加入系统 `PATH`：

```bash
arm-none-eabi-gcc --version
cmake --version
ninja --version
```

### 3. 编译

Debug：

```bash
cmake --preset Debug
cmake --build --preset Debug
```

Release：

```bash
cmake --preset Release
cmake --build --preset Release
```

生成的固件位于：

```text
build/Debug/Omni_Wheel_Chassis.elf
build/Release/Omni_Wheel_Chassis.elf
```

也可以直接使用 CLion 打开工程根目录，选择 `Debug` 或 `Release` CMake Preset 后构建。

### 4. 下载与调试

1. 通过 SWD 连接主控和调试器。
2. 选择对应的 STM32H723 下载算法或 OpenOCD 配置。
3. 将生成的 `.elf` 文件烧录到目标板。
4. 首次通电前架空底盘，并确保急停或断电措施可用。

工程内的 `MicroLink_H7.cfg` 可作为 MicroLink 调试器的 OpenOCD 配置入口；若使用 ST-Link、J-Link 或其他调试器，请替换为相应配置。

## 底盘参数配置

默认参数位于 `Core/Src/main.c`：

```c
Struct_Chassis_Config Omni_Chassis_Config = {
    .r_center  = 0.21f,
    .R         = 0.0625f,
    .max_omega = 45.0f,
    .max_torque = 2.7f
};
```

| 参数 | 含义 | 默认值 |
| --- | --- | --- |
| `r_center` | 机器人中心到车轮中心的距离 | `0.21 m` |
| `R` | 车轮半径 | `0.0625 m` |
| `max_omega` | 单轮允许的最大角速度 | `45 rad/s` |
| `max_torque` | 单轮允许的最大扭矩 | `2.7 N·m` |

请按照实际底盘尺寸、电机减速比、轮胎有效半径与安全裕度修改这些参数。

## 启用全向底盘解算

当前主循环中的逆运动学代码默认被注释。完成硬件检查与 PID 整定后，可使用如下控制链路：

```c
Omni_Target_Velocity.vx = 0.0f;
Omni_Target_Velocity.vy = 1.0f;
Omni_Target_Velocity.omega = 0.0f;

Omni_Wheel_Inverse_Kinematics(
    &Omni_Chassis_Config,
    &Omni_Target_Velocity,
    &Omni_Wheel_Velocity
);

DJI_M3508_Set_Target_Omega(&LF_M3508, Omni_Wheel_Velocity.LF);
DJI_M3508_Set_Target_Omega(&LB_M3508, Omni_Wheel_Velocity.LB);
DJI_M3508_Set_Target_Omega(&RB_M3508, Omni_Wheel_Velocity.RB);
DJI_M3508_Set_Target_Omega(&RF_M3508, Omni_Wheel_Velocity.RF);
```

坐标约定：

- `vx > 0`：向右平移
- `vy > 0`：向前平移
- `omega > 0`：逆时针旋转
- 车轮顺序：`LF` 左前、`LB` 左后、`RB` 右后、`RF` 右前

如果实际运动方向不符，请优先检查电机 ID、轮序、车轮安装方向和电机正负方向，不要直接通过随意修改运动学公式来掩盖接线问题。

## CAN 与电机配置

四个电机默认连接到 FDCAN1：

| 位置 | 变量 | CAN ID |
| --- | --- | --- |
| 左前轮 | `LF_M3508` | `0x201` |
| 左后轮 | `LB_M3508` | `0x202` |
| 右后轮 | `RB_M3508` | `0x203` |
| 右前轮 | `RF_M3508` | `0x204` |

FDCAN1 使用 Classic CAN、1 Mbps，并通过掩码过滤器接收 `0x200` 段的电机反馈。电机闭环和存活检测在 TIM7 周期中断中运行。

## 调试建议

1. 单独测试每个电机，确认 CAN ID 与物理轮位一致。
2. 架空底盘，给定较小目标角速度，确认四轮转向。
3. 观察转速、扭矩和温度反馈是否连续且合理。
4. 从较小的比例增益开始整定 PID，再逐步加入积分或微分项。
5. 确认单轮闭环稳定后，再启用底盘逆运动学。
6. 功率管理、坡度补偿和小陀螺等高级模块应逐项启用并分别验证。

> [!WARNING]
> M3508 电机和全向底盘具有较高瞬时功率。错误的轮序、符号、PID 参数或 CAN 配置可能导致底盘突然运动。调试时请架空车轮、限制电流和目标速度，并准备可靠的急停手段。

## 当前状态

- [x] STM32H723 基础工程与外设初始化
- [x] 四路 M3508 CAN 反馈解析
- [x] 电机速度闭环与在线状态检测
- [x] 全向底盘逆运动学与逆动力学
- [x] 基础功率控制与辅助算法模块
- [ ] 将上层速度指令接入默认主循环
- [ ] 在实车上完成统一 PID 与机械参数标定
- [ ] 增加自动化测试和硬件在环验证

## 许可证

本仓库当前未提供项目级开源许可证。在添加明确的 `LICENSE` 文件前，默认保留全部权利；第三方 CMSIS 与 STM32 HAL 代码遵循各自目录中的许可证。

