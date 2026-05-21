# ZEZG 小车 🛻

基于 **STM32F103C8Tx** 的智能小车，参加安世（中国）杯完成**循迹行驶**和**无线充电**任务。

## 硬件平台

| 项目 | 说明 |
|------|------|
| 主控 | STM32F103C8T6 |
| 电机驱动 | TIM3 CH1/CH2, TIM4 CH3, TIM3 CH4 (PWM) |
| 循迹传感器 | 5路数字灰度传感器 (GPIOA Pin 0-4) |
| 无线充电 | ADC1 采样检测 |
| 开发环境 | STM32CubeMX + CMake |

> 针脚配置详见 [STM32CubeMX 工程文件](preset.ioc)，在 STM32CubeMX 中打开即可查看完整引脚分配。PCB 引脚布局参考 [misc/pin.png](misc/pin.png)。

## 代码说明

本项目仅保留两版核心代码（即比赛提交时的 `Core/Src/main.c`），归档在 [`src/`](src/) 目录下：

### 初赛 — `main_1st.c`

初赛采用**纯内圈循迹**策略。

- **状态机**: `TRACKING → CHARGING → LEAVING_STATION → TRACKING`
- **控制**: PID (PD) 控制，Kp=15.0, Kd=40.0
- **充电检测**: ADC 过采样 + 滑动窗口斜率检测（初赛没有为充电桩设置视觉提示）
- **防停优化**: Kick-start 机制防止电机从零启动卡死

### 决赛 — `main_2nd.c`

决赛改用**带左右贴边优先级的循迹策略**。

- **状态机**: `START_CHARGE → EXIT_STATION → FOLLOWING → RECHARGING → ...`
- **贴边优先级**: 区分左右赛道半圈，岔路自动切换贴边方向
- **充电策略**: 开局充电 60s，之后的充电每次 25s
- **控制**: PID (PD)，Kp=6.0, Kd=25.0

当前 `Core/Src/main.c` 即为决赛版本。

## 项目结构

```
├── src/                    # ← 归档的核心代码
│   ├── main_1st.c          #   初赛代码
│   └── main_2nd.c          #   决赛代码
├── Core/                   # STM32CubeMX 生成代码
│   └── Src/
│       └── main.c          # 当前编译入口（决赛版）
├── Drivers/                # HAL 底层驱动
├── misc/                   # 含比赛文档与地图
│   └── pin.png             # 针脚配置示意图
├── preset.ioc              # STM32CubeMX 配置文件
├── CMakeLists.txt          # 构建配置
└── README.md
```

> 本文档由 Deepseek V4 协助编写