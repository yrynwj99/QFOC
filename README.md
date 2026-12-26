
# QFOC - 磁场定向控制（FOC）核心库

![GitHub release](https://img.shields.io/github/v/release/yrynwj99/QFOC)
![GitHub stars](https://img.shields.io/github/stars/yrynwj99/QFOC?style=social)
![License](https://img.shields.io/badge/license-MIT-blue)

> 一个轻量级、模块化、易移植的磁场定向控制（FOC）库，
> 提供独立的核心算法、统一的硬件移植接口以及完整的 STM32 案例工程。

![QFOC 宣传主图](./docs/images/zhuye02.png)


## 1 目录

> **?? 注意：遇到问题可联系**

| 平台 | 联系方式 |
|---|---|
| **QQ** | 1440793032（清风） |
| **微信** | QFSTM32（清风嵌入式） |
| **淘宝** | 清风哥FOC |
| **闲鱼** | 清风嵌入式定制 |
| **哔哩哔哩** | 清风嵌入式 |

---



- [项目简介](#2-项目简介)
- [核心特性](#3-核心特性)
- [系统架构](#4-系统架构)
- [目录结构](#5-目录结构)

## 2 项目简介

QFOC 是一个采用 C 语言开发的无刷电机 FOC 控制库，
支持开环 SVPWM、闭环电流控制和闭环速度控制。

项目采用分层架构设计，将核心控制算法与底层硬件驱动分离，
通过统一的 MotorPort 接口实现硬件适配，
便于开发者进行 FOC 学习、二次开发及跨 MCU 平台移植。

## 3 核心特性

- **轻量化设计**：核心算法采用 C 语言实现，无需依赖第三方电机控制库。
- **开环控制**：支持开环 SVPWM、电角频率调节及启动预定位。
- **电流闭环**：支持 D/Q 轴 PI 控制、抗积分饱和及电压矢量限幅。
- **速度闭环**：支持分段 PI 参数插值、自适应测速窗口及快速扰动响应。
- **硬件解耦**：通过 MotorPort 统一管理 PWM、编码器和电流采样接口。
- **实时调试**：支持双缓冲、数据降采样及 UART DMA 传输，兼容 VOFA+ JustFloat 协议。
- **完整案例**：提供基于 STM32F405 和 HAL 库的 Keil 案例工程。

## 4 系统架构

QFOC 采用分层架构设计，主要由应用层、电机控制层、
核心算法层和硬件移植层组成，并提供独立的调试模块。

### 4.1 软件架构

![QFOC 软件分层架构](./docs/images/cxjg01.png)


### 4.2 移植指南图解

![QFOC 移植指南图解](./docs/images/QFOC_cross_platform.png)

### 4.3 模块说明

| 模块 | 所属层级 | 主要功能 |
| :--- | :--- | :--- |
| `motor` | 电机控制层 | 电机启停、转子对齐、角度处理、开环控制及闭环调度 |
| `speed_controller` | 电机控制层 | 速度估算、分段 PI、自适应测速及 Iq 参考值生成 |
| `foc_controller` | 核心算法层 | D/Q 轴电流闭环、抗积分饱和及电压矢量限幅 |
| `foc_math` | 核心算法层 | Clarke、Park、反 Park、PI 及 SVPWM 运算 |
| `foc_config.h` | 公共配置 | 电机极对数、相序方向、电流环周期及对齐参数 |
| `motor_port` | 硬件移植层 | PWM 输出、编码器角度读取、电流读取及延时接口 |
| `as5600` | 底层驱动 | 磁编码器角度采集及更新通知 |
| `current_sense` | 底层驱动 | ADC DMA 采样、零偏校准及相电流计算 |
| `qdebug` | 调试模块 | 数据采集、降采样、双缓冲及 UART DMA 传输 |

## 5 目录结构

本项目采用 **核心算法 + 硬件移植层 + 案例工程** 的目录设计。

```text
QFOC/
├── src/                         # 核心控制与算法模块
│   ├── foc_config.h             # 电机及控制参数配置
│   ├── foc_math.c / .h          # FOC 数学算法及通用 PI
│   ├── foc_controller.c / .h    # D/Q 轴电流环控制器
│   ├── speed_controller.c / .h  # 速度环控制器
│   ├── motor.c / .h             # 电机管理与控制调度
│   └── qdebug.c / .h            # 实时数据调试模块
│
├── port/                        # 硬件抽象与移植层
│   ├── motor_port.c / .h        # 统一硬件接口及平台适配
│   └── STM32F405/               # STM32F405 平台驱动
│       ├── as5600.c / .h        # AS5600 磁编码器驱动
│       └── current_sense.c / .h # 相电流采样与零偏校准
│
├── example/                     # 案例工程
│   └── ST/stm32f405/            # STM32F405 Keil 案例工程
│       ├── App/                 # 应用层任务代码
│       ├── Board/               # 板级支持包
│       ├── Core/                # STM32CubeMX 外设初始化
│       ├── Drivers/             # HAL 库与 CMSIS
│       ├── Middlewares/         # FreeRTOS 内核源码
│       ├── MDK-ARM/             # Keil 工程文件
│       └── QFoc/                # QFOC 核心及移植层源码
│
├── .gitignore                   # Git 忽略配置
└── README.md                    # 项目说明文档
```

