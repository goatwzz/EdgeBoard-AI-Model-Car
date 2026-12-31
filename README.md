# EdgeBoard 人工智能模型组 · 视觉智能车

全国大学生智能汽车竞赛 · 华东交通大学 Genesis 起源智能车队

[B 站实车演示](https://www.bilibili.com/video/BV184bVzVEv7/) · [四段实车录像](https://github.com/goatwzz/EdgeBoard-AI-Model-Car/releases/tag/v1.0.0) · [硬件方案与 PCB](hardware/) · [原理图下载](hardware/schematics.zip)

百度 EdgeBoard 负责视觉感知与路径决策，英飞凌 TC264D 负责底盘控制。项目将传统赛道边线识别与 YOLOv3 目标检测结合，用于处理环岛、十字路口、坡道及停车等场景。

[![点击观看智能车实车演示](docs/media/run-2.jpg)](https://www.bilibili.com/video/BV184bVzVEv7/)

## 两届竞赛与个人分工

2024、2025 年连续获得全国大学生智能汽车竞赛华东赛区二等奖。王子铮担任车队队长，负责赛季任务分工、软硬件联调与实车测试，参与主控和电机驱动板设计、TC264D 外设驱动、视觉处理与运动控制开发。

本仓库收录 EdgeBoard 端 C++ 工程、推理模型、相机标定数据及硬件设计资料。TC264D 底盘固件未包含在本次发布中。

## 从相机图像到控制指令

```mermaid
flowchart TD
    A[相机采集与畸变校正] --> B[赛道图像队列]
    A --> C[目标检测队列]
    B --> D[二值化、边线跟踪与角点提取]
    C --> E[YOLOv3 MobileNet V1 推理]
    D --> F[场景决策与路径修正]
    E -->|最近一次检测结果| F
    F --> G[中线拟合与转向误差计算]
    F --> H[按场景选择速度]
    G --> I[串口组帧]
    H --> I
    I -->|115200 baud| J[TC264D 底盘]
```

两路队列各保留一帧。推理较慢时，控制线程仍可处理新图像，代价是目标框与当前赛道图像可能来自不同帧。调试误识别时，应同时检查检测延迟和场景切换条件。

| 阅读入口 | 重点 |
| --- | --- |
| [主程序](src/app/icar.cpp) | 采集、推理与控制线程，场景优先级，串口下发 |
| [赛道识别](src/app/recognition/) | 边线跟踪、环岛与十字路口处理 |
| [目标与场景](src/app/detection/) | 斑马线、充电区、坡道、餐饮区、临时停车区及避障 |
| [运动控制](src/app/motion.cpp) · [参数](src/config/config.json) | 场景速度、检测阈值、功能开关 |
| [串口接口](src/include/uart.hpp) · [组帧测试](tests/control_frame_test.cpp) | 速度与转向误差编码、校验和、字节序 |
| [工具](src/tool/) · [标定数据](res/calibration/) · [模型](res/model/) | 图像采集、相机标定、视频转换与部署资源 |

## 构建与验证

普通电脑安装 CMake 和 C++17 编译器后，可独立验证控制帧。

```sh
cmake -S . -B build-host -DSMARTCAR_EDGEBOARD=OFF
cmake --build build-host --config Release
ctest --test-dir build-host -C Release --output-on-failure
```

EdgeBoard 端需要 Linux、OpenCV、pkg-config、GLib、LibSerial、PPNC 和 ONNX Runtime。先阅读[部署与通信说明](docs/engineering.md)，再从仓库根目录编译。

```sh
cmake -S . -B build
cmake --build build -j2
```

第三方示例、库与模型的使用说明见[来源说明](THIRD_PARTY.md)。
