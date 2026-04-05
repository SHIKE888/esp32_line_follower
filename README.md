# ESP32S3循迹小车详细处理流程图

> 说明：下面流程图对应当前 `esp32_line_follower.ino` 的主逻辑，包含初始化、循迹外环、速度内环、参数自学习、EEPROM持久化、OLED显示与PSRAM分支。

## 项目详细描述

本项目是一个基于 ESP32-S3 的双轮差速循迹小车控制系统，核心目标是在黑线轨道场景下保持稳定、快速且可恢复的自主行驶。程序采用“线路外环 + 轮速内环”的级联控制结构：

- 外环根据巡线误差计算转向修正，决定左右轮目标速度差。
- 内环分别对左右轮进行速度闭环，确保目标速度能被电机真实跟踪。
- 丢线时自动切换到重捕策略，尽可能在短时间内回到轨道。

系统在运行过程中会持续做三件关键工作：

- 实时感知：通过巡线传感器与编码器获取线路位置和轮速状态。
- 自适应优化：在线微调部分控制参数与速度前馈，改善不同电池电量、地面摩擦下的表现。
- 状态持久化：将稳定参数按节流策略写入 EEPROM，掉电后可快速恢复到可用状态。

## 硬件与软件协同要点

- 主控：ESP32-S3，负责控制计算、外设驱动和状态管理。
- 电机驱动：使用 MCPWM 输出占空比，配合方向引脚实现双向驱动。
- 编码器测速：通过 PCNT 获取轮速脉冲，形成速度反馈闭环。
- 显示：OLED（U8g2）用于显示运行状态、参数页和调节结果。
- 存储：EEPROM 保存 PID、速度参数及稳定快照，减少每次上电重新整定成本。
- 内存优化：检测 PSRAM 后启用更大的历史缓存窗口，用于误差/速度平滑与统计；不可用时自动回退到内部 RAM。

## 控制目标与设计取舍

- 目标1：优先保证“不断线”，即使暂时丢线也要具备重捕能力。
- 目标2：在稳定可控前提下提高弯道与直道通行效率。
- 目标3：降低长期维护成本，通过自学习与持久化减轻人工反复调参。

为兼顾上述目标，程序在多个位置加入保护与约束机制：

- 输出限幅，避免瞬时过大控制量导致抖动或打滑。
- 方向切换死区，减少换向时电流冲击与机械冲击。
- 参数保存节流，避免频繁写入造成 EEPROM 过度磨损。
- 重捕阶段分级，由“轻干预”逐步过渡到“强搜索”，平衡恢复速度与稳定性。

```mermaid
flowchart TD
    A[上电复位] --> B[setup开始]

    B --> C[EEPROM.begin]
    C --> D[initPsramWorkspace]
    D --> D1{psramFound?}
    D1 -- 否 --> D2[使用内部RAM缓存]
    D1 -- 是 --> D3[申请PSRAM工作区]
    D3 --> D4{申请成功?}
    D4 -- 否 --> D2
    D4 -- 是 --> D5[绑定PSRAM缓存并置标志]

    D2 --> E[Wire.begin + u8g2.begin]
    D5 --> E

    E --> F[配置IN1/IN2引脚]
    F --> G[配置MCPWM GPIO与定时器]
    G --> H[setMotorPwm 0]
    H --> I[配置PCNT双通道四倍频]

    I --> J[loadPidFromEeprom]
    J --> K[loadSpeedParamsFromEeprom]
    K --> L[detectSensorPolarity]
    L --> M[初始化计时戳]
    M --> N[进入loop]

    %% 主循环门控
    N --> O{达到LOOP_DT?}
    O -- 否 --> N
    O -- 是 --> P[计算dt并更新时间戳]

    %% 采样与估计
    P --> Q[updateWheelSpeed]
    Q --> Q1{PSRAM可用?}
    Q1 -- 是 --> Q2[写入速度历史并平均滤波]
    Q1 -- 否 --> Q3[直接使用当前速度]
    Q2 --> R[readLinePosition]
    Q3 --> R

    R --> R1{PSRAM可用?}
    R1 -- 是 --> R2[写入误差历史并短窗平滑]
    R1 -- 否 --> R3[直接使用当前误差]
    R2 --> S{onLine?}
    R3 --> S

    %% 丢线分支
    S -- 否 --> T[丢线处理]
    T --> T1[wasOnLine=false]
    T1 --> T2[lapsNoLine++]
    T2 --> T3[积分衰减 + ff清零]
    T3 --> T4[applyLostLineRecovery]
    T4 --> T5{阶段判定}
    T5 -->|阶段0| T6[HOLD: 轻微保持方向]
    T5 -->|阶段1| T7[SCAN1: 温和扫线]
    T5 -->|阶段2| T8[SCAN2: 激进摆扫 + 定时翻转]
    T6 --> U[进入速度内环]
    T7 --> U
    T8 --> U

    %% 在轨分支
    S -- 是 --> V[在轨处理]
    V --> V1[recovered判定并清零丢线计数]
    V1 --> V2[更新line积分与导数]
    V2 --> V3[computeFeedforward]
    V3 --> V4{刚重捕?}
    V4 -- 是 --> V5[软化积分与前馈]
    V4 -- 否 --> V6[保持]
    V5 --> V7[computeDynamicBaseSpeed]
    V6 --> V7

    V7 --> V8[外环输出pidOut并限幅]
    V8 --> V9[生成左右目标速度]
    V9 --> V10[adaptivePidUpdate]
    V10 --> V11[savePidToEeprom节流保存]
    V11 --> V12[saveStableSnapshotIfNeeded]
    V12 --> V13[saveSpeedToEeprom节流保存]
    V13 --> V14[saveSpeedStableSnapshotIfNeeded]
    V14 --> U

    %% 速度内环 + 电机执行
    U[速度内环执行] --> U1[speedLoopOne左轮]
    U1 --> U2[speedLoopOne右轮]
    U2 --> U3[setMotorPwm]
    U3 --> U4[motorWriteOne 左右]
    U4 --> U5{方向切换?}
    U5 -- 是 --> U6[插入DIR_SWITCH_DEADTIME]
    U5 -- 否 --> U7[直接输出占空比]
    U6 --> U8[MCPWM占空比更新]
    U7 --> U8

    U8 --> W[updateSpeedFeedforwardId 左右]
    W --> X[updateSpeedLoopAdaptive]
    X --> Y[lastErr更新]

    %% 显示分支
    Y --> Z{达到显示刷新周期?}
    Z -- 否 --> N
    Z -- 是 --> Z1{达到页面切换周期?}
    Z1 -- 是 --> Z2[uiPage轮播]
    Z1 -- 否 --> Z3[保持当前页面]
    Z2 --> Z4[drawMainUI]
    Z3 --> Z4
    Z4 --> Z5[顶部栏 + 运行页/参数页绘制]
    Z5 --> Z6[u8g2.sendBuffer]
    Z6 --> N
```

## 模块拆分视图

- 初始化层：硬件外设、参数恢复、传感器极性识别。
- 感知层：编码器测速、循迹状态计算、误差平滑。
- 决策层：在轨控制与丢线重捕策略切换。
- 控制层：外环（线路）到内环（轮速）级联控制。
- 执行层：MCPWM输出 + 方向切换死区保护。
- 自学习层：速度前馈在线辨识与PI微调。
- 持久化层：PID/速度参数双快照与CRC校验。
- 显示层：U8g2多页面UI与状态可视化。

## 关键时序

- 控制周期：`LOOP_DT_MS`（默认10ms）。
- 显示刷新周期：约80ms。
- UI轮播周期：约1600ms。
- 参数保存：变化后延迟 + 最小间隔双重节流，减少EEPROM写入磨损。
