# 队伍工程_RM 底盘板固件

STM32F407IGHx 底盘控制板固件（Keil MDK + FreeRTOS/CMSIS-OS），负责底盘运动控制、拨弹盘供弹、超电管理、与云台板的 CAN 板间通信。

## 硬件拓扑

### CAN 总线（两路均为 1 Mbps：APB1 42MHz ÷ 3 ÷ 14tq）

| 总线 | 挂载设备 |
|---|---|
| **CAN1（板间共享总线）** | 云台板链路（0x300 遥控转发 / 0x666 通信 / 0x667 底盘数据 / 0x777 速度）、超级电容（0x051 收 / 0x061 发）、DM4310 yaw 反馈（0x12） |
| **CAN2（底盘电机专线）** | 4×M3508 底盘电机（0x200 控制 / 0x201~0x204 反馈）、拨弹盘 M2006（0x1FF 控制 / 0x205 反馈） |

### 关键帧协议

- **0x300**（云台→底盘，200Hz）：遥控转发帧，`data[0..1]=ch2, [2..3]=ch3, [4]=s1, [5]=seq, [6]=key, [7]=s2`
- **0x667**（底盘→云台，500Hz）：底盘转速反馈，Q16.16 定点格式，`data[4..5]` 整数部分、`data[6..7]` 小数部分（1/65536 RPM），供云台小陀螺前馈使用
- **0x061 / 0x051**（100Hz）：超电控制与状态回包

## 代码架构

```
application/        任务层（FreeRTOS 任务）
├── ChassisTask.c       底盘控制主任务（1kHz）：电机电流输出、0x667发送、超电控制
├── ChassisModeTask.c   底盘模式解算：全向移动坐标变换、云台跟随、小陀螺
├── ModeChoose_Task.c   模式选择（s1 拨杆）
├── TriggerTask.c       拨弹盘控制（1kHz 状态机）
├── ZeroCheckTask.c     编码器回绕处理（ZeroCheck，连续角度累计）
├── INS_task.c          陀螺仪解算
├── Referee / PCReceive / PidTuner / VOFA_Task(UART1_Test.c)
bsp/                底层驱动（CAN 过滤器、UART、DWT 等）
modules/            模块层
├── motor/DJmotor/      CAN_receive：DJI 电机反馈解析与 CAN 发送
├── motor/DM_can/       DM 电机 MIT 控制
├── supercap/           超电通信
└── remote/             遥控数据
Algorithm/          算法层（PID、FIR 低通、四元数解算等）
referee/            裁判系统协议
```

## 运行逻辑

### 任务一览（`Src/freertos.c` 注册）

| 任务 | 周期 | 职责 |
|---|---|---|
| Chassis_Task | 1ms | 3508 电流输出（0x200）、0x667 转速帧发送（500Hz）、超电控制（100Hz） |
| ChassisMode_Task | - | 遥控输入 → 坐标变换 → 各轮速度给定；跟随/小陀螺模式解算 |
| ModeChoose_Task | - | s1 拨杆切底盘模式（上/中/下） |
| TriggerTask | 1ms | 拨弹盘状态机 |
| VOFA_Task | 3ms | VOFA+ JustFloat 18 通道波形（UART6 DMA） |
| Referee_Task | - | 裁判系统（`bsp_uart.h` 中 `USE_PID_TUNER` 可切换为 PID 调参链路） |

### 底盘运动学（ChassisModeTask.c）

- 云台-底盘相对角：`theta = -(gimbal.Yaw.Motor - Infantry.Yaw_init) / 360 × 2π`
  - `Yaw_init`（`main.c`，当前 283.5°）= 云台正对车头时 DM4310 的角度，标定方法：车头对正后读 `gimbal.Yaw.Motor` 写入
- 全向移动坐标变换：`X = cos·raw_x + sin·raw_y; Y = -sin·raw_x + cos·raw_y`
- 步兵实车使用四个全向轮。安装方位、车头基准和轮号对应关系以接线图与实车标定为准。

### 拨弹盘控制（TriggerTask.c）

M2006 电机，总减速比 36×2.5，一圈 9 发（`TRIGGER_BULLETS_PER_REV`）。

**双层状态机**：

- 触发状态（s2 拨杆，上1/中3/下2）：
  - 下拨一下回中 → **单发**（位置环走一个弹位，中途松手也会打完）
  - 按住超过 1000ms（`TRIGGER_HOLD_MS`）→ **连发**（到位后自动推进下一个弹位，踏步式）
  - 回中 → 停止
- 推进状态：
  - FEEDING 供弹中 → 到位（误差 < 2200 ecd）停止/推进下一步
  - 卡弹（电流 > 2000 且转速 < 1000 持续 100ms）→ **REVERSING 反转一个弹位** → 恢复原目标重试；反转也卡住 200ms 则放弃本次
- 保护：遥控数据 500ms 未更新强制停止

### VOFA+ 观测通道（18 通道，UART6）

| 通道 | 内容 |
|---|---|
| 0/1 | 拨弹电机实际转速 / 速度环给定 |
| 2/3 | 反馈电流 / 输出电流指令 |
| 4/5/6 | 累计角度 / 目标角度 / 位置误差 |
| 7/12 | 触发状态（0空闲 1单发 2连发）/ 推进状态（0到位 1供弹 2反转） |
| 8 | s2 拨杆值（1/3/2） |
| 9/10 | 原始编码器值 / 电机温度 |
| 11/13 | 拨盘输出轴角度（0~360°）/ 相邻采样角度差 |

## 底盘电控文档

- 整车电控软件技术手册（最终交付版）（本地档案）：跨战队开发与调试流程、步兵 C 板案例，以及新 AI 对话启动模板。

- [底盘电控技术手册（AI 协作版）](RM机甲大师电控底盘从入门到完善技术文档.md)：原理、项目结构、停机延迟排查、公开代码参考与调试路线。
- [底盘控制代码审查与遥控停机延迟分析](底盘控制代码审查与遥控停机延迟分析.md)：当前固件逐文件审查、停机链路证据和待实测项。

## 构建

```bash
"UV4.exe" -b MDK-ARM/chassis_task.uvprojx -t chassis_task -o build.log
```

注意：工程内大部分 C 文件为 GBK 编码，外部工具编辑需用 GBK 读写、保持 LF 换行、新增内容尽量纯 ASCII（见 AGENTS.md）。

## 配套工程

云台板固件在独立分支 `gimbal`（云台工程目录）。板间 CAN 协议（0x300/0x666/0x667/0x777）修改时需两侧同步更新烧录。
