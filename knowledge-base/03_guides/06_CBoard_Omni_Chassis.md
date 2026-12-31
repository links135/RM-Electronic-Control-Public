# 06　CBoard Omni Chassis

[总目录](../README.md) · 源码根目录（本地档案） · 整车手册（本地档案） · [原仓库](https://github.com/BAOXI11/CBoard_Omni_Chassis)

**全向轮 回中 一阶滤波 刹车**

版本 main · Git depth=1 · 22db4c26cf8051c424849d283a3e5ede65ad06f3  
父仓库 207 个文件，LFS 指针 0 个。许可证初筛为 GPL-3.0-or-later。LICENSE（本地档案）

## 阅读顺序

- application/chassis_task.c（本地档案） · L412 · `chassis_rc_to_control_vector`
- application/chassis_task.c（本地档案） · L457 · `chassis_cmd_slow_set_vx.out = 0`
- application/chassis_task.c（本地档案） · L572 · `omni_inverse`
- application/chassis_task.c（本地档案） · L144 · `chassis_motor_current_for_send`

行号按本地快照从 1 起算，可能定位到调用点或声明。先看上下文、条件编译和实际调用关系。

## 源码观察

遥控平移经一阶滤波，特定回中分支直接清滤波输出。反馈侧用 motor_direction 构造逻辑轮速并正解，目标侧用 omni_inverse，发送前还有电流限制。

## 步兵 C 板适配建议

沿本队 0x300、模式、四轮目标、PID、0x200 比对实际链路。先找是否存在同类滤波记忆，再决定是否清状态。平移滤波清零不等于旋转制动。

## 离线验证设计

离线输入阶跃回中、带平移退档和快速重新起步。分别比较滤波输出、目标归零、轮速过零和电流方向。目标已零时优先检查制动环及地面运动。

以上是源码静态核读与建议用例。未运行完整上游工程或在 C 板验证。先保留原始输入、初值、时间单位、端口对应和基线输出，明确由谁批准误差容限，不满足时撤销候选方案。

## 断网复算单

从知识库根目录执行。先通过下列命令查实际文件，再按行区间核实分支。命中注释或声明时继续追踪定义与调用者。

    python -I -X utf8 tools/search.py --code chassis_cmd_slow_set_vx --id 06 --path "02_sources/06_CBoard_Omni_Chassis/application/chassis_task.c" --context 3 --json

1. **读实现**　chassis_task.c（本地档案），行 451-465,570-573,589-607。检查通道量、死区比较符、滤波器 out、逻辑轮速和发送前符号。RAW 分支和正常速度闭环必须分开追踪。
2. **构造输入**　先确认 X 死区半宽 D 为正，给非零旧 out，依次测试 0、D−ε、D、D+ε，保持 Y 非零。
3. **验收与异常定位**　严格不等式使前两例进入清零，恰等于 D 不通过该分支。区分清零和滤波自然衰减。若 Y 同时归零，检查通道或共享状态。
4. **回到本队**　打开 本地对照文件（本地档案），核对实际目标、单位、调用时机和编译开关。把观测值、基线、候选值和失配原因填入[记录单](../04_reference/offline.md)。对照文件只作定位，未必实现同一算法。

上面的输入是分析用例，预期来自分支推演，不是实车数据。若对照失败，保留原始输入和旧版本，停止迁移并定位最早偏离的一步。

## 对应手册

- 03. 调电机与 PID 改进

- 离线 chassis_task.c（本地档案） · [上游](https://github.com/BAOXI11/CBoard_Omni_Chassis/blob/main/application/chassis_task.c)

## 依赖边界

未发现 .gitmodules。

逐文件清单（本地档案） · [版本与来源](../05_index/projects.json)
