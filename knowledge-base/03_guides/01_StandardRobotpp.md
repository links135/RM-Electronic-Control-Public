# 01　北极熊 StandardRobot++

[总目录](../README.md) · 源码根目录（本地档案） · 整车手册（本地档案） · [原仓库](https://gitee.com/SMBU-POLARBEAR/StandardRobotpp)

**全向轮 坐标转换 小陀螺 退档**

版本 master · Git depth=1 · 2722e0d2daba6113c86544d0c6d7918672669601  
父仓库 461 个文件，LFS 指针 0 个。许可证初筛为 MIT。LICENSE（本地档案）

## 阅读顺序

- application/chassis/chassis_omni.c（本地档案） · L86 · `ChassisSetMode`
- application/chassis/chassis_omni.c（本地档案） · L152 · `ChassisReference`
- application/chassis/chassis_omni.c（本地档案） · L322 · `ChassisConsole`
- application/chassis/chassis_omni.c（本地档案） · L356 · `ChassisSendCmd`

行号按本地快照从 1 起算，可能定位到调用点或声明。先看上下文、条件编译和实际调用关系。

## 源码观察

先选模式，再生成参考速度。跟随使用 yaw_delta 旋转平移向量，旋转档另给 wz。ChassisConsole 将 ±vx、±vy 除以 √2，与 -L·wz 合成，再除轮半径、乘减速比，送各轮速度环。

## 步兵 C 板适配建议

对照 application/ChassisTask.c 的 ChassisWheelSpeedSet。用表格为每个物理轮注明下标、安装方向、单位和减速比。检查本队速度量是否已缩放，不能重复除轮半径。

## 离线验证设计

分别输入单位 X、Y、W，再输入全零。按映射核对四轮符号和重构速度。退档保留平移时仅移除旋转分量，检查跟随误差有没有重新产生 W。

以上是源码静态核读与建议用例。未运行完整上游工程或在 C 板验证。先保留原始输入、初值、时间单位、端口对应和基线输出，明确由谁批准误差容限，不满足时撤销候选方案。

## 断网复算单

从知识库根目录执行。先通过下列命令查实际文件，再按行区间核实分支。命中注释或声明时继续追踪定义与调用者。

    python -I -X utf8 tools/search.py --code ChassisSetMode --id 01 --path "02_sources/01_StandardRobotpp/application/chassis/chassis_omni.c" --context 3 --json

1. **读实现**　chassis_omni.c（本地档案），行 86-107,152-164,322-336。模式写入与逆解之间要核对锁定、跟随及旋转标志的优先级。记录 mode、spin_flag、shift_flag、yaw_delta 和四个 set，区分按下沿与保持。
2. **构造输入**　设 yaw_delta=0，vx=1，vy=wz=0，轮半径与减速比均取 1 作归一化。再切到 LOCK。
3. **验收与异常定位**　按该数组下标先得到 [-0.7071,-0.7071,0.7071,0.7071]，锁定分支三项参考归零。若仅转向错误，先查减速比和编码器符号，禁止靠改 PID 修正。
4. **回到本队**　打开 本地对照文件（本地档案），核对实际目标、单位、调用时机和编译开关。把观测值、基线、候选值和失配原因填入[记录单](../04_reference/offline.md)。对照文件只作定位，未必实现同一算法。

上面的输入是分析用例，预期来自分支推演，不是实车数据。若对照失败，保留原始输入和旧版本，停止迁移并定位最早偏离的一步。

## 对应手册

- 10. 高关注开源项目对照与复用方法
- 14. 从零设计电控软件：可直接复用的接口约定

- 离线 framework.md（本地档案） · [上游](https://gitee.com/SMBU-POLARBEAR/StandardRobotpp/blob/master/doc/framework.md)

## 依赖边界

未发现 .gitmodules。

逐文件清单（本地档案） · [版本与来源](../05_index/projects.json)
