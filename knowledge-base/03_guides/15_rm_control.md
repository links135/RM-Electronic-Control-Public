# 15　rm_control

[总目录](../README.md) · 源码根目录（本地档案） · 整车手册（本地档案） · [原仓库](https://github.com/rm-controls/rm_control)

**Gazebo 延迟注入 仿真接口**

版本 master · Git depth=1 · 7d279003362887c979bef3aceec339e5e5d778ca  
父仓库 295 个文件，LFS 指针 0 个。许可证初筛为 BSD-3-Clause。LICENSE（本地档案）

## 阅读顺序

- rm_gazebo/src/rm_robot_hw_sim.cpp（本地档案） · L44 · `RmRobotHWSim::initSim`
- rm_gazebo/src/rm_robot_hw_sim.cpp（本地档案） · L75 · `RmRobotHWSim::readSim`
- rm_gazebo/src/rm_robot_hw_sim.cpp（本地档案） · L117 · `RmRobotHWSim::writeSim`

行号按本地快照从 1 起算，可能定位到调用点或声明。先看上下文、条件编译和实际调用关系。

## 源码观察

读仿真状态与写命令分开。写端按关节维护带时间戳的命令队列，按延迟窗口淘汰旧项并取队尾命令，能模拟命令路径滞后。

## 步兵 C 板适配建议

仅移植到 PC 回放器。建立相同时间基准的指令、轮速、输出三路表，分别在输入端加延迟和在响应端加惯性。不要在真实底盘任务插入延时。

## 离线验证设计

相同输入比较零延迟、固定延迟、纯惯性。前者的目标归零时刻应随注入延迟平移，惯性模型只延后轮速衰减。记录采样间隔导致的量化误差。

以上是源码静态核读与建议用例。未运行完整上游工程或在 C 板验证。先保留原始输入、初值、时间单位、端口对应和基线输出，明确由谁批准误差容限，不满足时撤销候选方案。

## 断网复算单

从知识库根目录执行。先通过下列命令查实际文件，再按行区间核实分支。命中注释或声明时继续追踪定义与调用者。

    python -I -X utf8 tools/search.py --code cmdBuffer_ --id 15 --path "02_sources/15_rm_control/rm_gazebo/src/rm_robot_hw_sim.cpp" --context 3 --json

1. **读实现**　rm_robot_hw_sim.cpp（本地档案），行 117-143。writeSim 维护按时间递减的命令队列，比较过期条件是否严格小于当前时间。还要检查已有 joint command 对写入的影响。
2. **构造输入**　初始化完成后以毫秒相对时间 0、1、2、3 放入 A、B、C、D，delay=2 ms，无时钟重置。
3. **验收与异常定位**　第 2 ms 的队尾仍为 A，第 3 ms 为 B。偏一拍先检查小于与小于等于，以及仿真时间跳变，不调整本车 PID。
4. **回到本队**　打开 本地对照文件（本地档案），核对实际目标、单位、调用时机和编译开关。把观测值、基线、候选值和失配原因填入[记录单](../04_reference/offline.md)。对照文件只作定位，未必实现同一算法。

上面的输入是分析用例，预期来自分支推演，不是实车数据。若对照失败，保留原始输入和旧版本，停止迁移并定位最早偏离的一步。

## 对应手册

- 10. 高关注开源项目对照与复用方法

- 离线 15_rm_control（本地档案） · [上游](https://github.com/rm-controls/rm_control)
- 离线 rm_robot_hw_sim.cpp（本地档案） · [上游](https://github.com/rm-controls/rm_control/blob/master/rm_gazebo/src/rm_robot_hw_sim.cpp)

## 依赖边界

未发现 .gitmodules。

逐文件清单（本地档案） · [版本与来源](../05_index/projects.json)
