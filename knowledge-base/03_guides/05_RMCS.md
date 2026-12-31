# 05　RMCS

[总目录](../README.md) · 源码根目录（本地档案） · 整车手册（本地档案） · [原仓库](https://github.com/Alliance-Algorithm/RMCS)

**全向轮 功率约束 双层控制**

版本 main · Git depth=1 · a27e3d14c36ef8d780287e154b32ed4a70bbbdc9  
父仓库 249 个文件，LFS 指针 0 个。许可证初筛为 未见根许可证。仅供研究，复用前向维护者确认授权。

## 阅读顺序

- rmcs_ws/src/rmcs_core/src/controller/chassis/omni_wheel_controller.cpp（本地档案） · L57 · `void update()`
- rmcs_ws/src/rmcs_core/src/controller/chassis/omni_wheel_controller.cpp（本地档案） · L129 · `Eigen::Vector4d calculate_wheel_pid_torques`
- rmcs_ws/src/rmcs_core/src/controller/chassis/omni_wheel_controller.cpp（本地档案） · L72 · `constrain_chassis_control_torque`

行号按本地快照从 1 起算，可能定位到调用点或声明。先看上下文、条件编译和实际调用关系。

## 源码观察

按左前、左后、右后、右前取反馈，估算车体速度，分开计算车体控制量与轮速修正量，结合功率约束再分配四轮力矩。入口检查指令首分量 NaN。

## 步兵 C 板适配建议

在 PC 用四轮向量复算速度和分配结果。F407 侧只考虑固定大小浮点运算，另建力矩到电流的标定。不要把 ROS 组件或功率模型常数直接搬进底盘任务。

## 离线验证设计

用纯平移、旋转、组合饱和和无效输入比较约束前后各轮值。检查单位、非有限值处理和方向偏差，单轮 V2.6 数据不能独立验证四轮分配。

以上是源码静态核读与建议用例。未运行完整上游工程或在 C 板验证。先保留原始输入、初值、时间单位、端口对应和基线输出，明确由谁批准误差容限，不满足时撤销候选方案。

## 断网复算单

从知识库根目录执行。先通过下列命令查实际文件，再按行区间核实分支。命中注释或声明时继续追踪定义与调用者。

    python -I -X utf8 tools/search.py --code calculate_wheel_pid_torques --id 05 --path "02_sources/05_RMCS/rmcs_ws/src/rmcs_core/src/controller/chassis/omni_wheel_controller.cpp" --context 3 --json

1. **读实现**　omni_wheel_controller.cpp（本地档案），行 57-79,129-140,160-166。区分车体速度闭环输出与利用实测车速重构的轮速一致性误差。先读速度向量顺序，再看约束前后的扭矩向量。
2. **构造输入**　只复算重构步骤，x=1、y=z=0、轮半径=1。记录缩放前后四元组，再给等于重构结果的实测值。
3. **验收与异常定位**　乘负比例前 [-1,-1,1,1]，乘后约 [0.7071,0.7071,-0.7071,-0.7071]。差值为零不保证含历史状态的 PID 输出为零。先查轮序和比例。
4. **回到本队**　打开 本地对照文件（本地档案），核对实际目标、单位、调用时机和编译开关。把观测值、基线、候选值和失配原因填入[记录单](../04_reference/offline.md)。对照文件只作定位，未必实现同一算法。

上面的输入是分析用例，预期来自分支推演，不是实车数据。若对照失败，保留原始输入和旧版本，停止迁移并定位最早偏离的一步。

## 已核对子模块

- 02_sources/05_RMCS/rmcs_ws/src/fast_tf（本地档案） · 713e2a40f18acae36dfd2f87e67c1c813405b37a · 9 个文件。ModificationTrackable L18（本地档案）。区分关节状态和坐标树更新。先记录父子坐标系和版本，再比较变换结果。
- 02_sources/05_RMCS/rmcs_ws/src/rmcs_auto_aim_v2（本地档案） · a261f18c453d26bea7f08335c0daebb4cdda4b36 · 208 个文件。ImuSnapshotBuffer L20（本地档案）。只核对上位机 IMU 快照的时间戳、缓冲区与坐标接口，不将上位机依赖移到 F407。

## 对应手册

- 10. 高关注开源项目对照与复用方法

- 离线 05_RMCS（本地档案） · [上游](https://github.com/Alliance-Algorithm/RMCS)
- 离线 omni_wheel_controller.cpp（本地档案） · [上游](https://github.com/Alliance-Algorithm/RMCS/blob/main/rmcs_ws/src/rmcs_core/src/controller/chassis/omni_wheel_controller.cpp)

## 依赖边界

已按锁定提交检出下列依赖，递归目录见上表。外部工具链未打包。

    [submodule "rmcs_ws/src/fast_tf"]
    	path = rmcs_ws/src/fast_tf
    	url = https://github.com/qzhhhi/FastTF.git
    [submodule "rmcs_ws/src/rmcs_auto_aim_v2"]
    	path = rmcs_ws/src/rmcs_auto_aim_v2
    	url = https://github.com/Alliance-Algorithm/rmcs_auto_aim_v2.git
    

逐文件清单（本地档案） · [版本与来源](../05_index/projects.json)
