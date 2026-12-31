# 10　RoboMaster C 板官方例程

[总目录](../README.md) · 源码根目录（本地档案） · 整车手册（本地档案） · [原仓库](https://github.com/RoboMaster/Development-Board-C-Examples)

**模式切换 离线检测 底盘**

版本 master · ZIP · 59d12b1adcd321dbf1f9e9166aef5eb95ab657bf  
父仓库 2,547 个文件，LFS 指针 0 个。许可证初筛为 GPL-3.0-or-later。license.txt（本地档案）

## 阅读顺序

- 17.chassis_task/application/chassis_task.c（本地档案） · L135 · `void chassis_task(`
- 17.chassis_task/application/chassis_task.c（本地档案） · L387 · `void chassis_rc_to_control_vector(`
- 17.chassis_task/application/chassis_task.c（本地档案） · L541 · `chassis_vector_to_mecanum_wheel_speed`
- 17.chassis_task/application/detect_task.c（本地档案） · L207 · `void detect_hook`

行号按本地快照从 1 起算，可能定位到调用点或声明。先看上下文、条件编译和实际调用关系。

## 源码观察

任务分开处理反馈、模式、速度参考及轮速分解。detect_hook 更新设备检测信息，需要继续追踪检测任务及输出端对故障的响应。例程采用麦克纳姆轮分解。

## 步兵 C 板适配建议

对照本队 g_rc_can_last_tick 的更新位置、模式任务与电流提交点。为上游遥控、板间帧和轮反馈分别定义有效期，轮速矩阵以本车为准。

## 离线验证设计

模拟回中且链路正常、旧值持续转发、彻底静默三种情况。分别检查源序号、接收年龄及目标，离线标志不能代替实测停止时间。

以上是源码静态核读与建议用例。未运行完整上游工程或在 C 板验证。先保留原始输入、初值、时间单位、端口对应和基线输出，明确由谁批准误差容限，不满足时撤销候选方案。

## 断网复算单

从知识库根目录执行。先通过下列命令查实际文件，再按行区间核实分支。命中注释或声明时继续追踪定义与调用者。

    python -I -X utf8 tools/search.py --code detect_hook --id 10 --path "02_sources/10_Development-Board-C-Examples/17.chassis_task/application/detect_task.c" --context 3 --json

1. **读实现**　detect_task.c（本地档案），行 207-234。在 detect_task.c 对照 new_time、last_time、work_time、is_lost 与 data_is_error；再读 chassis_task.c 初始化等待及模式切换。
2. **构造输入**　构造上次 new_time=100、is_lost=1，本次 tick=125 且数据检查回调返回错误。
3. **验收与异常定位**　last_time=100、新时间与 work_time=125、is_lost 清除，仍应看到数据错误。在线不等于有效。若应用直接放行，查输出侧是否检查错误状态。
4. **回到本队**　打开 本地对照文件（本地档案），核对实际目标、单位、调用时机和编译开关。把观测值、基线、候选值和失配原因填入[记录单](../04_reference/offline.md)。对照文件只作定位，未必实现同一算法。

上面的输入是分析用例，预期来自分支推演，不是实车数据。若对照失败，保留原始输入和旧版本，停止迁移并定位最早偏离的一步。

## 主机离线实验

DJI dji_position 位置式 PID · [参数和判据](../06_control_lab_v7/README.md) · 结果（本地档案） · [AI 数据](../05_index/control_lab.json)。仅运行提取函数，未上板。


## 对应手册

- 04. 滤波、姿态解算与台架云台
- 06. 开源阅读顺序
- 10. 高关注开源项目对照与复用方法

- 离线 10_Development-Board-C-Examples（本地档案） · [上游](https://github.com/RoboMaster/Development-Board-C-Examples)
- 离线 chassis_task.c（本地档案） · [上游](https://github.com/RoboMaster/Development-Board-C-Examples/blob/master/17.chassis_task/application/chassis_task.c)
- 离线 detect_task.c（本地档案） · [上游](https://github.com/RoboMaster/Development-Board-C-Examples/blob/master/17.chassis_task/application/detect_task.c)
- 离线 INS_task.c（本地档案） · [上游](https://github.com/RoboMaster/Development-Board-C-Examples/blob/master/20.standard_robot/application/INS_task.c)

## 依赖边界

未发现 .gitmodules。

逐文件清单（本地档案） · [版本与来源](../05_index/projects.json)
