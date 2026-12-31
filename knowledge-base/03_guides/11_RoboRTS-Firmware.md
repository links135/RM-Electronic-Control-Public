# 11　RoboRTS Firmware

[总目录](../README.md) · 源码根目录（本地档案） · 整车手册（本地档案） · [原仓库](https://github.com/RoboMaster/RoboRTS-Firmware)

**里程计 加速度积分 电机反馈**

版本 icra2021 · ZIP · 8cffd936b503eef819fa05265cf0162710c9cb3b  
父仓库 1,257 个文件，LFS 指针 0 个。许可证初筛为 GPL-3.0-or-later。license.txt（本地档案）

## 阅读顺序

- components/modules/chassis.c（本地档案） · L78 · `chassis_pid_calculate`
- components/modules/chassis.c（本地档案） · L144 · `chassis_set_speed`
- components/modules/chassis.c（本地档案） · L120 · `mecanum_position_measure`

行号按本地快照从 1 起算，可能定位到调用点或声明。先看上下文、条件编译和实际调用关系。

## 源码观察

按时间差将加速度积分进 vx、vy、vw，再使用各电机 speed_rpm 做 PID，编码器反馈进入位置估计。速度命令和加速度命令可能分别保存历史。

## 步兵 C 板适配建议

在 PC 复算 period 的毫秒到秒换算。检查本队是否启用距离或位置命令，明确速度目标生产者。麦轮位置估计需换成本队全向轮几何。

## 离线验证设计

对比速度设零但加速度仍非零、两者都清零、周期突增三种输入。跟踪目标重新出现的首拍，检查旋转时里程计平移漂移。

以上是源码静态核读与建议用例。未运行完整上游工程或在 C 板验证。先保留原始输入、初值、时间单位、端口对应和基线输出，明确由谁批准误差容限，不满足时撤销候选方案。

## 断网复算单

从知识库根目录执行。先通过下列命令查实际文件，再按行区间核实分支。命中注释或声明时继续追踪定义与调用者。

    python -I -X utf8 tools/search.py --code chassis_pid_calculate --id 11 --path "02_sources/11_RoboRTS-Firmware/components/modules/chassis.c" --context 3 --json

1. **读实现**　chassis.c（本地档案），行 78-120,144-154。读首次初始化标记、period、acc.ax 与 speed.vx。把写速度和积分更新的相对顺序列入时间线。
2. **构造输入**　初始化后令 vx=0、ax=1000 个速度单位每秒，随后两次间隔 2 和 3 ms，无其他写入。
3. **验收与异常定位**　速度增量分别 2 和 3，最终 5。若回中同时清加速度则保持 0。若相差千倍查毫秒换算，若多实例相互影响查静态 last_time。
4. **回到本队**　打开 本地对照文件（本地档案），核对实际目标、单位、调用时机和编译开关。把观测值、基线、候选值和失配原因填入[记录单](../04_reference/offline.md)。对照文件只作定位，未必实现同一算法。

上面的输入是分析用例，预期来自分支推演，不是实车数据。若对照失败，保留原始输入和旧版本，停止迁移并定位最早偏离的一步。

## 对应手册

- 10. 高关注开源项目对照与复用方法

- 离线 11_RoboRTS-Firmware（本地档案） · [上游](https://github.com/RoboMaster/RoboRTS-Firmware)
- 离线 readme.md（本地档案） · [上游](https://github.com/RoboMaster/RoboRTS-Firmware/blob/icra2021/doc/en/readme.md)

## 依赖边界

未发现 .gitmodules。

逐文件清单（本地档案） · [版本与来源](../05_index/projects.json)
