# 09　Meta Embedded NG

[总目录](../README.md) · 源码根目录（本地档案） · 整车手册（本地档案） · [原仓库](https://github.com/Meta-Team/Meta-Embedded-NG)

**舵轮 角度折返 轮速方向**

版本 下载时默认分支 · Git depth=1 · a0ebb9596b9cf5a827140eb4209af1628ea67525  
父仓库 1,698 个文件，LFS 指针 0 个。许可证初筛为 MIT。LICENSE（本地档案）

## 阅读顺序

- application/chassis/agv_chassis.c（本地档案） · L56 · `AGVKinematicsCalculate`
- application/chassis/agv_chassis.c（本地档案） · L103 · `target_angle = atan2f`
- application/chassis/agv_chassis.c（本地档案） · L132 · `SetMotorReference`
- application/chassis/agv_chassis.c（本地档案） · L145 · `UpdateChassisFeedback`

行号按本地快照从 1 起算，可能定位到调用点或声明。先看上下文、条件编译和实际调用关系。

## 源码观察

把轮心速度分解为平面向量，求模和 atan2 目标角。角差超 ±90° 时通过轮速反向减小舵角转动，反馈再投影到平面。

## 步兵 C 板适配建议

只借鉴坐标分层与角度连续性。当前步兵为固定全向轮，没有舵角自由度。保留 F407 的 bxCAN 和时钟配置，不复用 H7 工程初始化。

## 离线验证设计

回放 ±90°、±180° 跨界及零速度。比较折返前后的轮心速度向量是否相同。不要把舵轮主动反向解释为步兵过零故障。

以上是源码静态核读与建议用例。未运行完整上游工程或在 C 板验证。先保留原始输入、初值、时间单位、端口对应和基线输出，明确由谁批准误差容限，不满足时撤销候选方案。

## 断网复算单

从知识库根目录执行。先通过下列命令查实际文件，再按行区间核实分支。命中注释或声明时继续追踪定义与调用者。

    python -I -X utf8 tools/search.py --code wheel_dir_flag --id 09 --path "02_sources/09_Meta-Embedded-NG/application/chassis/agv_chassis.c" --context 3 --json

1. **读实现**　agv_chassis.c（本地档案），行 93-125。角度先归一化到 ±180°，再在严格超过 ±90° 时翻转轮向。检查 vel 很小时的提前退出与上次转角保留。
2. **构造输入**　零偏、当前舵角 0°，输入方位依次为 89°、90°、91°、−91°，模长为 1。
3. **验收与异常定位**　相对角应为 89°、90°、−89°、89°，后两项方向取反。若折返前后向量不等先查角度单位。固定全向轮只用此例检查坐标约定。
4. **回到本队**　打开 本地对照文件（本地档案），核对实际目标、单位、调用时机和编译开关。把观测值、基线、候选值和失配原因填入[记录单](../04_reference/offline.md)。对照文件只作定位，未必实现同一算法。

上面的输入是分析用例，预期来自分支推演，不是实车数据。若对照失败，保留原始输入和旧版本，停止迁移并定位最早偏离的一步。

## 对应手册

- 06. 开源阅读顺序

- 离线 09_Meta-Embedded-NG（本地档案） · [上游](https://github.com/Meta-Team/Meta-Embedded-NG)

## 依赖边界

未发现 .gitmodules。

逐文件清单（本地档案） · [版本与来源](../05_index/projects.json)
