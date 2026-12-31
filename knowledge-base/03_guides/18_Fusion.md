# 18　Fusion AHRS

[总目录](../README.md) · 源码根目录（本地档案） · 整车手册（本地档案） · [原仓库](https://github.com/xioTechnologies/Fusion)

**四元数 姿态 加速度拒绝 偏航**

版本 main · ZIP · 1c688c3e924e22b3173c4475b334a9f2cf48f551  
父仓库 51 个文件，LFS 指针 0 个。许可证初筛为 MIT。LICENSE.md（本地档案）

## 阅读顺序

- Fusion/FusionAhrs.c（本地档案） · L79 · `void FusionAhrsSetSettings`
- Fusion/FusionAhrs.c（本地档案） · L155 · `FusionAhrsUpdate(`
- Fusion/FusionAhrs.c（本地档案） · L433 · `FusionAhrsUpdateNoMagnetometer`

行号按本地快照从 1 起算，可能定位到调用点或声明。先看上下文、条件编译和实际调用关系。

## 源码观察

输入陀螺为度每秒、加速度为 g。内部换算半角速度，估计重力方向，按加速度偏差及恢复计数调节反馈。该版本 gain 或 rejectionTimeout 为零可关闭拒绝机制。

## 步兵 C 板适配建议

先在 PC 与本队 Algorithm/QuaternionEKF.c 共用同一 IMU 文件。统一轴向、时间、安装旋转和四元数顺序。核对本版本采样周期接口，避免弧度重复换算。

## 离线验证设计

回放静置、已知转角和短时加速。比较姿态误差、四元数范数、accelerometerIgnored、恢复时间和长时偏航漂移。无外部航向时不承诺绝对 yaw。

以上是源码静态核读与建议用例。未运行完整上游工程或在 C 板验证。先保留原始输入、初值、时间单位、端口对应和基线输出，明确由谁批准误差容限，不满足时撤销候选方案。

## 断网复算单

从知识库根目录执行。先通过下列命令查实际文件，再按行区间核实分支。命中注释或声明时继续追踪定义与调用者。

    python -I -X utf8 tools/search.py --code accelerationRejection --id 18 --path "02_sources/18_Fusion/Fusion/FusionAhrs.c" --context 3 --json

1. **读实现**　FusionAhrs.c（本地档案），行 86-100,238-258。核对采样率、拒绝时长和增益。先确认 startup 是否退出，再看半重力残差平方、忽略标志和恢复计数。
2. **构造输入**　假定 sampleRate=500 Hz、rejectionTimeout=2 s，增益非零。分别给有效静止采样与零加速度向量。
3. **验收与异常定位**　内部计数阈值为 1000。零向量不会作为正常倾角观测。若拒绝始终失效，先查增益、启动阶段和拒绝功能配置。
4. **回到本队**　打开 本地对照文件（本地档案），核对实际目标、单位、调用时机和编译开关。把观测值、基线、候选值和失配原因填入[记录单](../04_reference/offline.md)。对照文件只作定位，未必实现同一算法。

上面的输入是分析用例，预期来自分支推演，不是实车数据。若对照失败，保留原始输入和旧版本，停止迁移并定位最早偏离的一步。

## 主机离线实验

Fusion fusion_base fusion_gate 加速度门控 姿态解算 · [参数和判据](../06_control_lab_v7/README.md) · 结果（本地档案） · [AI 数据](../05_index/control_lab.json)。仅运行提取函数，未上板。


## 对应手册

- 04. 滤波、姿态解算与台架云台
- 06. 开源阅读顺序
- 10. 高关注开源项目对照与复用方法
- 15. 控制算法、车型迁移与资源预算

- 离线 18_Fusion（本地档案） · [上游](https://github.com/xioTechnologies/Fusion)
- 离线 FusionAhrs.c（本地档案） · [上游](https://github.com/xioTechnologies/Fusion/blob/main/Fusion/FusionAhrs.c)

## 依赖边界

未发现 .gitmodules。

逐文件清单（本地档案） · [版本与来源](../05_index/projects.json)
