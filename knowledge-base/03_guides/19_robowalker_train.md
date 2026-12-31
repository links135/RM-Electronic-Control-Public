# 19　中国科大 RoboWalker

[总目录](../README.md) · 源码根目录（本地档案） · 整车手册（本地档案） · [原仓库](https://github.com/yssickjgd/robowalker_train)

**培训 前馈 PID 积分分离**

版本 main · ZIP · ef5a80641f1bde6dd07b09b3925ad6d45b038b8c  
父仓库 59,453 个文件，LFS 指针 0 个。许可证初筛为 未见根许可证。仅供研究，复用前向维护者确认授权。

## 阅读顺序

- 01_electrical/03_motor_control/09_test_feedforward_pid/test_feedforward_pid/User/alg_pid.cpp（本地档案） · L37 · `Class_PID::Init`
- 01_electrical/03_motor_control/09_test_feedforward_pid/test_feedforward_pid/User/alg_pid.cpp（本地档案） · L198 · `Class_PID::TIM_Adjust_PeriodElapsedCallback`
- 01_electrical/03_motor_control/09_test_feedforward_pid/test_feedforward_pid/User/alg_pid.cpp（本地档案） · L297 · `f_out = (Target`

行号按本地快照从 1 起算，可能定位到调用点或声明。先看上下文、条件编译和实际调用关系。

## 源码观察

定时回调用 speed_ratio、D_T 和误差更新积分，在分离条件下清积分。前馈项为目标差分乘 K_F，最终与 P、I、D 相加。目标阶跃会产生单拍前馈，不能按连续速度前馈解释。

## 步兵 C 板适配建议

先比较 07 单环、08 多环、09 前馈例程。把 C++ 成员映射成每轮独立状态。核实 D_T、K_I 为零时限幅分支、目标差分与采样率的关系。不要整套移入 Keil。

## 离线验证设计

回放斜坡、突变回中、退档立即起步和周期变化。分别输出 f_out、Integral_Error 和 Out。前馈置零应恢复可比基线，切档尖峰须独立量化。

以上是源码静态核读与建议用例。未运行完整上游工程或在 C 板验证。先保留原始输入、初值、时间单位、端口对应和基线输出，明确由谁批准误差容限，不满足时撤销候选方案。

## 断网复算单

从知识库根目录执行。先通过下列命令查实际文件，再按行区间核实分支。命中注释或声明时继续追踪定义与调用者。

    python -I -X utf8 tools/search.py --code Pre_Target --id 19 --path "02_sources/19_robowalker_train/01_electrical/03_motor_control/09_test_feedforward_pid/test_feedforward_pid/User/alg_pid.cpp" --context 3 --json

1. **读实现**　alg_pid.cpp（本地档案），行 284-312。记录 Target、Pre_Target、Now、Pre_Now、D_First、D_T、K_F 与 Out_Max。先隔离前馈，再单独启用微分，不能把目标差分与测量差分混为一谈。
2. **构造输入**　假定未限幅，目标 100→0，测量不变，K_F=0.2，K_D=0.01，D_T=0.001 s。
3. **验收与异常定位**　首拍前馈 −20，误差微分 −1000，测量微分为 0。下一拍目标不变时前馈归零。若组合输出不符，查积分与最终限幅。
4. **回到本队**　打开 本地对照文件（本地档案），核对实际目标、单位、调用时机和编译开关。把观测值、基线、候选值和失配原因填入[记录单](../04_reference/offline.md)。对照文件只作定位，未必实现同一算法。

上面的输入是分析用例，预期来自分支推演，不是实车数据。若对照失败，保留原始输入和旧版本，停止迁移并定位最早偏离的一步。

## 对应手册

- 06. 开源阅读顺序

- 离线 readme.md（本地档案） · [上游](https://github.com/yssickjgd/robowalker_train/blob/main/readme.md)

## 依赖边界

未发现 .gitmodules。

逐文件清单（本地档案） · [版本与来源](../05_index/projects.json)
