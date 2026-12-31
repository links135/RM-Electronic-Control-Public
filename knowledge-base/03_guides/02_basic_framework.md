# 02　跃鹿 Gitee 发布线

[总目录](../README.md) · 源码根目录（本地档案） · 整车手册（本地档案） · [原仓库](https://gitee.com/hnuyuelurm/basic_framework)

**PID 抗饱和 DWT CAN 分包**

版本 下载时默认分支 · Git depth=1 · f1d1048b7afe578b4132f182fc7afbc40c27ec81  
父仓库 504 个文件，LFS 指针 0 个。许可证初筛为 MIT。LICENSE（本地档案）

## 阅读顺序

- modules/algorithm/controller.c（本地档案） · L38 · `f_Integral_Limit`
- modules/algorithm/controller.c（本地档案） · L147 · `PIDCalculate`
- modules/can_comm/can_comm.c（本地档案） · L26 · `CANCommRxCallback`
- modules/can_comm/can_comm.c（本地档案） · L13 · `CANCommResetRx`

行号按本地快照从 1 起算，可能定位到调用点或声明。先看上下文、条件编译和实际调用关系。

## 源码观察

积分限制先预测积分量，再根据误差和历史积分同号关系抑制继续累积。PIDCalculate 读取 DWT 时间差。分包接收按累计长度检查边界，收齐后校验 CRC8。

## 步兵 C 板适配建议

先把本队 Algorithm/PID.c 每调用一次的积分单位与按秒积分区分开。建立每轮独立状态，记录调用间隔和饱和方向。多帧接收设计可参考，单帧 0x300 不应加同样的拼包层。

## 离线验证设计

回放正饱和、反向卸载、回中和任务延迟，比较 ITerm、Iout、Output。输入反向后积分应能退出饱和。乱序、超长包不得刷新有效指令。

以上是源码静态核读与建议用例。未运行完整上游工程或在 C 板验证。先保留原始输入、初值、时间单位、端口对应和基线输出，明确由谁批准误差容限，不满足时撤销候选方案。

## 断网复算单

从知识库根目录执行。先通过下列命令查实际文件，再按行区间核实分支。命中注释或声明时继续追踪定义与调用者。

    python -I -X utf8 tools/search.py --code DWT_GetDeltaT --id 02 --path "02_sources/02_basic_framework/modules/algorithm/controller.c" --context 3 --json

1. **读实现**　controller.c（本地档案），行 38-60,147-185。先核对 DeadBand 和 Improve 位，再看 dt、Err、ITerm、Iout，最后看输出限幅。将可变积分、梯形积分和微分滤波分别关闭构造对照。
2. **构造输入**　给定无饱和、无死区、无改进、Ki=2、误差=10。分别让 dt=0.001 与 0.002 秒。
3. **验收与异常定位**　矩形积分增量应为 0.02 与 0.04。若增量相同，核对是否仍是本队按调用累加的 Ki。dt 为零时先规定跳过微分的策略，不能直接执行除法。
4. **回到本队**　打开 本地对照文件（本地档案），核对实际目标、单位、调用时机和编译开关。把观测值、基线、候选值和失配原因填入[记录单](../04_reference/offline.md)。对照文件只作定位，未必实现同一算法。

上面的输入是分析用例，预期来自分支推演，不是实车数据。若对照失败，保留原始输入和旧版本，停止迁移并定位最早偏离的一步。

## 对应手册

- 06. 开源阅读顺序
- 10. 高关注开源项目对照与复用方法

- 离线 gitee-releases.txt（本地档案） · [上游](https://gitee.com/hnuyuelurm/basic_framework/releases)

## 依赖边界

未发现 .gitmodules。

逐文件清单（本地档案） · [版本与来源](../05_index/projects.json)
