# 离线源码检索和开发复核

首页（本地档案） · 整车手册（本地档案） · [AI 项目索引](../05_index/projects.json) · [依赖锁定表](../05_index/submodules.json)

## 先验证环境

进入 knowledge-base，建议使用本次验证环境同类的 Python 3.11+，标准库 sqlite3 需支持 FTS5。无需安装第三方包。移动知识库时复制整个目录，包括 05_index/code.sqlite。不要在这个目录直接运行下载项目的构建脚本。

    python -I -X utf8 tools/verify_offline.py
    python -I -X utf8 tools/search.py 全向轮
    python -I -X utf8 tools/search.py --files --id 19 alg_pid.cpp
    python -I -X utf8 tools/search.py --code PIDClear --id 08 --context 4 --json
    python -I -X utf8 tools/search.py --code setup_mocks --id 13 --path vendor/cmock/lib/cmock.rb
    python -I -X utf8 tools/search.py --code --literal 更新时间戳 --id 08

无参数开关时检索项目说明、案例和子模块元数据。--files 查 134901 条文件路径。--code 检索 104963 个源码、配置和脚本路径，对应 47001 份去重内容，扩展名见 tools/index_code.py。二进制、PDF 和多数文档不进入全文库。ASCII 标识符按整词、不区分大小写匹配，多项必须出现在同一行。--literal 用于片段、中文或表达式。--path 限制目录或文件，--limit 可增加返回数。浏览器页面只搜摘要、定位点和复算单。

JSON 返回 file、line、context_start、context、encoding、revision、sha256。行号从 1 起。命中可能是声明或注释，需继续查定义和调用顺序。文本按 UTF-8、GB18030、Latin-1 尝试解码。结果页长行可能截断，--json 提供完整内容。命中时核对文件摘要；若源文件发生变化，停止引用并另存新版本。应以实际工程目标为准，不能从检索不到推断功能不存在。

## 开发示例

1. 先查 08 的 PIDClear 定义与引用，再查 02 的 PIDCalculate，记录两个提交及 DWT 更新时间。查 06 的 chassis_cmd_slow_set_vx，确认它只说明平移滤波器的行为。
2. 打开本队 PID（本地档案）、任务（本地档案） 和[退档对照](spin.md)。按拍写下目标、反馈、两遍积分、两遍输出和实际发送结果，区分目标残留与制动电流。
3. 在独立副本建立现状基线。固定输入、初始状态、周期和饱和边界，每次只换一处。先复算反例，再看补丁是否保留平移、跟随和重启行为。未取得授权时只交分析和拟议差异，不改工程。
4. 记录输入摘要、旧版和候选版输出、首个分歧时刻。若任何硬约束失效或阈值未获确认，保留已知基线，标待验证。单轮角度不能换算为车体回摆结论。

## 20 份复算单

旧版缺少统一可执行查询、具体初值和失败分支。下表的输入与结论是静态推演，打开各页查看预期与失配定位，不能当作第三方工程已执行的结果。

|项目|源码行区间|最小输入|
|---|---|---|
| [01 北极熊 StandardRobot++](../03_guides/01_StandardRobotpp.md) | chassis_omni.c · 86-107,152-164,322-336 | 设 yaw_delta=0，vx=1，vy=wz=0，轮半径与减速比均取 1 作归一化。再切到 LOCK。 |
| [02 跃鹿 Gitee 发布线](../03_guides/02_basic_framework.md) | controller.c · 38-60,147-185 | 给定无饱和、无死区、无改进、Ki=2、误差=10。分别让 dt=0.001 与 0.002 秒。 |
| [03 CMSIS-DSP](../03_guides/03_CMSIS-DSP.md) | arm_biquad_cascade_df2T_f32.c · 308-329,394-402 | 单节系数 [0.5,0,0,0.5,0]、状态全零，给 [1,0,0,0]，整块与两块各算一次。 |
| [04 CMSIS Core M4](../03_guides/04_CMSIS_5.md) | core_cm4.h · 455-459,645-660 | 用离线字典分别放 CFSR=0x8200 和 0x0400，两次 BFAR 都填 0x20000010。 |
| [05 RMCS](../03_guides/05_RMCS.md) | omni_wheel_controller.cpp · 57-79,129-140,160-166 | 只复算重构步骤，x=1、y=z=0、轮半径=1。记录缩放前后四元组，再给等于重构结果的实测值。 |
| [06 CBoard Omni Chassis](../03_guides/06_CBoard_Omni_Chassis.md) | chassis_task.c · 451-465,570-573,589-607 | 先确认 X 死区半宽 D 为正，给非零旧 out，依次测试 0、D−ε、D、D+ε，保持 Y 非零。 |
| [07 FreeRTOS Kernel](../03_guides/07_FreeRTOS-Kernel.md) | queue.c · 939-975 | 消费者暂停期间连续覆盖 (41,2)、(42,1)、(43,2)，之后读取一次。 |
| [08 跃鹿 GitHub 开发线](../03_guides/08_basic_framework.md) | controller.c · 147-166,215-226 | 在主机替身中将 Iout、Last_Err、Last_Output 置非零，模拟失能 500 ms，清理后 1 ms 再执行计算。 |
| [09 Meta Embedded NG](../03_guides/09_Meta-Embedded-NG.md) | agv_chassis.c · 93-125 | 零偏、当前舵角 0°，输入方位依次为 89°、90°、91°、−91°，模长为 1。 |
| [10 RoboMaster C 板官方例程](../03_guides/10_Development-Board-C-Examples.md) | detect_task.c · 207-234 | 构造上次 new_time=100、is_lost=1，本次 tick=125 且数据检查回调返回错误。 |
| [11 RoboRTS Firmware](../03_guides/11_RoboRTS-Firmware.md) | chassis.c · 78-120,144-154 | 初始化后令 vx=0、ax=1000 个速度单位每秒，随后两次间隔 2 和 3 ms，无其他写入。 |
| [12 STM32F4 HAL 驱动](../03_guides/12_stm32f4xx-hal-driver.md) | stm32f4xx_hal_can.c · 1250-1305,1450-1470 | 构造 LISTENING 状态，先将所有 TME 置零，再仅给邮箱 1 空闲且 CODE=1。 |
| [13 Ceedling](../03_guides/13_Ceedling.md) | TemperatureFilter.c · 15-44 | 重置后依次送入 20、28、正无穷、24，再独立以 NaN 作第一项。 |
| [14 Unity](../03_guides/14_Unity.md) | unity.c · 1138-1153,2498-2513 | 期望 1.0、绝对容差 0.01，实测分别为 1.005 与 1.02，另单独检查模式整数 1 和 2。 |
| [15 rm_control](../03_guides/15_rm_control.md) | rm_robot_hw_sim.cpp · 117-143 | 初始化完成后以毫秒相对时间 0、1、2、3 放入 A、B、C、D，delay=2 ms，无时钟重置。 |
| [16 rosbag2](../03_guides/16_rosbag2.md) | sequential_reader.cpp · 175-222 | 在支持顺序切换的替身里放 [A,B]、空分片、[C]，按正序读取，并测试未 open 就调用。 |
| [17 elaphureLink](../03_guides/17_elaphureLink.md) | COLLECT.H · 45-55 | 对照宏组合 WITHOUT_STOP=1 且 DS_MONITOR=0，以及两者均为 1；用既有离线记录模拟 uptime 倒退。 |
| [18 Fusion AHRS](../03_guides/18_Fusion.md) | FusionAhrs.c · 86-100,238-258 | 假定 sampleRate=500 Hz、rejectionTimeout=2 s，增益非零。分别给有效静止采样与零加速度向量。 |
| [19 中国科大 RoboWalker](../03_guides/19_robowalker_train.md) | alg_pid.cpp · 284-312 | 假定未限幅，目标 100→0，测量不变，K_F=0.2，K_D=0.01，D_T=0.001 s。 |
| [20 Zephyr NVS](../03_guides/20_zephyr.md) | nvs.c · 445-473,1165-1180 | 用内存模型保留旧值 A，写新值 B 时在写数据前、数据后但元数据前、元数据有效后三处模拟中断。 |

## 九个子模块路径

05、07 取父仓库 gitlink。13 的父仓库是官方 ZIP，同一提交的 GitHub vendor 树记录保存在 archives/Ceedling-tree.html.txt，CMock 内层使用其 gitlink。下表按物理路径统计，相同提交在不同父路径下分别保留。锁定提交的独立工作树已展开，不依赖联网初始化。不要用独立项目 14 代替 vendor 中的 Unity。直接依赖七处，嵌套两处，共 930 个文件。每个子模块单独检查其 LICENSE，不能套用父仓库许可。

|ID|子目录|锁定提交|文件数|定位|
|---|---|---|---:|---|
| 05 | rmcs_ws/src/fast_tf（本地档案） | 713e2a40f18acae36dfd2f87e67c1c813405b37a | 9 | ModificationTrackable L18（本地档案） |
| 05 | rmcs_ws/src/rmcs_auto_aim_v2（本地档案） | a261f18c453d26bea7f08335c0daebb4cdda4b36 | 208 | ImuSnapshotBuffer L20（本地档案） |
| 07 | portable/ThirdParty/Partner-Supported-Ports（本地档案） | dc3afc6e837426b4bda81bbb6cf45bfb6f34c7e9 | 17 | pxPortInitialiseStack L61（本地档案） |
| 07 | portable/ThirdParty/Community-Supported-Ports（本地档案） | 9c5bad7b2f42b4e8420f12290b9bc085d3309e8b | 25 | xPortStartScheduler L142（本地档案） |
| 13 | vendor/c_exception（本地档案） | 923835236bd235b62f56bd5fe1b4c185c80325da | 17 | Throw L3（本地档案） |
| 13 | vendor/cmock（本地档案） | 34c26e540301bd434602aad5b6680ef51855bba1 | 275 | setup_mocks L32（本地档案） |
| 13 | vendor/cmock/vendor/c_exception（本地档案） | 923835236bd235b62f56bd5fe1b4c185c80325da | 17 | CEXCEPTION_T L50（本地档案） |
| 13 | vendor/cmock/vendor/unity（本地档案） | cb620ee70d3a3750828d44a90cbfa4a997046b69 | 181 | UnityDefaultTestRun L2494（本地档案） |
| 13 | vendor/unity（本地档案） | cb620ee70d3a3750828d44a90cbfa4a997046b69 | 181 | UnityDefaultTestRun L2494（本地档案） |

## 验收边界与更新

本次重新计算全部父项目已有清单的 SHA256。子模块核对提交、Git 对象、工作树差异和逐文件摘要。离线自检通过审计钩子拒绝 Python socket 和 subprocess，检查 20 条项目命令、9 条依赖命令、中文、组合词、负例、路径和片段检索。不涉及禁用电脑网络。自检验证检索链路，不运行上游控制器。

05_index/modules.json 包含子模块文件清单。父项目 files_NN.jsonl 与其独立保存。日常自检只执行 verify_offline.py。若固定快照的数据库丢失，在副本依次运行 python -I tools/index_code.py 和 python -I tools/index_code.py --modules，第二步验证后发布数据库。tools/build_index.py 从 notes.txt、cases.txt、modules.json 和原手册生成项目页及 JSON，浏览器页为独立快照。更新上游版本时另建目录并重新核读；不要直接覆盖当前基线。

## 可填写的评审记录

|问题与版本|检索命令和文件行|前提与单位|输入/初值/周期|预期|观测|首个偏差|证据等级|放行条件与回退|
|---|---|---|---|---|---|---|---|---|
|待填|待填|待填|待填|待填|未执行|待填|静态/主机/板端|待填|
