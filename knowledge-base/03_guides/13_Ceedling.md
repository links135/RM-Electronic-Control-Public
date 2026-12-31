# 13　Ceedling

[总目录](../README.md) · 源码根目录（本地档案） · 整车手册（本地档案） · [原仓库](https://github.com/ThrowTheSwitch/Ceedling)

**测试夹具 滤波器 异常输入**

版本 master · ZIP · 72be83b844151fa0355f90e05c0e341c059944a5  
父仓库 2,120 个文件，LFS 指针 0 个。许可证初筛为 MIT。license.txt（本地档案）

## 阅读顺序

- examples/temp_sensor/src/TemperatureFilter.c（本地档案） · L15 · `TemperatureFilter_Init`
- examples/temp_sensor/src/TemperatureFilter.c（本地档案） · L26 · `TemperatureFilter_ProcessInput`
- examples/temp_sensor/test/TestTemperatureFilter.c（本地档案） · L83 · `testShouldResetAverageIfPassedInfinityOrInvalidValue`

行号按本地快照从 1 起算，可能定位到调用点或声明。先看上下文、条件编译和实际调用关系。

## 源码观察

示例将初始化、首次采样、后续加权更新和无效输入恢复拆成可验证的路径。测试用例展示状态重置及喂入序列的方式。

## 步兵 C 板适配建议

在主机隔离纯 C 滤波函数，时钟、CAN 和传感器用测试替身。每例先复位实例，单独定义首次输入无效时的本队策略。无需把 Ruby 放进 F407。

## 离线验证设计

先用错误实现证明测试能失败，再覆盖首次 NaN、运行中无穷、掉样再恢复、两轮交替输入。检查恢复时间、非有限数传播及状态串扰。

以上是源码静态核读与建议用例。未运行完整上游工程或在 C 板验证。先保留原始输入、初值、时间单位、端口对应和基线输出，明确由谁批准误差容限，不满足时撤销候选方案。

## 断网复算单

从知识库根目录执行。先通过下列命令查实际文件，再按行区间核实分支。命中注释或声明时继续追踪定义与调用者。

    python -I -X utf8 tools/search.py --code TemperatureFilter_ProcessInput --id 13 --path "02_sources/13_Ceedling/examples/temp_sensor/src/TemperatureFilter.c" --context 3 --json

1. **读实现**　TemperatureFilter.c（本地档案），行 15-44。把未初始化和已初始化时的异常输入分开。先找 Init 如何写标记，再看 ProcessInput 首样本直接赋值与后续 0.75/0.25 更新。
2. **构造输入**　重置后依次送入 20、28、正无穷、24，再独立以 NaN 作第一项。
3. **验收与异常定位**　正常前两项输出 20、22；异常后下个有效样本应重新初始化为 24。首项 NaN 走直接赋值路径，不能假定样例已保护首样本。
4. **回到本队**　打开 本地对照文件（本地档案），核对实际目标、单位、调用时机和编译开关。把观测值、基线、候选值和失配原因填入[记录单](../04_reference/offline.md)。对照文件只作定位，未必实现同一算法。

上面的输入是分析用例，预期来自分支推演，不是实车数据。若对照失败，保留原始输入和旧版本，停止迁移并定位最早偏离的一步。

## 已核对子模块

- 02_sources/13_Ceedling/vendor/c_exception（本地档案） · 923835236bd235b62f56bd5fe1b4c185c80325da · 17 个文件。Throw L3（本地档案）。查看异常传播及测试隔离。不要在控制任务里照搬非局部跳转。
- 02_sources/13_Ceedling/vendor/cmock（本地档案） · 34c26e540301bd434602aad5b6680ef51855bba1 · 275 个文件。setup_mocks L32（本地档案）。从头文件生成主机替身，替换时钟和 HAL 返回值，检查失败与重试。
- 02_sources/13_Ceedling/vendor/cmock/vendor/c_exception（本地档案） · 923835236bd235b62f56bd5fe1b4c185c80325da · 17 个文件。CEXCEPTION_T L50（本地档案）。CMock 自身的异常依赖。核对父路径和版本，避免头文件混用。
- 02_sources/13_Ceedling/vendor/cmock/vendor/unity（本地档案） · cb620ee70d3a3750828d44a90cbfa4a997046b69 · 181 个文件。UnityDefaultTestRun L2494（本地档案）。CMock 内层测试框架。按 include 路径区分外层 Unity。
- 02_sources/13_Ceedling/vendor/unity（本地档案） · cb620ee70d3a3750828d44a90cbfa4a997046b69 · 181 个文件。UnityDefaultTestRun L2494（本地档案）。Ceedling 外层测试运行器。不能用独立的项目 14 覆盖锁定版本。

## 对应手册

- 16. 从代码评审到可复算记录

- 离线 temp_sensor（本地档案） · [上游](https://github.com/ThrowTheSwitch/Ceedling/tree/master/examples/temp_sensor)

## 依赖边界

已按锁定提交检出下列依赖，递归目录见上表。外部工具链未打包。

    [submodule "vendor/c_exception"]
    	path = vendor/c_exception
    	url = https://github.com/ThrowTheSwitch/CException.git
    	branch = master
    [submodule "vendor/unity"]
    	path = vendor/unity
    	url = https://github.com/ThrowTheSwitch/Unity.git
    	branch = master
    [submodule "vendor/cmock"]
    	path = vendor/cmock
    	url = https://github.com/ThrowTheSwitch/CMock.git     
    	branch = master
    

逐文件清单（本地档案） · [版本与来源](../05_index/projects.json)
