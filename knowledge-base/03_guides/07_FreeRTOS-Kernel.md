# 07　FreeRTOS Kernel

[总目录](../README.md) · 源码根目录（本地档案） · 整车手册（本地档案） · [原仓库](https://github.com/FreeRTOS/FreeRTOS-Kernel)

**跨任务快照 覆写队列 ISR**

版本 V11.1.0 · Git depth=1 · dbf70559b27d39c1fdb68dfb9a32140b6a6777a0  
父仓库 811 个文件，LFS 指针 0 个。许可证初筛为 MIT。LICENSE.md（本地档案）

## 阅读顺序

- include/queue.h（本地档案） · L597 · `#define xQueueOverwrite(`
- include/queue.h（本地档案） · L1200 · `#define xQueueOverwriteFromISR`
- queue.c（本地档案） · L939 · `BaseType_t xQueueGenericSend(`
- queue.c（本地档案） · L952 · `queueOVERWRITE ) &&`

行号按本地快照从 1 起算，可能定位到调用点或声明。先看上下文、条件编译和实际调用关系。

## 源码观察

覆写队列把最新值替代旧值。实现对 queueOVERWRITE 和非单槽队列的组合设断言。任务接口和中断接口在调度处理上有区别。

## 步兵 C 板适配建议

按工程自带内核核对接口。模式、速度、序号和时间戳作为单一结构体复制。最新状态可用单槽，退档边沿必须独立保留。ISR 优先级不满足系统调用条件时不能调用内核 API。

## 离线验证设计

注入两次快速切档、消费者延迟和计数回绕。每个快照字段必须同代，边沿丢失必须可观测。不要用单槽替换当前 16 槽日志事件队列。

以上是源码静态核读与建议用例。未运行完整上游工程或在 C 板验证。先保留原始输入、初值、时间单位、端口对应和基线输出，明确由谁批准误差容限，不满足时撤销候选方案。

## 断网复算单

从知识库根目录执行。先通过下列命令查实际文件，再按行区间核实分支。命中注释或声明时继续追踪定义与调用者。

    python -I -X utf8 tools/search.py --code queueOVERWRITE --id 07 --path "02_sources/07_FreeRTOS-Kernel/queue.c" --context 3 --json

1. **读实现**　queue.c（本地档案），行 939-975。用长度 1 的队列存完整快照。分别跟踪生产序号、模式、生成时刻、消费时刻。上游事件计数与最新状态分开。
2. **构造输入**　消费者暂停期间连续覆盖 (41,2)、(42,1)、(43,2)，之后读取一次。
3. **验收与异常定位**　应得到 (43,2)，不能据此声称没有退档。退档计数应由独立事件机制保留一次。长度 2 的覆写不满足该 API 前提。
4. **回到本队**　打开 本地对照文件（本地档案），核对实际目标、单位、调用时机和编译开关。把观测值、基线、候选值和失配原因填入[记录单](../04_reference/offline.md)。对照文件只作定位，未必实现同一算法。

上面的输入是分析用例，预期来自分支推演，不是实车数据。若对照失败，保留原始输入和旧版本，停止迁移并定位最早偏离的一步。

## 已核对子模块

- 02_sources/07_FreeRTOS-Kernel/portable/ThirdParty/Partner-Supported-Ports（本地档案） · dc3afc6e837426b4bda81bbb6cf45bfb6f34c7e9 · 17 个文件。pxPortInitialiseStack L61（本地档案）。对照初始栈和调度端口的边界。AVR 端口不能替换 ARM_CM4F。
- 02_sources/07_FreeRTOS-Kernel/portable/ThirdParty/Community-Supported-Ports（本地档案） · 9c5bad7b2f42b4e8420f12290b9bc085d3309e8b · 25 个文件。xPortStartScheduler L142（本地档案）。比较启动调度前的硬件依赖，C28x 端口不能拿来初始化 F407。

## 对应手册

- 14. 从零设计电控软件：可直接复用的接口约定
- 17. 版本交付、知识传承与 AI 接手

- 离线 queue.h（本地档案） · [上游](https://github.com/FreeRTOS/FreeRTOS-Kernel/blob/V11.1.0/include/queue.h)

## 依赖边界

已按锁定提交检出下列依赖，递归目录见上表。外部工具链未打包。

    [submodule "ThirdParty/FreeRTOS-Kernel-Partner-Supported-Ports"]
    	path = portable/ThirdParty/Partner-Supported-Ports
    	url = https://github.com/FreeRTOS/FreeRTOS-Kernel-Partner-Supported-Ports
    [submodule "ThirdParty/FreeRTOS-Kernel-Community-Supported-Ports"]
    	path = portable/ThirdParty/Community-Supported-Ports
    	url = https://github.com/FreeRTOS/FreeRTOS-Kernel-Community-Supported-Ports
    

逐文件清单（本地档案） · [版本与来源](../05_index/projects.json)
