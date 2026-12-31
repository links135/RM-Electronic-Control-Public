# 04　CMSIS Core M4

[总目录](../README.md) · 源码根目录（本地档案） · 整车手册（本地档案） · [原仓库](https://github.com/ARM-software/CMSIS_5)

**HardFault CFSR 异常栈**

版本 5.9.0 · Git depth=1 · 2b7495b8535bdcb306dac29b9ded4cfb679d7e5c  
父仓库 6,807 个文件，LFS 指针 0 个。许可证初筛为 Apache-2.0。LICENSE.txt（本地档案）

## 阅读顺序

- CMSIS/Core/Include/core_cm4.h（本地档案） · L455 · `CFSR`
- CMSIS/Core/Include/core_cm4.h（本地档案） · L458 · `MMFAR`
- CMSIS/Core/Include/core_cm4.h（本地档案） · L459 · `BFAR`
- CMSIS/Core/Include/core_cm4.h（本地档案） · L646 · `SCB_CFSR_BFARVALID_Msk`

行号按本地快照从 1 起算，可能定位到调用点或声明。先看上下文、条件编译和实际调用关系。

## 源码观察

SCB 寄存器布局给出故障类型、访存地址和地址有效位。地址寄存器单独出现数值不能证明这次故障的访问地址。

## 步兵 C 板适配建议

沿 Src/stm32f4xx_it.c 找异常入口，对照本队 Drivers 下的头文件。规划保留 CFSR、HFSR、EXC_RETURN、PC、LR 和构建标识。按 MSP/PSP 与浮点扩展帧解析，先验证栈边界。

## 离线验证设计

拿已有异常快照对照同一 AXF 和 MAP。有效位未置时显示未知，非精确总线错误不把堆栈 PC 当作唯一故障指令。

以上是源码静态核读与建议用例。未运行完整上游工程或在 C 板验证。先保留原始输入、初值、时间单位、端口对应和基线输出，明确由谁批准误差容限，不满足时撤销候选方案。

## 断网复算单

从知识库根目录执行。先通过下列命令查实际文件，再按行区间核实分支。命中注释或声明时继续追踪定义与调用者。

    python -I -X utf8 tools/search.py --code SCB_CFSR_BFARVALID_Msk --id 04 --path "02_sources/04_CMSIS_5/CMSIS/Core/Include/core_cm4.h" --context 3 --json

1. **读实现**　core_cm4.h（本地档案），行 455-459,645-660。读取转储副本的 CFSR，再掩码判断 BFARVALID、PRECISERR 和 IMPRECISERR。异常帧解析还要确认是否发生入栈失败。
2. **构造输入**　用离线字典分别放 CFSR=0x8200 和 0x0400，两次 BFAR 都填 0x20000010。
3. **验收与异常定位**　第一例可报告精确总线故障与有效地址。第二例只能报告非精确总线故障，不归因到旧 BFAR 或单条 PC。若解码相同，查位偏移和端序。
4. **回到本队**　打开 本地对照文件（本地档案），核对实际目标、单位、调用时机和编译开关。把观测值、基线、候选值和失配原因填入[记录单](../04_reference/offline.md)。对照文件只作定位，未必实现同一算法。

上面的输入是分析用例，预期来自分支推演，不是实车数据。若对照失败，保留原始输入和旧版本，停止迁移并定位最早偏离的一步。

## 对应手册

- 08. AI 开发执行流程
- 17. 版本交付、知识传承与 AI 接手

- 离线 core_cm4.h（本地档案） · [上游](https://github.com/ARM-software/CMSIS_5/blob/5.9.0/CMSIS/Core/Include/core_cm4.h)

## 依赖边界

未发现 .gitmodules。

逐文件清单（本地档案） · [版本与来源](../05_index/projects.json)
