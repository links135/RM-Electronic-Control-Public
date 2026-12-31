# 12　STM32F4 HAL 驱动

[总目录](../README.md) · 源码根目录（本地档案） · 整车手册（本地档案） · [原仓库](https://github.com/STMicroelectronics/stm32f4xx-hal-driver)

**bxCAN 邮箱 0x200 丢帧**

版本 v1.7.6 · ZIP · f2aeb9ebc325f19912c1dd2c84fd36a8335c1bff  
父仓库 200 个文件，LFS 指针 0 个。许可证初筛为 BSD-3-Clause。License.md（本地档案）

## 阅读顺序

- Src/stm32f4xx_hal_can.c（本地档案） · L1250 · `HAL_StatusTypeDef HAL_CAN_AddTxMessage`
- Src/stm32f4xx_hal_can.c（本地档案） · L1450 · `uint32_t HAL_CAN_IsTxMessagePending`
- Src/stm32f4xx_hal_can.c（本地档案） · L1723 · `void HAL_CAN_IRQHandler`

行号按本地快照从 1 起算，可能定位到调用点或声明。先看上下文、条件编译和实际调用关系。

## 源码观察

发送 API 先检查控制器与邮箱状态，写标识、长度和数据后请求发送。请求返回、邮箱完成、总线成功与电调执行是不同证据。

## 步兵 C 板适配建议

以工程 Drivers 内 HAL 为准，对照 modules/motor/DJmotor/CAN_receive.c。标记请求时刻、返回码、邮箱及错误状态。不得用忙等阻塞底盘任务。

## 离线验证设计

模拟邮箱满和提交失败。按 V2.6 的 t_req、t_ret 复核耗时，缺外部 CAN 时只能报告提交结果，不能推断具体上总线时间。

以上是源码静态核读与建议用例。未运行完整上游工程或在 C 板验证。先保留原始输入、初值、时间单位、端口对应和基线输出，明确由谁批准误差容限，不满足时撤销候选方案。

## 断网复算单

从知识库根目录执行。先通过下列命令查实际文件，再按行区间核实分支。命中注释或声明时继续追踪定义与调用者。

    python -I -X utf8 tools/search.py --code HAL_CAN_AddTxMessage --id 12 --path "02_sources/12_stm32f4xx-hal-driver/Src/stm32f4xx_hal_can.c" --context 3 --json

1. **读实现**　stm32f4xx_hal_can.c（本地档案），行 1250-1305,1450-1470。用主机寄存器替身捕获 State、TSR 的 TME 与 CODE、返回码、pTxMailbox 和请求位。调用者只在成功分支使用邮箱输出。
2. **构造输入**　构造 LISTENING 状态，先将所有 TME 置零，再仅给邮箱 1 空闲且 CODE=1。
3. **验收与异常定位**　首例应拒绝，第二例成功时返回掩码 0x2。提交后仍需独立完成证据。失败后若沿用旧掩码，查调用者对返回值的处理。
4. **回到本队**　打开 本地对照文件（本地档案），核对实际目标、单位、调用时机和编译开关。把观测值、基线、候选值和失配原因填入[记录单](../04_reference/offline.md)。对照文件只作定位，未必实现同一算法。

上面的输入是分析用例，预期来自分支推演，不是实车数据。若对照失败，保留原始输入和旧版本，停止迁移并定位最早偏离的一步。

## 对应手册

- 09. 通信与整车联调执行流程
- 13. 开发调试操作单
- 17. 版本交付、知识传承与 AI 接手

- 离线 stm32f4xx_hal_can.c（本地档案） · [上游](https://github.com/STMicroelectronics/stm32f4xx-hal-driver/blob/v1.7.6/Src/stm32f4xx_hal_can.c)

## 依赖边界

未发现 .gitmodules。

逐文件清单（本地档案） · [版本与来源](../05_index/projects.json)
