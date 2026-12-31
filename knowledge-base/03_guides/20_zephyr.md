# 20　Zephyr NVS

[总目录](../README.md) · 源码根目录（本地档案） · 整车手册（本地档案） · [原仓库](https://github.com/zephyrproject-rtos/zephyr)

**参数保存 掉电恢复 校验**

版本 v4.2.0 · ZIP · 413b789deb391d3a37d06b463288a5fe765ee57e  
父仓库 48,345 个文件，LFS 指针 0 个。许可证初筛为 Apache-2.0。LICENSE（本地档案）

## 阅读顺序

- subsys/fs/nvs/nvs.c（本地档案） · L445 · `nvs_flash_wrt_entry`
- subsys/fs/nvs/nvs.c（本地档案） · L1064 · `ssize_t nvs_write`
- subsys/fs/nvs/nvs.c（本地档案） · L1204 · `ssize_t nvs_read_hist`

行号按本地快照从 1 起算，可能定位到调用点或声明。先看上下文、条件编译和实际调用关系。

## 源码观察

写入路径先写数据，失败直接返回。成功后再生成带 CRC8 的元数据并写入。数据 CRC 为可选配置，元数据校验不能直接替代载荷校验。

## 步兵 C 板适配建议

只借鉴提交顺序。按 F407 实际扇区、链接脚本和 Bootloader 边界重新设计，不复制 Zephyr 的地址和驱动。参数含版本、长度、序号、范围、载荷校验和最后提交标志。

## 离线验证设计

在内存镜像模拟逐步中断写入、损坏载荷、版本不兼容和序号回绕。恢复只能选择完整且合法的记录，否则回到已批准默认值。Twister 主线测试文档另存于 04_reference。

以上是源码静态核读与建议用例。未运行完整上游工程或在 C 板验证。先保留原始输入、初值、时间单位、端口对应和基线输出，明确由谁批准误差容限，不满足时撤销候选方案。

## 断网复算单

从知识库根目录执行。先通过下列命令查实际文件，再按行区间核实分支。命中注释或声明时继续追踪定义与调用者。

    python -I -X utf8 tools/search.py --code nvs_flash_wrt_entry --id 20 --path "02_sources/20_zephyr/subsys/fs/nvs/nvs.c" --context 3 --json

1. **读实现**　nvs.c（本地档案），行 445-473,1165-1180。将 nvs_flash_data_wrt、可选数据 CRC、nvs_ate_crc8_update 和 nvs_flash_ate_wrt 按顺序标记。先写载荷再写提交元数据。
2. **构造输入**　用内存模型保留旧值 A，写新值 B 时在写数据前、数据后但元数据前、元数据有效后三处模拟中断。
3. **验收与异常定位**　按提交协议分别期望恢复 A、A、B。载荷破坏另测数据校验，不能用 ATE 校验代替载荷验证。不要在本车 Flash 上做破坏性演练。
4. **回到本队**　打开 本地对照文件（本地档案），核对实际目标、单位、调用时机和编译开关。把观测值、基线、候选值和失配原因填入[记录单](../04_reference/offline.md)。对照文件只作定位，未必实现同一算法。

上面的输入是分析用例，预期来自分支推演，不是实车数据。若对照失败，保留原始输入和旧版本，停止迁移并定位最早偏离的一步。

## 对应手册

- 15. 控制算法、车型迁移与资源预算
- 16. 从代码评审到可复算记录
- 17. 版本交付、知识传承与 AI 接手

- 离线 twister-main.rst（本地档案） · [上游](https://github.com/zephyrproject-rtos/zephyr/blob/main/doc/develop/twister/index.rst)
- 离线 nvs.c（本地档案） · [上游](https://github.com/zephyrproject-rtos/zephyr/blob/v4.2.0/subsys/fs/nvs/nvs.c)

## 依赖边界

未发现 .gitmodules。

逐文件清单（本地档案） · [版本与来源](../05_index/projects.json)
