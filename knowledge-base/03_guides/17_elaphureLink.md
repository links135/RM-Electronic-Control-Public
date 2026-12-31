# 17　elaphureLink

[总目录](../README.md) · 源码根目录（本地档案） · 整车手册（本地档案） · [原仓库](https://github.com/windowsair/elaphureLink)

**无线 DAP Keil 无复位 附加**

版本 master · ZIP · e7382538766c82121e43cf97352ee31fd23bbf78  
父仓库 913 个文件，LFS 指针 0 个。许可证初筛为 BSD-2-Clause，另查 CMSIS-DAP EULA 和第三方条款。License.md（本地档案）

## 阅读顺序

- elaphureLinkAGDI/DbgCM/COLLECT.H（本地档案） · L47 · `#define DBGCM_WITHOUT_STOP`
- elaphureLinkAGDI/DbgCM/COLLECT.H（本地档案） · L46 · `DBGCM_DS_MONITOR`
- elaphureLinkProxy/proxy.cpp（本地档案） · L6 · `class ProxyManager`
- elaphureLinkProxy/proxy.cpp（本地档案） · L26 · `is_proxy_running`

行号按本地快照从 1 起算，可能定位到调用点或声明。先看上下文、条件编译和实际调用关系。

## 源码观察

宏声明支持 without Stop，并依赖调试监视功能。代理连接状态与目标是否持续运行要分别验证。这份代码无法证明 Horco 驱动实际执行了什么。

## 步兵 C 板适配建议

不上板移植。仅核对独立 chassis_capture 工程、探针序号、自动更新 Flash、启动脚本及运行控制。先用 tools/check_capture.py 离线检查，不替换驱动。

## 离线验证设计

获准联调后对比 heartbeat、uptime、run_id，状态 3 才可两次独立 SAVE。任一复位迹象或异常停机都应保留记录并停止本次采集。文件相同不证明独立读取。

以上是源码静态核读与建议用例。未运行完整上游工程或在 C 板验证。先保留原始输入、初值、时间单位、端口对应和基线输出，明确由谁批准误差容限，不满足时撤销候选方案。

## 断网复算单

从知识库根目录执行。先通过下列命令查实际文件，再按行区间核实分支。命中注释或声明时继续追踪定义与调用者。

    python -I -X utf8 tools/search.py --code DBGCM_WITHOUT_STOP --id 17 --path "02_sources/17_elaphureLink/elaphureLinkAGDI/DbgCM/COLLECT.H" --context 3 --json

1. **读实现**　COLLECT.H（本地档案），行 45-55。先核对编译特性依赖，再读 proxy.cpp 中 client_ 和套接字状态。独立观察芯片运行证据，不用网络连接成功替代 CPU 状态。
2. **构造输入**　对照宏组合 WITHOUT_STOP=1 且 DS_MONITOR=0，以及两者均为 1；用既有离线记录模拟 uptime 倒退。
3. **验收与异常定位**　第一组命中编译保护，第二组仅满足该保护。若 uptime 回退且不能解释为回绕，标记可能复位，中止对该次连续性的判断。
4. **回到本队**　打开 本地对照文件（本地档案），核对实际目标、单位、调用时机和编译开关。把观测值、基线、候选值和失配原因填入[记录单](../04_reference/offline.md)。对照文件只作定位，未必实现同一算法。

上面的输入是分析用例，预期来自分支推演，不是实车数据。若对照失败，保留原始输入和旧版本，停止迁移并定位最早偏离的一步。

## 对应手册

- 13. 开发调试操作单

- 离线 COLLECT.H（本地档案） · [上游](https://github.com/windowsair/elaphureLink/blob/master/elaphureLinkAGDI/DbgCM/COLLECT.H)

## 依赖边界

未发现 .gitmodules。

逐文件清单（本地档案） · [版本与来源](../05_index/projects.json)
