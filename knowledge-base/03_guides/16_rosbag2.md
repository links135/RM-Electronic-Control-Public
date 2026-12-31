# 16　rosbag2

[总目录](../README.md) · 源码根目录（本地档案） · 整车手册（本地档案） · [原仓库](https://github.com/ros2/rosbag2)

**回放 数据同步 时间顺序**

版本 下载时默认分支 · ZIP · 1d1748f611d343f419116022a7806620f96398f6  
父仓库 652 个文件，LFS 指针 0 个。许可证初筛为 Apache-2.0。LICENSE（本地档案） · NOTICE（本地档案）

## 阅读顺序

- rosbag2_cpp/src/rosbag2_cpp/readers/sequential_reader.cpp（本地档案） · L175 · `SequentialReader::set_read_order`
- rosbag2_cpp/src/rosbag2_cpp/readers/sequential_reader.cpp（本地档案） · L184 · `SequentialReader::has_next`
- rosbag2_cpp/src/rosbag2_cpp/readers/sequential_reader.cpp（本地档案） · L208 · `SequentialReader::read_next`

行号按本地快照从 1 起算，可能定位到调用点或声明。先看上下文、条件编译和实际调用关系。

## 源码观察

顺序读取器区分存储后端、消息转换和文件切换。has_next 检查当前分片，必要时转下一片或按反序回退。

## 步兵 C 板适配建议

运行在上位机，板端保留原始计数器。将 V2.6 CSV、CAN 接收时间和录像事件映射到同一时间轴，记录时钟来源、单位、偏移和漂移。

## 离线验证设计

用两个共同事件核对起止偏移，跨分片检查序号重复、间隙和逆序。无法配准时仅报告各自时钟下的相对时间，不推断链路单程延迟。

以上是源码静态核读与建议用例。未运行完整上游工程或在 C 板验证。先保留原始输入、初值、时间单位、端口对应和基线输出，明确由谁批准误差容限，不满足时撤销候选方案。

## 断网复算单

从知识库根目录执行。先通过下列命令查实际文件，再按行区间核实分支。命中注释或声明时继续追踪定义与调用者。

    python -I -X utf8 tools/search.py --code has_next --id 16 --path "02_sources/16_rosbag2/rosbag2_cpp/src/rosbag2_cpp/readers/sequential_reader.cpp" --context 3 --json

1. **读实现**　sequential_reader.cpp（本地档案），行 175-222。观察 storage_、read_order_.reverse 及当前分片是否耗尽。时间戳仅用于设备间校时，分片出队顺序不能证明物理先后。
2. **构造输入**　在支持顺序切换的替身里放 [A,B]、空分片、[C]，按正序读取，并测试未 open 就调用。
3. **验收与异常定位**　应跨过空分片得到 A B C 各一次，未打开时进入异常路径。若跨源时间冲突保留原序号再做时钟拟合。
4. **回到本队**　打开 本地对照文件（本地档案），核对实际目标、单位、调用时机和编译开关。把观测值、基线、候选值和失配原因填入[记录单](../04_reference/offline.md)。对照文件只作定位，未必实现同一算法。

上面的输入是分析用例，预期来自分支推演，不是实车数据。若对照失败，保留原始输入和旧版本，停止迁移并定位最早偏离的一步。

## 对应手册

- 16. 从代码评审到可复算记录

- 离线 16_rosbag2（本地档案） · [上游](https://github.com/ros2/rosbag2)

## 依赖边界

未发现 .gitmodules。

逐文件清单（本地档案） · [版本与来源](../05_index/projects.json)
