# 底盘交付包离线入口

## 日常使用入口

- [整车电控软件技术手册（精简版）](docs/RM整车电控软件技术手册（精简版）.md)
- [步兵 rcseq 训练与四轮诊断专项](docs/步兵rcseq训练与四轮诊断专项.md)
- [四轮诊断候选独立归档（仅离线验证）](candidates/rcseq-wheelmix-diag/README.md)
- [整车电控历史归档索引](docs/整车电控历史归档索引.md)


- [最终交付汇报](最终交付汇报.md)
- [最新手册](docs/RM机甲大师整车电控软件技术手册（最终交付版）.md)，本次验收见第 13.14.15 节。
- [当前训练版源码摘录](source/current/)，包括交接、日志、PID、CAN 入口、Keil 工程配置和 MAP。源码摘录供查阅，不能作为完整工程重新编译。
- 文件校验（本地档案）

## 解析归档日志

准备 Python 3。解析只用标准库，无需 Keil、DAP、网络或原工作区。从交付包根目录运行：

```powershell
python -B tools/parse_delivery.py ground_center_run12 parsed/run12
python -B tools/parse_delivery.py hoblock_run02 parsed/historical-block
```

输出目录应是新目录。可用前缀见 [验收日志](logs/acceptance/) 和 [历史日志](logs/history/)。输出 main.csv、main.json、handover.csv 和 rcbreak.json。主日志核对原始双份、地址、HEX 校验及记录完整性，CHO1 与断点数据按同轮和首次保护记录核对。无法确认的时间戳、输入变化或采样质量按报告中的标志解释。历史日志无独立 RC 断点区。包内没有 SYNC 数据，不能据这批归档重新核对 HO_ACK 同拍 W。旧版完整工程、20 个第三方仓库及控制实验的完整环境仍属于原知识库，包内复制了手册直接引用且可读取的资料。

`rcseq_run07` 的 DWT 时间戳重复，严格解析器会拒绝计时。交付解析入口在校验记录 CRC 后仅按控制拍导出该轮主日志，不输出耗时。
