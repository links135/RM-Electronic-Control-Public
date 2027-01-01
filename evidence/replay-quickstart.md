# 从首页波形到自己复算

用普通 Windows 电脑即可。准备 Python 3 和 PowerShell。复算会读取日志 HEX，训练固件 HEX 供实车部署时使用。

## 1. 下载并解压

打开 [Release](https://github.com/links135/RM-Electronic-Control-Public/releases/tag/rcseq-repro-v1)，向下找到 **Assets**，点 `rcseq-measurement-replay.zip`。右键下载的 ZIP，点 **全部解压缩**。进入能同时看到 `README.md`、`delivery` 和 `evidence` 的目录。在资源管理器地址栏输入 `powershell`，按 Enter。

如需验证下载，在 ZIP 所在目录运行 `Get-FileHash .\rcseq-measurement-replay.zip -Algorithm SHA256`，与 Release 的 `SHA256SUMS.txt` 中同名条目核对。

## 2. 解析两轮架空日志

先运行 `python --version`。如果电脑只识别 `py`，把下文每条命令开头的 `python` 换成 `py -3`。每条命令单独粘贴并执行。

```powershell
python -B delivery/tools/parse_trace.py evidence/handover-before/live_center02_main_A.hex 0x2000918C before.csv evidence/handover-before/live_center02_main_B.hex
python -B delivery/tools/parse_trace.py evidence/antireverse-after/antirev_center01_main_A.hex 0x200091A4 after.csv evidence/antireverse-after/antirev_center01_main_B.hex
```

A、B 是同一次试验的两份独立导出，解析器会核对两份内容。命令末尾的报告中可看到档位从 2 变为 3，`before.csv` 对应加入低速保护前的 `live_center02`，`after.csv` 对应加入后的 `antirev_center01`。两轮均为架空、摇杆居中退档，均已有平滑交接。重复执行时使用新输出文件名或重新解压到空目录。

## 3. 重绘波形并核对数字

首次绘图先安装 matplotlib。安装需要联网，解析 CSV 本身用 Python 标准库。Windows 常见的微软雅黑可用于中文标签，其他系统可安装 Noto Sans CJK SC。

```powershell
python -m pip install matplotlib
python -B evidence/plot_wheel0_crossing.py before.csv after.csv rebuilt.png
```

用图片查看器打开 `rebuilt.png`，与解压包中的 `evidence/wheel0-crossing.png` 对照。图横轴 0 是本轮首次记录到 −5 rpm 的控制样本。CSV 的 `rpm` 是转速反馈，`out2` 是同一行的电流指令原始值。`elapsed_us` 是 CSV 自身的时间轴，绘图会把每轮分别平移到对应的 −5 rpm 样本。

| 要核对的值 | live_center02 | antirev_center01 |
|---|---:|---:|
| 首个 −5 rpm 样本的 out2 | −800 | 0 |
| 图示窗口的最低 rpm | −55 | −17 |
| 解析器的数据质量评级 | B | C |

绘图命令为每轮输出两组 `(时间 ms, rpm, out2)`，依次对应首个 −5 rpm 样本和图中最低转速样本。字体或 matplotlib 版本差异会改变图像文件，复算以四个标注数值为准。

## 4. 单独复算第 12 轮地面验收

```powershell
python -B delivery/tools/parse_delivery.py ground_center_run12 ground12
```

原始导出在 `delivery/logs/acceptance/`，结果在 `ground12/`。在 `main.json` 核对试次和档位事件，在 `main.csv` 查看轮 0 数据，在 `handover.csv` 查看交接记录。该轮是约 3100 rpm 的 rcseq 地面验收，首页对照图使用前述两轮架空试次。
