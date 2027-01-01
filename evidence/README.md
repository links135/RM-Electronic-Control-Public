# 小陀螺退档后底盘短时反向摆动的原始取证

首次解析可从[15 分钟离线练习](../15分钟离线练习.md)开始，用训练版地面第 12 轮练习事件识别。

先看[处理过程与带注释代码](小陀螺退档反向摆动处理过程与代码.md)。

以下资料属于不同固件和试次。每个结论注明其证据来源。

| 证据 | 用途 |
|---|---|
| [sync03](sync03/) | 同步 V2.7 复现；在原切换逻辑下核对航向误差、W、四轮目标与轮 0 反馈 |
| [handover-before](handover-before/) | 已含平滑交接、未加低速保护的架空对照，轮 0 过零仍有输出残留 |
| [antireverse-after](antireverse-after/) | 增加低速保护后的架空对照，轮 0 首次 −5 rpm 的指令由 −800 变为 0，最低转速由 −55 变为 −17 rpm |
| [first-follow](first-follow/) | 独立试次记录 HO_ACK 同拍 W=0，历史导出文件按原样保存 |
| [训练版验收原始日志](../delivery/logs/acceptance/) | 带平移、快速切档及约 3100 rpm 的三轮地面居中退档 |
| [历史 HO_BLOCK](../delivery/logs/history/) | 另查偶发保护，不将其与反摆结论合并 |

从仓库根目录复算 sync03。地址由该试次 HEX 校验，分析其他试次时，按该试次配套的导出地址填写。输出文件须新建。

~~~powershell
python -B delivery/tools/parse_trace_sync.py evidence/sync03/sync03_main_A.hex evidence/sync03/sync03_main_B.hex 0x20008e04 evidence/sync03/sync03_sync_A.hex evidence/sync03/sync03_sync_B.hex 0x20017bdc sync03_new.csv
~~~

已附复算输出，便于直接阅读。架空对照两版各一轮，且都已采用平滑交接。地面验收采用现场车体观察和轮端日志。车体偏航角待独立测量，轮速和指令方向按对应的采集窗口判读。
