# 08　跃鹿 GitHub 开发线

[总目录](../README.md) · 源码根目录（本地档案） · 整车手册（本地档案） · [原仓库](https://github.com/HNUYueLuRM/basic_framework)

**PIDClear 串级控制 积分 姿态 EKF**

版本 master · Git depth=1 · 27b903b615b3bf8bbb7b3f404baf0b36ed6d3080  
父仓库 521 个文件，LFS 指针 0 个。许可证初筛为 MIT。LICENSE（本地档案）

## 阅读顺序

- modules/algorithm/controller.c（本地档案） · L215 · `PIDClear`
- modules/algorithm/controller.c（本地档案） · L147 · `PIDCalculate`
- modules/motor/DJImotor/dji_motor.c（本地档案） · L233 · `void DJIMotorControl`
- modules/algorithm/QuaternionEKF.c（本地档案） · L56 · `ChiSquareTestThreshold`

行号按本地快照从 1 起算，可能定位到调用点或声明。先看上下文、条件编译和实际调用关系。

## 源码观察

PIDClear 同时清积分、误差、输出历史并刷新 DWT。DJIMotorControl 按配置串接角度、速度和电流环。四元数 EKF 还有创新一致性检查。

## 步兵 C 板适配建议

区分控制权切换和正常停车。前者讨论是否重置历史，后者应避免抹掉制动状态。对本队两次 PID 调用分别观察 SumError 和 Out，先按原参数回放再改单项。

## 离线验证设计

比较长时间失能后重新接管、快速退档和带平移退档。首拍 dt 不能包含整个失能期。按 V2.6 先筛有效记录，再比较反向峰值与停止时间。

以上是源码静态核读与建议用例。未运行完整上游工程或在 C 板验证。先保留原始输入、初值、时间单位、端口对应和基线输出，明确由谁批准误差容限，不满足时撤销候选方案。

## 断网复算单

从知识库根目录执行。先通过下列命令查实际文件，再按行区间核实分支。命中注释或声明时继续追踪定义与调用者。

    python -I -X utf8 tools/search.py --code PIDClear --id 08 --path "02_sources/08_basic_framework/modules/algorithm/controller.c" --context 3 --json

1. **读实现**　controller.c（本地档案），行 147-166,215-226。列清重置范围。PIDClear 刷新 DWT 并清输出和误差历史，不能据此推断所有反馈历史都被清理。分别对照角度、速度、电流环启用位。
2. **构造输入**　在主机替身中将 Iout、Last_Err、Last_Output 置非零，模拟失能 500 ms，清理后 1 ms 再执行计算。
3. **验收与异常定位**　已列状态应清零，下一拍应按约 1 ms 而非 501 ms 更新。若启动尖峰仍在，分别看参考突变、微分首拍和第二遍 PID。
4. **回到本队**　打开 本地对照文件（本地档案），核对实际目标、单位、调用时机和编译开关。把观测值、基线、候选值和失配原因填入[记录单](../04_reference/offline.md)。对照文件只作定位，未必实现同一算法。

上面的输入是分析用例，预期来自分支推演，不是实车数据。若对照失败，保留原始输入和旧版本，停止迁移并定位最早偏离的一步。

## 主机离线实验

跃鹿 hnu_limit hnu_variable hnu_dfilter 变速积分 测量微分 hnu_ekf · [参数和判据](../06_control_lab_v7/README.md) · 结果（本地档案） · [AI 数据](../05_index/control_lab.json)。仅运行提取函数，未上板。


## 对应手册

- 03. 调电机与 PID 改进
- 04. 滤波、姿态解算与台架云台
- 06. 开源阅读顺序
- 10. 高关注开源项目对照与复用方法
- 14. 从零设计电控软件：可直接复用的接口约定

- 离线 08_basic_framework（本地档案） · [上游](https://github.com/HNUYueLuRM/basic_framework)
- 离线 QuaternionEKF.c（本地档案） · [上游](https://github.com/HNUYueLuRM/basic_framework/blob/master/modules/algorithm/QuaternionEKF.c)
- 离线 controller.c（本地档案） · [上游](https://github.com/HNUYueLuRM/basic_framework/blob/master/modules/algorithm/controller.c)
- 离线 can_comm.c（本地档案） · [上游](https://github.com/HNUYueLuRM/basic_framework/blob/master/modules/can_comm/can_comm.c)
- 离线 daemon.c（本地档案） · [上游](https://github.com/HNUYueLuRM/basic_framework/blob/master/modules/daemon/daemon.c)
- 离线 ins_task.c（本地档案） · [上游](https://github.com/HNUYueLuRM/basic_framework/blob/master/modules/imu/ins_task.c)
- 离线 message_center.c（本地档案） · [上游](https://github.com/HNUYueLuRM/basic_framework/blob/master/modules/message_center/message_center.c)
- 离线 dji_motor.c（本地档案） · [上游](https://github.com/HNUYueLuRM/basic_framework/blob/master/modules/motor/DJImotor/dji_motor.c)

## 依赖边界

未发现 .gitmodules。

逐文件清单（本地档案） · [版本与来源](../05_index/projects.json)
