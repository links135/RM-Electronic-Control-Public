# 步兵全向轮从小陀螺退档后反转

[项目目录](../README.md) · 手册 13.14（本地档案）

|顺序|本队证据|外部对照|结论边界|
|---|---|---|---|
|1|模式（本地档案）、板间接收（本地档案） 的 s1、序号和接收年龄|[官方设备检测](../03_guides/10_Development-Board-C-Examples.md)、[覆写队列](../03_guides/07_FreeRTOS-Kernel.md)|接收连续不保证内容新鲜。无上游时间戳时不推断射频延迟|
|2|四轮目标（本地档案） 与 target_zero_ms|[北极熊](../03_guides/01_StandardRobotpp.md)、[全向轮](../03_guides/06_CBoard_Omni_Chassis.md)|W 已清但轮目标仍非零，核对平移、跟随和距离控制。不能把麦轮符号表直接移用|
|3|PID（本地档案） 的 sum1、sum2、out1、out2 与 rpm|[跃鹿 Gitee](../03_guides/02_basic_framework.md)、[跃鹿 GitHub](../03_guides/08_basic_framework.md)|制动力矩反向不等于轮速反转。目标已零后看轮速过零与积分持续方向|
|4|日志解读（本地档案） 的事件上下界和过零后覆盖|[HAL](../03_guides/12_stm32f4xx-hal-driver.md)、[回放](../03_guides/16_rosbag2.md)|只用有效 A 级且允许定量的记录比较角度。单轮与整车方向需要四轮、车体角速度或同步录像互证|

## 两个跃鹿版本如何选择

对五个同路径文件消除 CRLF 与 LF 的差异后，modules/algorithm/QuaternionEKF.c、application/chassis/chassis.c 内容相同。modules/algorithm/controller.c、modules/motor/DJImotor/dji_motor.c、modules/can_comm/can_comm.c 不同。GitHub 快照增加 PIDClear 并更新时基，发送组的配置字段也与 Gitee 不同。不要跨版本拼接头文件，不能把同源代码算作两套独立验证。

## 交付要求

记录输入文件摘要、样本周期、轮序与正方向、手册版本、所用仓库编号和提交号。分别写观察事实、候选原因、仍缺证据和下一项最小验证。本次未对实车作出归因。
