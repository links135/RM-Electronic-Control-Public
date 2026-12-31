# 从空目录重建 rcseq 训练版

本目录保存与训练交付对应的完整工程和编译输入。打开 [Keil 工程](project/MDK-ARM/chassis_task.uvprojx)，目标选择 chassis_task。推荐复现环境为 Windows、Keil MDK 5.39、ARM Compiler 5.06 update 7 build 960、STM32F4xx_DFP 2.15.0。项目自带本次编译使用的 HAL、CMSIS 头、FreeRTOS、USB、启动文件和用户源码。Keil、ARMCC 及器件包通过授权的安装渠道准备。见 [Keil 器件包版本](https://www.keil.arm.com/packs/stm32f4xx_dfp-keil/versions/)。

复制 project 到可写目录，在 MDK-ARM 目录下全量构建，Keil 路径按本机实际安装修改。

~~~powershell
& 'UV4.exe' -r chassis_task.uvprojx -t chassis_task -o archive_build.log
~~~

[临时目录构建日志](verification/archive_build.log)显示零错误、零警告。生成的 HEX 与[训练交付 HEX](../../delivery/firmware/chassis_task.hex)逐字节相同，AXF 文件字节有差异。调试时配对使用同一构建的 AXF 和 MAP。此流程仅重建和阅读，硬件连接与烧录按对应队内规程执行。

[源码逐步导读](代码导读.md)解释关键函数、参数和证据如何对应。归档源文件按原字节留存，部分中文注释需以 GBK 打开。

仓库发布 HEX，带工作区路径的 AXF 留在本地。需要符号时按本页重新编译。

公开版复建前，请从原版本的 CMSIS-DSP 库包获取 arm_cortexM4lf_math.lib，放入 project/math。厂商预编译库包含构建路径，公开仓库保留工程源码与依赖位置。
