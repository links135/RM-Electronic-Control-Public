# 03　CMSIS-DSP

[总目录](../README.md) · 源码根目录（本地档案） · 整车手册（本地档案） · [原仓库](https://github.com/ARM-software/CMSIS-DSP)

**二阶滤波 DF2T IIR**

版本 main · Git depth=1 · 6c27d38bd524ad829e20b2f95d6e792bea6b9b52  
父仓库 6,695 个文件，LFS 指针 0 个。许可证初筛为 Apache-2.0。LICENSE（本地档案）

## 阅读顺序

- Source/FilteringFunctions/arm_biquad_cascade_df2T_f32.c（本地档案） · L53 · `arm_biquad_cascade_df2T_f32`
- Source/FilteringFunctions/arm_biquad_cascade_df2T_f32.c（本地档案） · L308 · `d1 = pState`

行号按本地快照从 1 起算，可能定位到调用点或声明。先看上下文、条件编译和实际调用关系。

## 源码观察

每节用两个延迟状态。y=b0·x+d1，下一拍 d1=b1·x+a1·y+d2，d2=b2·x+a2·y。看标量路径和每节末的状态回写。

## 步兵 C 板适配建议

用实际采样率设计系数。若设计工具分母采用 1+a1z⁻¹+a2z⁻²，先按 a0 归一化，再反转反馈系数符号。各轮独立状态，确认现有 arm_math.h 和链接库配套。

## 离线验证设计

冲激、阶跃、静止噪声和回中片段各跑一次。比较整块和分块输出、峰值误差与相位滞后。不要让降噪掩盖真实过零。

以上是源码静态核读与建议用例。未运行完整上游工程或在 C 板验证。先保留原始输入、初值、时间单位、端口对应和基线输出，明确由谁批准误差容限，不满足时撤销候选方案。

## 断网复算单

从知识库根目录执行。先通过下列命令查实际文件，再按行区间核实分支。命中注释或声明时继续追踪定义与调用者。

    python -I -X utf8 tools/search.py --code pState --id 03 --path "02_sources/03_CMSIS-DSP/Source/FilteringFunctions/arm_biquad_cascade_df2T_f32.c" --context 3 --json

1. **读实现**　arm_biquad_cascade_df2T_f32.c（本地档案），行 308-329,394-402。每个二阶节依次核对 b0 b1 b2 a1 a2 及 d1 d2。状态需跨块延续且不能跨轮共用。
2. **构造输入**　单节系数 [0.5,0,0,0.5,0]、状态全零，给 [1,0,0,0]，整块与两块各算一次。
3. **验收与异常定位**　两次都应输出 [0.5,0.25,0.125,0.0625]。后半段全零说明状态被重置，交替变号先查反馈符号。
4. **回到本队**　打开 本地对照文件（本地档案），核对实际目标、单位、调用时机和编译开关。把观测值、基线、候选值和失配原因填入[记录单](../04_reference/offline.md)。对照文件只作定位，未必实现同一算法。

上面的输入是分析用例，预期来自分支推演，不是实车数据。若对照失败，保留原始输入和旧版本，停止迁移并定位最早偏离的一步。

## 主机离线实验

CMSIS FIR9 FIR15 DF2T30 滤波与 EKF 矩阵 · [参数和判据](../06_control_lab_v7/README.md) · 结果（本地档案） · [AI 数据](../05_index/control_lab.json)。仅运行提取函数，未上板。


## 对应手册

- 04. 滤波、姿态解算与台架云台
- 06. 开源阅读顺序
- 10. 高关注开源项目对照与复用方法

- 离线 03_CMSIS-DSP（本地档案） · [上游](https://github.com/ARM-software/CMSIS-DSP)
- 离线 arm_biquad_cascade_df2T_f32.c（本地档案） · [上游](https://github.com/ARM-software/CMSIS-DSP/blob/main/Source/FilteringFunctions/arm_biquad_cascade_df2T_f32.c)

## 依赖边界

未发现 .gitmodules。

逐文件清单（本地档案） · [版本与来源](../05_index/projects.json)
