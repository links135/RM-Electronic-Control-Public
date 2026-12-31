# 四轮诊断 MAP 核对记录

对应 rcseq-wheelmix-diag 的 840 行构建，已经离线核对。这份摘录随交付包携带，实际连接时仍以板上对应构建的原始 MAP 为准。

| 项目 | 值 |
|---|---|
| g_wheelmix_request | 0x20000284，4 字节 |
| g_wheelmix | 0x10000000，63864 字节 |
| 导出闭区间 | 0x10000000 至 0x1000F977 |
| 结构尺寸 | 24 + 840 × 76 = 63864 字节 |
| 格式 | magic 0x32584D57，stride 1 |

- AXF SHA-256  a2075c51b0805fec4d9168001a4dfb46b942bd5e0ec8d4f74f9992a0d25f19af
- HEX SHA-256  111c93a5b963e31805cf2aa77e3e2fa37d2bd8b1a2905806eb4eca2c1199f893
- MAP SHA-256  a46051651d5fcf0a6a1f7f1f099deb764ff2f599ccd3934baa27b22edee0696d

[归档 MAP](../candidates/rcseq-wheelmix-diag/build/chassis_task.map) · [返回步兵专项](步兵rcseq训练与四轮诊断专项.md)

候选 HEX、AXF、MAP 和必要源码随交付包独立归档。离线已验证合成的 63864 字节 A/B 导出能够解析；错试次、两份不一致会被拒绝。合成数据无实车含义。
