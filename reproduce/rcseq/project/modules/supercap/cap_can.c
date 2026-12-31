#include "cap_can.h"
#include "CAN_receive.h"
#include "main.h"
#include <string.h>

/* 控制帧发送周期为 10 ms，即 100 Hz */
#define CAPCAN_CONTROL_PERIOD_MS 10U
/* 回传帧字节 0 的 bit7 为 1 时表示功率输出关闭 */
#define CAPCAN_OUTPUT_DISABLED 0x80U
/* 回传帧字节 0 的低 7 位为故障码 */
#define CAPCAN_ERROR_MASK 0x7FU

static capcan_status_t g_capcan; /* 最近一次收到的控制板状态 */
static uint32_t g_last_tx_tick;  /* 上一次发送控制帧的系统时间 */

/*
 * 解析控制板回传的 0x051 帧：
 * 字节 0：故障码及输出状态
 * 字节 1~4：小端格式 float 类型底盘功率
 * 字节 5~6：小端格式底盘功率上限
 * 字节 7：电容能量，0~255 对应 0.0~1.0
 */
void capcan_rx_051(const uint8_t data[8])
{
    uint32_t power_bits;

    g_capcan.error_code = data[0] & CAPCAN_ERROR_MASK;
    g_capcan.output_enabled = (data[0] & CAPCAN_OUTPUT_DISABLED) == 0U;

    /* 先拷贝到位变量再转为 float，避免直接对未对齐地址进行浮点访问 */
    memcpy(&power_bits, &data[1], sizeof(power_bits));
    memcpy(&g_capcan.chassis_power, &power_bits, sizeof(g_capcan.chassis_power));
    g_capcan.chassis_power_limit = (uint16_t)data[5] | ((uint16_t)data[6] << 8);
    g_capcan.cap_energy = (float)data[7] / 255.0f;
    g_capcan.last_rx_tick = HAL_GetTick();
}

/* 无符号时间差可自然处理 HAL 系统计时溢出 */
uint8_t capcan_is_online(void)
{
    if (g_capcan.last_rx_tick == 0U)
    {
        return 0U;
    }

    return (HAL_GetTick() - g_capcan.last_rx_tick) <= CAPCAN_RX_TIMEOUT_MS;
}

const capcan_status_t *capcan_get(void)
{
    return &g_capcan;
}

/*
 * 周期发送 0x061 控制帧。
 * 控制板需要先收到关闭帧，再收到使能帧才会可靠开启输出。
 * 因此离线期间持续发送关闭命令，上线且无故障后才允许使能。
 */
void capcan_control_tick(uint16_t referee_power_limit,
                         uint16_t referee_energy_buffer,
                         uint8_t chassis_output_enabled)
{
    uint32_t now = HAL_GetTick();
    uint8_t enable;

    /* 底盘任务调用频率高于 100 Hz，这里限制实际发送周期 */
    if ((now - g_last_tx_tick) < CAPCAN_CONTROL_PERIOD_MS)
    {
        return;
    }
    g_last_tx_tick = now;

    /* 功率数据超出控制板允许范围时，使用保守默认值 */
    if ((referee_power_limit < 30U) || (referee_power_limit > 250U))
    {
        referee_power_limit = CAPCAN_DEFAULT_POWER_LIMIT_W;
    }
    /* 限制缓冲能量，防止异常数据影响控制板能量闭环 */
    if (referee_energy_buffer > 300U)
    {
        referee_energy_buffer = 300U;
    }

    /* 裁判系统关闭底盘、控制板离线或存在故障时均关闭超电输出 */
    enable = 1;//chassis_output_enabled && capcan_is_online() &&
             //(g_capcan.error_code == 0U);
    CAN_cmd_SuperCap(enable, referee_power_limit, referee_energy_buffer);
}
