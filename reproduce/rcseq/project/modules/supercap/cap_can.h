#ifndef CAP_CAN_H
#define CAP_CAN_H

#include <stdint.h>

/* 超过该时间没有收到 0x051 回传帧，判定超级电容控制板离线 */
#define CAPCAN_RX_TIMEOUT_MS 300U
/* 裁判系统数据无效时使用的保守功率和缓冲能量 */
#define CAPCAN_DEFAULT_POWER_LIMIT_W 37U
#define CAPCAN_DEFAULT_ENERGY_BUFFER_J 50U

/* 超级电容控制板通过 0x051 回传的实时状态 */
typedef struct
{
    uint8_t error_code;          /* 低 7 位故障码，0 表示无故障 */
    uint8_t output_enabled;      /* 功率输出状态，1 表示已开启 */
    float chassis_power;         /* 底盘实际功率，单位 W */
    uint16_t chassis_power_limit;/* 当前底盘可用功率上限，单位 W */
    float cap_energy;            /* 电容能量比例，范围 0.0~1.0 */
    uint32_t last_rx_tick;       /* 最后一次收到回传帧的系统时间 */
} capcan_status_t;

/* 在 CAN 接收回调中解析 0x051 回传帧 */
void capcan_rx_051(const uint8_t data[8]);
/* 周期发送 0x061 控制帧，并处理上线使能及安全关闭 */
void capcan_control_tick(uint16_t referee_power_limit,
                         uint16_t referee_energy_buffer,
                         uint8_t chassis_output_enabled);
/* 查询控制板是否在线，1 表示在线，0 表示离线 */
uint8_t capcan_is_online(void);
/* 获取最近一次解析出的控制板状态 */
const capcan_status_t *capcan_get(void);

#endif
