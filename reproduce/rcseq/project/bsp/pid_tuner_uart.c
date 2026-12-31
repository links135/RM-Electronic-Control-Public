#include "pid_tuner_uart.h"

#include "PID.h"
#include "usart.h"
#include <string.h>

#define PID_TUNER_RX_BUF_SIZE 128u
#define PID_TUNER_WAVE_CH     8u
#define PID_TUNER_WAVE_SIZE   (PID_TUNER_WAVE_CH * sizeof(float) + 4u)

extern Pid_Typedef PIDChassisPosition[4];
extern Pid_Typedef PIDChassisSpeed[4];
extern Pid_Typedef PIDChassisFollowPosition;
extern Pid_Typedef PIDChassisFollowSpeed;
extern Pid_Typedef Chassis_W;


typedef enum
{
    PID_SLOT_TYPE_STD = 0,
    PID_SLOT_TYPE_BF
} pid_slot_type_t;

typedef struct
{
    pid_slot_type_t type;
    void *ptr;
} pid_slot_t;

static uint8_t pid_tuner_rx_buffer[PID_TUNER_RX_BUF_SIZE];
static uint8_t pid_tuner_tx_buffer[PID_TUNER_WAVE_SIZE];
static volatile uint8_t pid_tuner_tx_busy = 0;

static pid_slot_t pid_slot_map[11] =
{
    { PID_SLOT_TYPE_STD, &PIDChassisPosition[0] },
    { PID_SLOT_TYPE_STD, &PIDChassisPosition[1] },
    { PID_SLOT_TYPE_STD, &PIDChassisPosition[2] },
    { PID_SLOT_TYPE_STD, &PIDChassisPosition[3] },
    { PID_SLOT_TYPE_STD, &PIDChassisSpeed[0] },
    { PID_SLOT_TYPE_STD, &PIDChassisSpeed[1] },
    { PID_SLOT_TYPE_STD, &PIDChassisSpeed[2] },
    { PID_SLOT_TYPE_STD, &PIDChassisSpeed[3] },
    { PID_SLOT_TYPE_STD, &PIDChassisFollowPosition },
    { PID_SLOT_TYPE_STD, &PIDChassisFollowSpeed },
    { PID_SLOT_TYPE_STD, &Chassis_W },
};

static float pid_tuner_read_f32_le(const uint8_t *p)
{
    float out = 0.0f;
    memcpy(&out, p, sizeof(float));
    return out;
}

static void pid_tuner_apply_kpid(uint8_t pid_id, float kp, float ki, float kd)
{
    if (pid_id >= (uint8_t)(sizeof(pid_slot_map) / sizeof(pid_slot_map[0])))
    {
        return;
    }

    if (pid_slot_map[pid_id].type == PID_SLOT_TYPE_STD)
    {
        Pid_Typedef *pid = (Pid_Typedef *)pid_slot_map[pid_id].ptr;
        pid->P = kp;
        pid->I = ki;
        pid->D = kd;
    }
    else
    {
        Bf_PID_T *pid = (Bf_PID_T *)pid_slot_map[pid_id].ptr;
        pid->kp = kp;
        pid->ki = ki;
        pid->kd = kd;
    }
}

static void pid_tuner_apply_target(uint8_t pid_id, float target)
{
    if (pid_id >= (uint8_t)(sizeof(pid_slot_map) / sizeof(pid_slot_map[0])))
    {
        return;
    }

    if (pid_slot_map[pid_id].type == PID_SLOT_TYPE_STD)
    {
        Pid_Typedef *pid = (Pid_Typedef *)pid_slot_map[pid_id].ptr;
        pid->SetPoint = target;
    }
    else
    {
        Bf_PID_T *pid = (Bf_PID_T *)pid_slot_map[pid_id].ptr;
        pid->target = target;
    }
}

static void pid_tuner_parse_frames(const uint8_t *buf, uint16_t len)
{
    uint16_t i = 0;

    while (i < len)
    {
        if (buf[i] != 0xAAu)
        {
            i++;
            continue;
        }

        if ((uint16_t)(i + 16u) <= len && buf[i + 1u] == 0x01u && buf[i + 15u] == 0xFFu)
        {
            uint8_t pid_id = buf[i + 2u];
            float kp = pid_tuner_read_f32_le(&buf[i + 3u]);
            float ki = pid_tuner_read_f32_le(&buf[i + 7u]);
            float kd = pid_tuner_read_f32_le(&buf[i + 11u]);

            pid_tuner_apply_kpid(pid_id, kp, ki, kd);
            i += 16u;
            continue;
        }

        if ((uint16_t)(i + 8u) <= len && buf[i + 1u] == 0x02u && buf[i + 7u] == 0xFFu)
        {
            uint8_t pid_id = buf[i + 2u];
            float target = pid_tuner_read_f32_le(&buf[i + 3u]);

            pid_tuner_apply_target(pid_id, target);
            i += 8u;
            continue;
        }

        i++;
    }
}

void pid_tuner_uart_init(void)
{
    __HAL_UART_ENABLE_IT(&huart6, UART_IT_IDLE);
    HAL_UART_Receive_DMA(&huart6, pid_tuner_rx_buffer, sizeof(pid_tuner_rx_buffer));
}

void pid_tuner_idle_callback(void)
{
    uint16_t rx_len;

    __HAL_UART_CLEAR_IDLEFLAG(&huart6);
    HAL_UART_AbortReceive(&huart6);

    rx_len = sizeof(pid_tuner_rx_buffer) - __HAL_DMA_GET_COUNTER(huart6.hdmarx);
    if (rx_len > 0u && rx_len <= sizeof(pid_tuner_rx_buffer))
    {
        pid_tuner_parse_frames(pid_tuner_rx_buffer, rx_len);
    }

    HAL_UART_Receive_DMA(&huart6, pid_tuner_rx_buffer, sizeof(pid_tuner_rx_buffer));
}

void pid_tuner_send_wave(float *ch_data)
{
    if (ch_data == NULL || pid_tuner_tx_busy != 0u)
    {
        return;
    }

    memcpy(pid_tuner_tx_buffer, ch_data, PID_TUNER_WAVE_CH * sizeof(float));
    pid_tuner_tx_buffer[PID_TUNER_WAVE_CH * sizeof(float) + 0u] = 0x00u;
    pid_tuner_tx_buffer[PID_TUNER_WAVE_CH * sizeof(float) + 1u] = 0x00u;
    pid_tuner_tx_buffer[PID_TUNER_WAVE_CH * sizeof(float) + 2u] = 0x80u;
    pid_tuner_tx_buffer[PID_TUNER_WAVE_CH * sizeof(float) + 3u] = 0x7Fu;

    pid_tuner_tx_busy = 1u;
    if (HAL_UART_Transmit_DMA(&huart6, pid_tuner_tx_buffer, sizeof(pid_tuner_tx_buffer)) != HAL_OK)
    {
        pid_tuner_tx_busy = 0u;
    }
}

void pid_tuner_tx_complete_callback(void)
{
    pid_tuner_tx_busy = 0u;
}
