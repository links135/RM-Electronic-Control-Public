#include "PidTunerTask.h"

#include "PID.h"
#include "ChassisTask.h"
#include "remote_control.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>

/* ---------------- configuration ---------------- */
#define TUNER_ENTRY_SW_LEFT   RC_SW_DOWN  /* arm: left switch position */
#define TUNER_ENTRY_SW_RIGHT  RC_SW_UP    /* arm: right switch position */
#define TUNER_HOLD_SW_RIGHT   RC_SW_UP    /* hold: right switch must stay here */
#define TUNER_RC_TIMEOUT_MS   200u        /* RC frame freshness limit */
#define TUNER_USB_ZERO_MS     15000u      /* no host traffic -> setpoint 0 */
#define TUNER_USB_EXIT_MS     60000u      /* no host traffic -> leave tune mode */
#define TUNER_TELEM_PERIOD_MS 20u         /* 50 Hz CSV telemetry */
#define TUNER_SETPOINT_MAX    3000.0f     /* wheel speed setpoint limit, RPM */
#define TUNER_KP_MAX          30.0f
#define TUNER_KI_MAX          15.0f
#define TUNER_KD_MAX          10.0f
#define TUNER_STICK_CENTER    1024
#define TUNER_STICK_DEADBAND  100
#define TUNER_RX_LINE_MAX     80u
#define TUNER_RX_DMA_SIZE     128u
#define TUNER_TX_BUF_SIZE     160u

extern Pid_Typedef PIDChassisSpeed[4];
extern DJI3508MotorReceive_t ChassisMotorReceive[4];
extern RC_ctrl_t RC_Ctl;
extern uint32_t g_rc_last_frame_tick;

static uint8_t  s_tune_active = 0u;
static uint8_t  s_wheel = 0u;
static float    s_setpoint = 0.0f;
static uint32_t s_last_host_tick = 0u;

static char     s_rx_line[TUNER_RX_LINE_MAX];
static uint8_t  s_rx_len = 0u;
static uint8_t  s_rx_dma_buf[TUNER_RX_DMA_SIZE];

static uint8_t         s_tx_buf[TUNER_TX_BUF_SIZE];
static volatile uint8_t s_tx_busy = 0u;

/* short reply queued from UART ISR context, sent from task context */
static char            s_reply[96];
static volatile uint8_t s_reply_pending = 0u;
static char            s_reply2[120];
static volatile uint8_t s_reply2_pending = 0u;

/* ------------------------------------------------------------------ */
/* UART6 DMA transport                                                 */
/* ------------------------------------------------------------------ */

static void tuner_uart_send(const char *msg)
{
    size_t n;

    if (msg == NULL || s_tx_busy)
    {
        return;
    }
    n = strlen(msg);
    if (n == 0u)
    {
        return;
    }
    if (n > sizeof(s_tx_buf))
    {
        n = sizeof(s_tx_buf);
    }
    memcpy(s_tx_buf, msg, n);
    s_tx_busy = 1u;
    if (HAL_UART_Transmit_DMA(&huart6, s_tx_buf, (uint16_t)n) != HAL_OK)
    {
        s_tx_busy = 0u;
    }
}

void PidTuner_TxCpltCallback(void)
{
    s_tx_busy = 0u;
}

/* ------------------------------------------------------------------ */
/* helpers                                                             */
/* ------------------------------------------------------------------ */

static void tuner_queue_reply(const char *msg)
{
    strncpy(s_reply, msg, sizeof(s_reply) - 1u);
    s_reply[sizeof(s_reply) - 1u] = '\0';
    s_reply_pending = 1u;
}

static uint8_t tuner_rc_alive(void)
{
    return (uint8_t)((HAL_GetTick() - g_rc_last_frame_tick) < TUNER_RC_TIMEOUT_MS);
}

static uint8_t tuner_entry_gate_ok(void)
{
    int i;

    if (!tuner_rc_alive())
    {
        return 0u;
    }
    if ((uint16_t)RC_Ctl.rc.s[0] != TUNER_ENTRY_SW_LEFT)
    {
        return 0u;
    }
    if ((uint16_t)RC_Ctl.rc.s[1] != TUNER_ENTRY_SW_RIGHT)
    {
        return 0u;
    }
    for (i = 0; i < 4; i++)
    {
        int32_t d = (int32_t)RC_Ctl.rc.ch[i] - TUNER_STICK_CENTER;
        if (d > TUNER_STICK_DEADBAND || d < -TUNER_STICK_DEADBAND)
        {
            return 0u;
        }
    }
    return 1u;
}

static uint8_t tuner_hold_gate_ok(void)
{
    return (uint8_t)(tuner_rc_alive() &&
                     ((uint16_t)RC_Ctl.rc.s[1] == TUNER_HOLD_SW_RIGHT));
}

static void tuner_reset_pid_state(Pid_Typedef *pid)
{
    pid->SumError   = 0.0f;
    pid->PreError   = 0.0f;
    pid->LastError  = 0.0f;
    pid->Out        = 0.0f;
    pid->Out_last   = 0.0f;
    pid->POut       = 0.0f;
    pid->IOut       = 0.0f;
    pid->DOut       = 0.0f;
    pid->DOut_last  = 0.0f;
}

static void tuner_enter(uint8_t wheel)
{
    int i;

    s_wheel = (wheel < 4u) ? wheel : 0u;
    s_setpoint = 0.0f;
    s_tune_active = 1u;
    s_last_host_tick = HAL_GetTick();

    for (i = 0; i < 4; i++)
    {
        tuner_reset_pid_state(&PIDChassisSpeed[i]);
    }

    snprintf(s_reply, sizeof(s_reply),
             "# TUNE ACTIVE wheel=%u P=%.3f I=%.3f D=%.3f",
             (unsigned int)s_wheel,
             (double)PIDChassisSpeed[s_wheel].P,
             (double)PIDChassisSpeed[s_wheel].I,
             (double)PIDChassisSpeed[s_wheel].D);
    s_reply[sizeof(s_reply) - 1u] = '\0';
    s_reply_pending = 1u;
}

static void tuner_exit(const char *reason)
{
    s_tune_active = 0u;
    s_setpoint = 0.0f;
    tuner_queue_reply(reason);
}

static void tuner_handle_set(char *args)
{
    float p, i, d;
    int k;

    if (sscanf(args, " P:%f I:%f D:%f", &p, &i, &d) != 3 &&
        sscanf(args, " KP:%f KI:%f KD:%f", &p, &i, &d) != 3)
    {
        tuner_queue_reply("# ERROR: SET format (expected SET P:x I:y D:z)");
        return;
    }
    if (p < 0.0f || p > TUNER_KP_MAX ||
        i < 0.0f || i > TUNER_KI_MAX ||
        d < 0.0f || d > TUNER_KD_MAX)
    {
        tuner_queue_reply("# ERROR: PID params rejected (out of valid range)");
        return;
    }

    for (k = 0; k < 4; k++)
    {
        PIDChassisSpeed[k].P = p;
        PIDChassisSpeed[k].I = i;
        PIDChassisSpeed[k].D = d;
        tuner_reset_pid_state(&PIDChassisSpeed[k]);
    }

    snprintf(s_reply, sizeof(s_reply),
             "# PID UPDATED P=%.3f I=%.3f D=%.3f",
             (double)p, (double)i, (double)d);
    s_reply[sizeof(s_reply) - 1u] = '\0';
    s_reply_pending = 1u;
}

static void tuner_handle_setpoint(char *args)
{
    float v;

    if (sscanf(args, ":%f", &v) != 1)
    {
        tuner_queue_reply("# ERROR: SETPOINT format (expected SETPOINT:value)");
        return;
    }
    if (v > TUNER_SETPOINT_MAX)
    {
        v = TUNER_SETPOINT_MAX;
    }
    else if (v < -TUNER_SETPOINT_MAX)
    {
        v = -TUNER_SETPOINT_MAX;
    }
    s_setpoint = v;

    snprintf(s_reply, sizeof(s_reply), "# SETPOINT %.1f", (double)s_setpoint);
    s_reply[sizeof(s_reply) - 1u] = '\0';
    s_reply_pending = 1u;
}

static void tuner_handle_status(void)
{
    snprintf(s_reply, sizeof(s_reply),
             "# STATUS: active=%u wheel=%u sp=%.1f P=%.3f I=%.3f D=%.3f",
             (unsigned int)s_tune_active, (unsigned int)s_wheel,
             (double)s_setpoint,
             (double)PIDChassisSpeed[s_wheel].P,
             (double)PIDChassisSpeed[s_wheel].I,
             (double)PIDChassisSpeed[s_wheel].D);
    s_reply[sizeof(s_reply) - 1u] = '\0';
    s_reply_pending = 1u;

    snprintf(s_reply2, sizeof(s_reply2),
             "# GATE: alive=%u s0=%d s1=%d ch=%d,%d,%d,%d (need alive=1 s0=%u s1=%u ch~%u)",
             (unsigned int)tuner_rc_alive(),
             (int)RC_Ctl.rc.s[0], (int)RC_Ctl.rc.s[1],
             (int)RC_Ctl.rc.ch[0], (int)RC_Ctl.rc.ch[1],
             (int)RC_Ctl.rc.ch[2], (int)RC_Ctl.rc.ch[3],
             (unsigned int)TUNER_ENTRY_SW_LEFT,
             (unsigned int)TUNER_ENTRY_SW_RIGHT,
             (unsigned int)TUNER_STICK_CENTER);
    s_reply2[sizeof(s_reply2) - 1u] = '\0';
    s_reply2_pending = 1u;
}

/* runs in UART6 IDLE ISR context: no DMA TX from here */
static void tuner_dispatch(char *line)
{
    s_last_host_tick = HAL_GetTick();

    if (strncmp(line, "TUNE:STOP", 9) == 0)
    {
        if (s_tune_active)
        {
            tuner_exit("# TUNE STOPPED");
        }
        return;
    }

    if (strncmp(line, "TUNE:START", 10) == 0)
    {
        unsigned int wheel = 0u;
        if (sscanf(line, "TUNE:START,%u", &wheel) != 1 || wheel > 3u)
        {
            tuner_queue_reply("# ERROR: TUNE:START,<wheel 0-3>");
            return;
        }
        if (!tuner_entry_gate_ok())
        {
            tuner_queue_reply("# TUNE REJECTED: RC entry gate closed");
            return;
        }
        tuner_enter((uint8_t)wheel);
        return;
    }

    if (strncmp(line, "STATUS", 6) == 0)
    {
        tuner_handle_status();
        return;
    }

    if (!s_tune_active)
    {
        /* host tuner only speaks SET/SETPOINT: use them to auto-arm */
        if (strncmp(line, "SET ", 4) == 0 || strncmp(line, "SETPOINT", 8) == 0)
        {
            if (!tuner_entry_gate_ok())
            {
                tuner_queue_reply("# TUNE REJECTED: RC entry gate closed");
                return;
            }
            tuner_enter(s_wheel);
        }
        else
        {
            return;
        }
    }

    if (strncmp(line, "SET ", 4) == 0)
    {
        tuner_handle_set(line + 3);
    }
    else if (strncmp(line, "SETPOINT", 8) == 0)
    {
        tuner_handle_setpoint(line + 8);
    }
}

static void tuner_rx_feed(const uint8_t *buf, uint32_t len)
{
    uint32_t i;

    if (buf == NULL)
    {
        return;
    }

    for (i = 0u; i < len; i++)
    {
        char c = (char)buf[i];

        if (c == '\r')
        {
            continue;
        }
        if (c == '\n')
        {
            s_rx_line[s_rx_len] = '\0';
            if (s_rx_len > 0u)
            {
                tuner_dispatch(s_rx_line);
            }
            s_rx_len = 0u;
            continue;
        }
        if (s_rx_len < (TUNER_RX_LINE_MAX - 1u))
        {
            s_rx_line[s_rx_len++] = c;
        }
        else
        {
            /* overflow: drop the whole line */
            s_rx_len = 0u;
        }
    }
}

/* ------------------------------------------------------------------ */
/* public interface                                                    */
/* ------------------------------------------------------------------ */

void PidTuner_UartInit(void)
{
    s_tune_active = 0u;
    s_wheel = 0u;
    s_setpoint = 0.0f;
    s_last_host_tick = 0u;
    s_rx_len = 0u;
    s_reply_pending = 0u;
    s_tx_busy = 0u;

    __HAL_UART_ENABLE_IT(&huart6, UART_IT_IDLE);
    HAL_UART_Receive_DMA(&huart6, s_rx_dma_buf, sizeof(s_rx_dma_buf));
}

/* call from USART6_IRQHandler when the IDLE flag is set */
void PidTuner_UartIdleCallback(void)
{
    uint16_t rx_len;

    __HAL_UART_CLEAR_IDLEFLAG(&huart6);
    HAL_UART_AbortReceive(&huart6);

    rx_len = (uint16_t)(sizeof(s_rx_dma_buf) - __HAL_DMA_GET_COUNTER(huart6.hdmarx));
    if (rx_len > 0u && rx_len <= sizeof(s_rx_dma_buf))
    {
        tuner_rx_feed(s_rx_dma_buf, rx_len);
    }

    HAL_UART_Receive_DMA(&huart6, s_rx_dma_buf, sizeof(s_rx_dma_buf));
}

uint8_t PidTuner_Control(float motor_current[4])
{
    uint32_t now;
    int i;

    if (!s_tune_active)
    {
        return 0u;
    }

    if (!tuner_hold_gate_ok())
    {
        tuner_exit("# TUNE ABORTED: RC gate lost");
        return 0u;
    }

    now = HAL_GetTick();
    if ((now - s_last_host_tick) > TUNER_USB_EXIT_MS)
    {
        tuner_exit("# TUNE EXIT: host timeout");
        return 0u;
    }
    if ((now - s_last_host_tick) > TUNER_USB_ZERO_MS)
    {
        s_setpoint = 0.0f;
    }

    for (i = 0; i < 4; i++)
    {
        PIDChassisSpeed[i].SetPoint =
            ((uint8_t)i == s_wheel) ? s_setpoint : 0.0f;
        PIDChassisSpeed[i].ActualValue = (float)ChassisMotorReceive[i].RealSpeed;
        PID_Calc(&PIDChassisSpeed[i]);
        motor_current[i] = PIDChassisSpeed[i].Out;
    }
    return 1u;
}

void PidTuner_TelemetryTick(void)
{
    static uint32_t s_last_telem = 0u;
    uint32_t now;
    Pid_Typedef *pid;
    char line[96];

    if (s_reply_pending && !s_tx_busy)
    {
        s_reply_pending = 0u;
        snprintf(line, sizeof(line), "%s\n", s_reply);
        line[sizeof(line) - 1u] = '\0';
        tuner_uart_send(line);
    }
    if (s_reply2_pending && !s_tx_busy)
    {
        s_reply2_pending = 0u;
        snprintf(line, sizeof(line), "%s\n", s_reply2);
        line[sizeof(line) - 1u] = '\0';
        tuner_uart_send(line);
    }

    if (!s_tune_active)
    {
        return;
    }

    now = HAL_GetTick();
    if ((now - s_last_telem) < TUNER_TELEM_PERIOD_MS)
    {
        return;
    }
    s_last_telem = now;

    pid = &PIDChassisSpeed[s_wheel];
    snprintf(line, sizeof(line),
             "%lu,%.2f,%.2f,%.2f,%.2f,%.4f,%.4f,%.4f\n",
             (unsigned long)now,
             (double)pid->SetPoint,
             (double)pid->ActualValue,
             (double)pid->Out,
             (double)(pid->SetPoint - pid->ActualValue),
             (double)pid->P,
             (double)pid->I,
             (double)pid->D);
    line[sizeof(line) - 1u] = '\0';
    tuner_uart_send(line);
}

uint8_t PidTuner_IsActive(void)
{
    return s_tune_active;
}
