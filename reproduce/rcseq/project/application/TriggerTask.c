#include "TriggerTask.h"
#include "main.h"
#include "cmsis_os.h"
#include "CAN_receive.h"
#include "PID.h"
#include "ZeroCheckTask.h"

/* ---------------- 可调参数 ---------------- */
#define TRIGGER_DIR               1        // 供弹方向:1或-1,拨盘转向反了改这里
#define TRIGGER_FEED_SPEED_RPM    6000.0f  // 供弹最大转速(位置环输出限幅,电机转子rpm)
#define TRIGGER_BULLETS_PER_REV   9.0f     // 拨盘输出轴一圈的供弹数,按实际机械结构修改
#define TRIGGER_ECD_PER_REV       737280.0f// 8192*36(电机内减速比)*2.5(外齿轮1:2.5),拨盘一圈的转子编码器数
#define TRIGGER_ECD_HALF_REV      (TRIGGER_ECD_PER_REV / 2.0f)
#define TRIGGER_BULLET_ECD        (TRIGGER_ECD_PER_REV / TRIGGER_BULLETS_PER_REV) // 单发步进角度
#define TRIGGER_DONE_ECD          2200.0f  // 到位阈值:位置误差小于该值认为这一发已打完
#define TRIGGER_JAM_CURRENT       2000     // 卡弹判定:反馈电流绝对值超过该值
#define TRIGGER_JAM_SPEED_RPM     1000.0f  // 卡弹判定:有输出但转速绝对值低于该值
#define TRIGGER_JAM_MS            100      // 堵转需持续该时长才触发反转
#define TRIGGER_JAM_GIVEUP_MS     200      // 反转时仍堵转超过该时长则放弃本次
#define TRIGGER_HOLD_MS           1000      // s2按住超过该时长进入连发
#define TRIGGER_RC_TIMEOUT_MS     500      // 遥控数据超过该时长未更新,强制停止

/* s2 三档拨杆数值(DT7): 上=1, 中=3, 下=2 */
#define S2_UP    1
#define S2_MID   3
#define S2_DOWN  2

/* 拨弹推进状态(独立于触发状态机) */
#define LOAD_DONE     0   // 到位/空闲
#define LOAD_FEEDING  1   // 正向供弹中
#define LOAD_REVERSING 2  // 卡弹反转中

extern uint32_t g_rc_can_last_tick;        // 0x300遥控转发帧的最后接收时刻(ms)

static Pid_Typedef trigger_pos_pid;    // 位置环,输出为速度环给定(rpm)
static Pid_Typedef trigger_speed_pid;  // 速度环,输出为电流指令
static ZeroCheck_t trigger_zero;       // 编码器回绕检测(零点检测)

TriggerState_t g_trigger_state = TRG_IDLE;  // 当前触发状态,暴露给调试器/VOFA
TriggerDebug_t g_trigger_dbg;               // 调试镜像,供VOFA观测

/* 角度模回绕到[0, TRIGGER_ECD_PER_REV) */
static float wrap_ecd(float a)
{
  while (a >= TRIGGER_ECD_PER_REV) a -= TRIGGER_ECD_PER_REV;
  while (a < 0.0f)                 a += TRIGGER_ECD_PER_REV;
  return a;
}

void TriggerTask(void const * argument)
{
  const motor_measure_t *fb;            // 拨弹电机反馈数据指针
  TriggerState_t state = TRG_IDLE;      // 当前触发状态
  uint8_t  load_state = LOAD_DONE;      // 推进状态:到位/供弹/反转
  uint8_t  s2_last = S2_MID;            // 上一周期的s2值,用于边沿检测
  uint8_t  first = 1;                   // 首次运行标志(初始化编码器基准)
  int16_t  out_current = 0;             // 最终输出的电流指令
  float    position = 0.0f;             // 累计角度,模回绕到[0,ECD_PER_REV)
  float    target = 0.0f;               // 位置环目标角度
  float    saved_target = 0.0f;         // 卡弹前的目标角,反转完成后恢复
  float    actual_wrapped = 0.0f;       // 经半圈回绕处理后的位置反馈
  uint32_t now, down_since = 0;         // 当前时刻 / s2按下起始时刻
  uint32_t jam_start = 0;               // 堵转开始时刻,0表示当前未堵转
  uint8_t  s2, rc_ok, arrived, stalled; // 当前s2值 / 遥控链路正常 / 到位 / 堵转

  /* 位置环:输出为速度给定,纯P即可,参考值kp=0.23 */
  PID_Init(&trigger_pos_pid,   0.23f, 0.0f, 0.0f, TRIGGER_FEED_SPEED_RPM, 0.0f, 0.0f);
  /* 速度环:M2006电流指令范围[-10000,10000],参考值kp=3,ki=0.006 */
  PID_Init(&trigger_speed_pid, 3.0f, 0.05f, 0.0f, 10000.0f, 3000.0f, 0.0f);

  vTaskDelay(200);

  for (;;)
  {
    fb = get_trigger_motor_measure_point();
    now = HAL_GetTick();

    /* 编码器累计:ZeroCheck处理0~8191回绕,再模到拨盘单圈范围内,防止浮点长期累计丢精度 */
    if (first)
    {
      trigger_zero.Circle = 0;
      trigger_zero.CountCycle = 8192;       // DJI电机单圈编码器数
      trigger_zero.LastValue = (float)fb->ecd;
      first = 0;
    }
    position = wrap_ecd(ZeroCheck(&trigger_zero, (float)fb->ecd, Position, 0));

    /* 遥控链路超时保护:数据失效时强制回空闲态 */
    s2 = rc_rx_data.s2;
    rc_ok = ((now - g_rc_can_last_tick) < TRIGGER_RC_TIMEOUT_MS);
    if (!rc_ok)
    {
      s2 = S2_MID;
      state = TRG_IDLE;
      load_state = LOAD_DONE;
    }

    /* s2按住计时:松开清零,按下记录起始时刻(HAL_GetTick) */
    if (s2 == S2_DOWN)
    {
      if (down_since == 0) down_since = now;
    }
    else
    {
      down_since = 0;
    }

    /* 触发状态机 */
    switch (state)
    {
    case TRG_IDLE:
      load_state = LOAD_DONE;
      target = position;                     // 目标跟随当前位置,退出时不会有残余误差
      if (s2 == S2_DOWN && s2_last != S2_DOWN)   /* 拨杆下拨沿:触发单发 */
      {
        target = wrap_ecd(position + TRIGGER_BULLET_ECD * TRIGGER_DIR);
        load_state = LOAD_FEEDING;
        state = TRG_SINGLE;
        PID_Reset(&trigger_pos_pid);
        PID_Reset(&trigger_speed_pid);
      }
      break;

    case TRG_SINGLE:
      /* 单发已到位且拨杆已回中 -> 回空闲,等待下一次下拨 */
      if (load_state == LOAD_DONE && s2 == S2_MID)
      {
        state = TRG_IDLE;
        break;
      }
      /* 按住s2超过TRIGGER_HOLD_MS直接进连发,不等单发完成 */
      if (s2 == S2_DOWN && (now - down_since) >= TRIGGER_HOLD_MS)
      {
        state = TRG_CONTINUOUS;
        /* 单发可能已先完成(load_state=DONE),进入连发时重新启动推进 */
        if (load_state == LOAD_DONE)
        {
          target = wrap_ecd(target + TRIGGER_BULLET_ECD * TRIGGER_DIR);
          load_state = LOAD_FEEDING;
        }
        break;
      }
      break;

    case TRG_CONTINUOUS:
      if (s2 != S2_DOWN)                     /* 拨杆回中:停止 */
      {
        state = TRG_IDLE;
        load_state = LOAD_DONE;
        target = position;
      }
      break;

    default:
      state = TRG_IDLE;
      break;
    }

    /* 到位判定(半圈回绕后的最短距离) */
    actual_wrapped = position;
    if (target - actual_wrapped > TRIGGER_ECD_HALF_REV)       actual_wrapped += TRIGGER_ECD_PER_REV;
    else if (target - actual_wrapped < -TRIGGER_ECD_HALF_REV) actual_wrapped -= TRIGGER_ECD_PER_REV;
    arrived = (target - actual_wrapped < TRIGGER_DONE_ECD) && (target - actual_wrapped > -TRIGGER_DONE_ECD);

    /* 推进状态机:到位推进 / 卡弹反转 */
    switch (load_state)
    {
    case LOAD_FEEDING:
      if (arrived)
      {
        if (state == TRG_CONTINUOUS)
        {
          /* 连发:到位后继续向前推进一个弹位(踏步式连发) */
          target = wrap_ecd(target + TRIGGER_BULLET_ECD * TRIGGER_DIR);
        }
        else
        {
          /* 单发到位:停在当前目标,s2已回中则回空闲 */
          load_state = LOAD_DONE;
          if (s2 == S2_MID) state = TRG_IDLE;
        }
      }
      /* 卡弹判定:电流大且转速低,持续TRIGGER_JAM_MS */
      stalled = ((fb->given_current > TRIGGER_JAM_CURRENT || fb->given_current < -TRIGGER_JAM_CURRENT) &&
                 (fb->speed_rpm < TRIGGER_JAM_SPEED_RPM && fb->speed_rpm > -TRIGGER_JAM_SPEED_RPM));
      if (stalled)
      {
        if (jam_start == 0) jam_start = now;
        if ((now - jam_start) > TRIGGER_JAM_MS)
        {
          jam_start = 0;
          load_state = LOAD_REVERSING;
          saved_target = target;
          target = wrap_ecd(position - TRIGGER_BULLET_ECD * TRIGGER_DIR);  // 反转一个弹位
          PID_Reset(&trigger_speed_pid);
        }
      }
      else
      {
        jam_start = 0;
      }
      break;

    case LOAD_REVERSING:
      if (arrived)
      {
        /* 反转到位:恢复原目标,继续正向供弹 */
        load_state = LOAD_FEEDING;
        target = saved_target;
        jam_start = 0;
        PID_Reset(&trigger_speed_pid);
      }
      else
      {
        /* 反转方向也卡住,超过两倍判定时间则放弃本次,停在原位 */
        stalled = ((fb->given_current > TRIGGER_JAM_CURRENT || fb->given_current < -TRIGGER_JAM_CURRENT) &&
                   (fb->speed_rpm < TRIGGER_JAM_SPEED_RPM && fb->speed_rpm > -TRIGGER_JAM_SPEED_RPM));
        if (stalled)
        {
          if (jam_start == 0) jam_start = now;
          if ((now - jam_start) > TRIGGER_JAM_GIVEUP_MS)
          {
            jam_start = 0;
            load_state = LOAD_DONE;
            state = TRG_IDLE;
            target = position;
          }
        }
        else
        {
          jam_start = 0;
        }
      }
      break;

    default:
      break;
    }

    /* 串级PID:位置环(半圈回绕处理) -> 速度环 -> 电流 */
    if (state == TRG_IDLE)
    {
      out_current = 0;
    }
    else
    {
      trigger_pos_pid.SetPoint = target;
      trigger_pos_pid.ActualValue = actual_wrapped;
      trigger_speed_pid.SetPoint = PID_Calc(&trigger_pos_pid);
      trigger_speed_pid.ActualValue = (float)fb->speed_rpm;
      out_current = (int16_t)PID_Calc(&trigger_speed_pid);
    }

    /* 更新调试镜像 */
    g_trigger_state = state;
    g_trigger_dbg.position = position;
    g_trigger_dbg.target = target;
    g_trigger_dbg.speed_set = trigger_speed_pid.SetPoint;
    g_trigger_dbg.speed_actual = (float)fb->speed_rpm;
    g_trigger_dbg.pos_err = target - actual_wrapped;
    g_trigger_dbg.out_current = (float)out_current;
    g_trigger_dbg.load_state = (float)load_state;

    CAN_cmd_trigger(out_current);   // 0x1FF发送电流指令
    s2_last = s2;

    osDelay(1);
  }
}
