#include "ChassisTask.h"
#include "ChassisTrace.h"
#include "ChassisHandover.h"
#include "ChassisStopIntegral.h"
#include "cmsis_os.h"
#include "ZeroCheckTask.h"
#include "UART1_Test.h"
#include "bsp_uart.h"
#include "FIR.h"
#include "PidTunerTask.h"
#include "cap_can.h"
#include "referee.h"

#define X 3 // 速度系数
#define Y 2
#define Z 2

ChassisSpeed_t chassis;
volatile int16_t g_vofa_chassis_applied_w;

// 轮子编码器方向符号：1 表示与代码运动学同向，-1 表示反向
// 根据实际观察调整
static float ChassisWheelDirSign[4] = {1.0f, 1.0f, -1.0f, -1.0f};

extern DJI3508MotorReceive_t ChassisMotorReceive[4];
extern Pid_Typedef PIDChassisSpeed[4];
#include "WheelMixDiag.inc"
extern Pid_Typedef PIDChassisPosition[4];
extern float ChassisMotorTotalAngle[4];
extern RC_ctrl_t RC_Ctl;
extern Disconnect Robot_Disconnect;
extern char MOUSE_Control_Flag;
float ChassisWheelPositionSet[4] = {0};
float ChassisWheelSpeedSet[4] = {0};
float DJI3508MotorCurrent[4] = {0};
int ch = 0;
uint16_t  Chassis_high_water = 0;
extern const motor_measure_t *DJmotor[4];
extern Gimbal_t gimbal;
/* 裁判系统提供的底盘功率上限、缓冲能量和输出状态 */
extern robot_status_t robot_status;
extern power_heat_data_t power_heat_data;

/************************
 * 底盘测试函数2
 * 模式选择
 */
void chassis_test2()
{
  Robot_Disconnect.RC_DisConnect++;
  if (Robot_Disconnect.RC_DisConnect < 5)
  {
    update_RC();
    Status_Action();
    ChassisMode_Select();
    Get_Motor_Data();
   
    Chassis_Action_Cal();
    Chassis_CurrentPid_Cal();
    CAN_cmd_chassis(DJI3508MotorCurrent[0], DJI3508MotorCurrent[1], DJI3508MotorCurrent[2], DJI3508MotorCurrent[3]);


  }
  else
  {
  }
}

static void Chassis_ActionWithTarget(const HandoverTarget *target)
{
#if Robot_ID == 3 // 步兵全向轮

  int16_t x = target ? target->x : chassis.ChassisSpeedset_X;
  int16_t y = target ? target->y : chassis.ChassisSpeedset_Y;
  int16_t w = target ? target->w : chassis.ChassisSpeedset_W;
  if (mix_row) { mix_row->x = x; mix_row->y = y; mix_row->w = w; }
  float spin = MOTOR_DISTANCE_TO_CENTER * w;
  ChassisWheelSpeedSet[0] = -x + y - spin;
  ChassisWheelSpeedSet[1] = -x - y - spin;
  ChassisWheelSpeedSet[2] = x - y - spin;
  ChassisWheelSpeedSet[3] = x + y - spin;
  g_vofa_chassis_applied_w = w;

  chassis.ChassisSpeedX = CHASSIS_MOTOR_RPM_TO_VECTOR_SEN *
							(+ChassisMotorReceive[0].RealSpeed + ChassisMotorReceive[1].RealSpeed - ChassisMotorReceive[2].RealSpeed - ChassisMotorReceive[3].RealSpeed) *
                          MOTOR_SPEED_TO_CHASSIS_SPEED_VX;
  chassis.ChassisSpeedY =  CHASSIS_MOTOR_RPM_TO_VECTOR_SEN *
							(+ChassisMotorReceive[0].RealSpeed - ChassisMotorReceive[1].RealSpeed - ChassisMotorReceive[2].RealSpeed + ChassisMotorReceive[3].RealSpeed) *
                          MOTOR_SPEED_TO_CHASSIS_SPEED_VY;
  chassis.ChassisSpeedW =  CHASSIS_MOTOR_RPM_TO_VECTOR_SEN *
							(-ChassisMotorReceive[0].RealSpeed - ChassisMotorReceive[1].RealSpeed - ChassisMotorReceive[2].RealSpeed - ChassisMotorReceive[3].RealSpeed) *
                          MOTOR_SPEED_TO_CHASSIS_SPEED_WZ / MOTOR_DISTANCE_TO_CENTER;


#endif
}

void Chassis_Action_Cal()
{
  Chassis_ActionWithTarget(NULL);
}

typedef struct {
    float rpm[4], scale[4];
    uint8_t limited, invalid, use_sample;
} ChassisBrakeInput;

static void Chassis_CalcWheelSpeed(const ChassisBrakeInput *brake)
{
  for (int i = 0; i < 4; i++)
  {
    PIDChassisSpeed[i].SetPoint = ChassisWheelSpeedSet[i];
    uint8_t bit = (uint8_t)(1u << i);
    uint8_t stopping = brake && PIDChassisSpeed[i].SetPoint == 0.0f;
    PIDChassisSpeed[i].ActualValue = stopping && (brake->use_sample & bit) ?
                                    brake->rpm[i] : ChassisMotorReceive[i].RealSpeed;
#if CHASSIS_TRACE_ENABLE
    if (trace_active && i == g_trace.head.wheel)
        Trace_Before(PIDChassisSpeed[i].SetPoint, PIDChassisSpeed[i].ActualValue);
#endif
    if (stopping && (brake->invalid & bit))
        PID_CalcStop(&PIDChassisSpeed[i], 0.0f, 1);
    else if (stopping && (brake->limited & bit))
        PID_CalcStop(&PIDChassisSpeed[i], PIDChassisSpeed[i].IMax * brake->scale[i], 0);
    else
        PID_Calc(&PIDChassisSpeed[i]);
#if CHASSIS_TRACE_ENABLE
    if (trace_active && i == g_trace.head.wheel)
        Trace_After(PIDChassisSpeed[i].SumError, PIDChassisSpeed[i].Out);
#endif

    DJI3508MotorCurrent[i] = PIDChassisSpeed[i].Out;
  }
}

void Chassis_Cal()
{
  Chassis_CalcWheelSpeed(NULL);
}

void Chassis_CurrentPid_Cal()
{
  for (int i = 0; i < 4; i++)
  {
    PIDChassisPosition[i].SetPoint = ChassisWheelPositionSet[i];
    PIDChassisPosition[i].ActualValue = ChassisMotorTotalAngle[i];
    PID_Calc(&PIDChassisPosition[i]);

    PIDChassisSpeed[i].SetPoint = PIDChassisPosition[i].Out;
    PIDChassisSpeed[i].ActualValue = ChassisMotorReceive[i].RealSpeed;
    PID_Calc(&PIDChassisSpeed[i]);
    DJI3508MotorCurrent[i] = PIDChassisSpeed[i].Out;
  }
}

void Chassis_SetMoveDistanceMeters(float distance_m)
{
  float delta_counts = METERS_TO_ENCODER_COUNTS(distance_m);

  for (int i = 0; i < 4; i++)
  {
    ChassisWheelPositionSet[i] = ChassisMotorTotalAngle[i] + ChassisWheelDirSign[i] * delta_counts;
  }
}

void Chassis_SetMovePositionXY(float x_m, float y_m)
{
  float x_counts = METERS_TO_ENCODER_COUNTS(x_m);
  float y_counts = METERS_TO_ENCODER_COUNTS(y_m);
  float wheel_delta[4];

#if Robot_ID == 3 // 步兵全向轮
  wheel_delta[0] = -x_counts + y_counts;
  wheel_delta[1] = -x_counts - y_counts;
  wheel_delta[2] = +x_counts - y_counts;
  wheel_delta[3] = +x_counts + y_counts;
#elif Robot_ID == 7 // 哨兵麦克纳姆轮
  wheel_delta[0] = +x_counts + y_counts;
  wheel_delta[1] = +x_counts - y_counts;
  wheel_delta[2] = -x_counts - y_counts;
  wheel_delta[3] = -x_counts + y_counts;
#else
  wheel_delta[0] = -x_counts + y_counts;
  wheel_delta[1] = -x_counts - y_counts;
  wheel_delta[2] = +x_counts - y_counts;
  wheel_delta[3] = +x_counts + y_counts;
#endif

  for (int i = 0; i < 4; i++)
  {
    ChassisWheelPositionSet[i] = ChassisMotorTotalAngle[i] +  wheel_delta[i];
  }
}

static float s_distance_command = 0.0f;
static uint8_t s_distance_command_new = 0;

void Chassis_SetDistanceCommand(float distance)
{
    s_distance_command = distance;
    s_distance_command_new = 1;
}

void Chassis_DistanceCommand_Update(void)
{
    if (s_distance_command_new)
    {
        s_distance_command_new = 0;
        Chassis_SetMoveDistanceMeters(s_distance_command);
    }
}

/**********************************************************************************************************
 *函 数 名: Chassis_CurrentPid_Cal
 *功能说明: 底盘位置-速度环计算
 *形    参: 无
 *返 回 值: 无
 **********************************************************************************************************/

/*
 * 将裁判系统功率数据发送给超级电容控制板。
 * 尚未收到有效裁判系统数据时使用默认值，避免把全零数据发给控制板。
 */
static void SuperCap_Control_Update(void)
{
    uint16_t power_limit = 90 ;/*robot_status.chassis_power_limit*/
    uint16_t energy_buffer = 50;/*power_heat_data.buffer_energy*/
    uint8_t chassis_output_enabled = 1U;

    /* 功率上限超出协议范围，说明裁判系统数据尚未就绪或已经异常 */
    if ((power_limit < 30U) || (power_limit > 250U))
    {
        power_limit = CAPCAN_DEFAULT_POWER_LIMIT_W;
        energy_buffer = CAPCAN_DEFAULT_ENERGY_BUFFER_J;
    }
    else
    {
        /* 裁判系统关闭底盘供电时，同时关闭超级电容功率输出 */
        chassis_output_enabled = 1;//robot_status.power_management_chassis_output;
    }

    capcan_control_tick(power_limit, energy_buffer, chassis_output_enabled);
}

void Chassis_Task(void const *argument)
{
    TickType_t xLastWakeTime = osKernelSysTick();
    const TickType_t xFrequency = 1;
    uint32_t previous_stop_event = 0;
    StopIntegralState stop_integral = {0};

  //  PowerLimit_Init(&PowerLimit);
 
   // vTaskDelay(CHASSIS_TASK_INIT_TIME);

    while (1)
    {
#if CHASSIS_TRACE_ENABLE
      Trace_Begin();
#endif
      xLastWakeTime = xTaskGetTickCount();
      HandoverTarget handover_target;
      uint8_t target_policy = Handover_BeforeAllocation(&handover_target);
      if (target_policy == 1u) handover_target = (HandoverTarget){0};

#if CHASSIS_TRACE_ENABLE
      uint32_t sync_seq = 0;
      float sync_x = 0, sync_y = 0, sync_w = 0;
      uint32_t sync_capture = trace_active && !g_trace_sync.closed;
      if (sync_capture) {
          sync_seq = g_trace_mode_seq;
          __DMB();
          sync_x = chassis.ChassisSpeedset_X;
          sync_y = chassis.ChassisSpeedset_Y;
          sync_w = chassis.ChassisSpeedset_W;
          if (target_policy) {
              sync_x = handover_target.x;
              sync_y = handover_target.y;
              sync_w = handover_target.w;
          }
      }
#endif
      WheelMix_Begin(g_trace.head.state == 1u || g_trace.head.state == 2u ||
                     g_trace.head.state == 4u || g_trace.head.state == 5u);
      Chassis_ActionWithTarget(target_policy ? &handover_target : NULL);
#if CHASSIS_TRACE_ENABLE
      if (sync_capture) {
          uint32_t unchanged = target_policy ||
                               (sync_x == chassis.ChassisSpeedset_X &&
                                sync_y == chassis.ChassisSpeedset_Y &&
                                sync_w == chassis.ChassisSpeedset_W);
          __DMB();
          Trace_SyncControl(sync_seq, unchanged ? g_trace_mode_seq : UINT32_MAX,
                            sync_x, sync_y, sync_w, ChassisWheelSpeedSet);
      }
      Trace_CopyBegin();
#endif
      Get_Motor_Data();
      uint32_t stop_event = Handover_StopEvent();
      if (stop_event != previous_stop_event) stop_integral = (StopIntegralState){0};
      previous_stop_event = stop_event;
      ChassisBrakeInput brake = {0};
      uint8_t brake_sample = stop_event || Handover_GetState() == HO_BLOCK;
      if (brake_sample) {
          uint32_t seq[4];
          uint8_t valid = Handover_StopFeedback(brake.rpm, seq);
          brake.invalid = (uint8_t)(15u & ~valid);
          if (stop_event) {
              brake.use_sample = valid;
              brake.limited = StopIntegral_Update(&stop_integral, brake.rpm, seq,
                                                 valid, brake.scale);
          }
      }
#if CHASSIS_TRACE_ENABLE
      Trace_CopyEnd();
#endif
      ZeroCheck_Cal();
      Chassis_DistanceCommand_Update();
#if CHASSIS_TRACE_ENABLE
      if (trace_active) Trace_Targets(ChassisWheelSpeedSet);
#endif
      Chassis_CalcWheelSpeed(brake_sample ? &brake : NULL);

      // if (g_usb_distance_cmd_flag)           //保留勿删
      // {
      //     g_usb_distance_cmd_flag = 0;
      //     Chassis_SetMoveDistanceMeters(g_usb_distance_cmd);
      // }

      // if (g_usb_pos_flag)
      // {
      //     g_usb_pos_flag = 0;
      //     Chassis_SetMovePositionXY(g_usb_pos_x, g_usb_pos_y);
      // }

      uint8_t mix_tuner = PidTuner_Control(DJI3508MotorCurrent);
      if (!mix_tuner)
      {
           Chassis_CalcWheelSpeed(brake_sample ? &brake : NULL);
      }
#if CHASSIS_TRACE_ENABLE
      else
      {
          Trace_Tuner();
      }
#endif

      int16_t i0 = (int16_t)DJI3508MotorCurrent[0], i1 = (int16_t)DJI3508MotorCurrent[1];
      int16_t i2 = (int16_t)DJI3508MotorCurrent[2], i3 = (int16_t)DJI3508MotorCurrent[3];
      CAN_cmd_chassis(i0, i1, i2, i3);
      if (mix_row) WheelMix_Commit(ChassisWheelSpeedSet, i0, i1, i2, i3, target_policy, mix_tuner);

      /* 0x667 底盘转速反馈帧:data[4..5] 填充底盘实际旋转角速度(单位RPM,逆时针为正,
         与yaw轴正方向一致),由陀螺仪yaw角速度换算,500Hz发送,供云台侧使用前馈/消抖 */
      static uint8_t spin_tx_div = 0;
      if (++spin_tx_div >= 2)
      {
          spin_tx_div = 0;
          float spin_rpm_f = gimbal.Yaw.GyroAngularSpeed * 9.5493f;  // rad/s -> RPM
          static float spin_rpm_tx_lp = 0;
          spin_rpm_tx_lp = LowPass(spin_rpm_f, spin_rpm_tx_lp, K_Dynamic_Calc); // light LPF, tau ~3ms at 500Hz
          int32_t spin_q16 = (int32_t)(spin_rpm_tx_lp * 65536.0f); // Q16.16 fixed point
          CAN_cmd_chassis_data(0, 0, (int16_t)(spin_q16 >> 16), (int16_t)(spin_q16 & 0xFFFF)); // data[4..5]=int part, data[6..7]=frac
      }
      /* 更新超电控制，实际发送频率由模块内部限制为 100 Hz */
      SuperCap_Control_Update();
      PidTuner_TelemetryTick();
//  #if INCLUDE_uxTaskGetStackHighWaterMark
//        Chassis_high_water = uxTaskGetStackHighWaterMark(NULL);
//  #endif
   // osDelayUntil(&xLastWakeTime,xFrequency);
#if CHASSIS_TRACE_ENABLE
#if INCLUDE_uxTaskGetStackHighWaterMark
      if (trace_active && (g_trace.head.count == 0u ||
          (g_trace.head.state == 2u && trace_active->cycle - g_trace.head.trigger_cycle == 1099u)))
      {
          uint32_t trace_stack_start = DWT->CYCCNT;
          Trace_Stack(uxTaskGetStackHighWaterMark(NULL), trace_stack_start);
      }
#endif
      Trace_End(ChassisWheelSpeedSet);
#endif
    osDelay(1);
   }
}
