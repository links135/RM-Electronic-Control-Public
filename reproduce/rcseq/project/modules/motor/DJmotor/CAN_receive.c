#include "CAN_receive.h"
#include "ChassisTrace.h"
#include "ChassisHandover.h"
#include "cap_can.h"
#include "DM_can.h"
#include "cmsis_os.h"
#include "main.h"
#include "bsp_uart.h"
extern uint32_t g_rc_last_frame_tick;
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
// 电机反馈数据解包
#define get_motor_measure(ptr, data)                               \
  {                                                                \
    (ptr)->last_ecd = (ptr)->ecd;                                  \
    (ptr)->ecd = (uint16_t)((data)[0] << 8 | (data)[1]);           \
    (ptr)->speed_rpm = (uint16_t)((data)[2] << 8 | (data)[3]);     \
    (ptr)->given_current = (uint16_t)((data)[4] << 8 | (data)[5]); \
    (ptr)->temperate = (data)[6];                                  \
  }
/*
*/

//****************数据发送结构体*******************//

static motor_measure_t motor_chassis[4];
static CAN_TxHeaderTypeDef chassis_tx_message;
static uint8_t    chassis_can_send_data[8];
static CAN_TxHeaderTypeDef  SuperCap_tx_message;
static uint8_t    SuperCap_can_send_data[8];  
static CAN_TxHeaderTypeDef  communication_tx_message;
static uint8_t    communication_can_send_data[8];
static CAN_TxHeaderTypeDef  chassis_data_tx_message;
static uint8_t    chassis_data_can_send_data[8];
static CAN_TxHeaderTypeDef  velocity_tx_message;
static uint8_t    velocity_can_send_data[8];
static CAN_TxHeaderTypeDef  rc_data_tx_message;
static uint8_t    rc_data_can_send_data[8];
static CAN_TxHeaderTypeDef  trigger_tx_message;
static uint8_t    trigger_can_send_data[8];

static motor_measure_t trigger_motor;   // feed motor (M2006, ID 0x205)

static CommunicationTypeDef communication_rx_data;
static Chassis_dataTypeDef  chassis_rx_data;

/* 遥控器转发帧(0x300)接收数据, 底盘板侧使用 */
RC_dataTypeDef rc_rx_data;
uint32_t g_rc_can_last_tick = 0;

/* CAN1 最新接收帧缓存，仅在中断中写入，由任务读取后通过 USB 打印 */
static uint32_t g_can1_log_id;
static uint8_t g_can1_log_dlc;
static uint8_t g_can1_log_data[8];
static volatile uint8_t g_can1_log_new;


//read communication data 
void get_communication_data(CommunicationTypeDef* ptr, uint8_t *data)
{
  ptr->designation = data[0];
  ptr->level = data[1];
  ptr->heat_limit =  ((int16_t)data[2] << 8) | data[3];
  ptr->current_heat = ((int16_t)data[4] << 8) | data[5];
  ptr->shoot_speed = ((int16_t)data[6] << 8) | data[7];
}
//read chassis data 
void get_chassis_data(Chassis_dataTypeDef* ptr, uint8_t *data)
{ 
	ptr->PIDwv_out =  ((int16_t)data[0] << 8 | data[1]);
  ptr->PIDspin_out =  ((int16_t)data[2] << 8 | data[3]);
}

// 解析遥控器转发帧 (0x300), 底盘板侧使用
void get_rc_data(RC_dataTypeDef *ptr, uint8_t *data)
{
  ptr->ch2 = ((int16_t)data[0] << 8) | data[1];
  ptr->ch3 = ((int16_t)data[2] << 8) | data[3];
  ptr->s1  = data[4];
  ptr->seq = data[5];
  ptr->s2  = data[7];
}

/**
  * @brief          HAL CAN FIFO0 回调函数，接收电机数据
  * @param[in]      hcan: CAN 句柄指针
  * @retval         none
  */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  CAN_RxHeaderTypeDef rx_header;
  uint8_t rx_data[10];
  uint8_t i;

#if CHASSIS_TRACE_ENABLE
  uint32_t fifo0 = hcan->Instance == CAN1 ? hcan->Instance->RF0R : 0u;
  HAL_StatusTypeDef trace_rx = HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);
  uint32_t trace_bus = hcan->Instance == CAN1 ? 0u : 1u;
  uint32_t trace_valid = trace_rx == HAL_OK && rx_header.IDE == CAN_ID_STD &&
                         rx_header.RTR == CAN_RTR_DATA && rx_header.DLC == 8u;
  if (trace_enabled && trace_rx != HAL_OK) Trace_BadRx(trace_bus, 1u);
#else
  HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);
#endif

  // 调试：打印 CAN1 收到的所有帧 ID
  /* 中断中只保存最新帧，不执行 USB 格式化或发送，避免阻塞 CAN 接收 */
  if ((hcan->Instance == CAN1) && (rx_header.IDE == CAN_ID_STD) &&
      (rx_header.RTR == CAN_RTR_DATA))
  {
    g_can1_log_id = rx_header.StdId;
    g_can1_log_dlc = (rx_header.DLC <= 8U) ? rx_header.DLC : 8U;
    for (i = 0; i < 8U; i++)
    {
      g_can1_log_data[i] = (i < g_can1_log_dlc) ? rx_data[i] : 0U;
    }
    g_can1_log_new = 1U;
  }

  switch (rx_header.StdId)
  {
  case CAN_SUPERCAP_RX_ID:
    /* 只解析 CAN1 上标准格式的 8 字节超电回传帧，防止误收其他数据 */
    if ((hcan->Instance == CAN1) && (rx_header.IDE == CAN_ID_STD) && (rx_header.DLC == 8))
    {
      capcan_rx_051(rx_data);
    }
    break;

  case CAN_CHASSIS_DATA_ID:
		{
			get_chassis_data(&chassis_rx_data,rx_data);
			break;
		}
  case CAN_RC_DATA_ID:  /* 0x300 遥控器转发帧 */
    {
      get_rc_data(&rc_rx_data, rx_data);
      g_rc_can_last_tick = HAL_GetTick();
      g_rc_last_frame_tick = g_rc_can_last_tick;
#if CHASSIS_TRACE_ENABLE
      if (trace_valid && hcan->Instance == CAN1)
          Handover_Rc(rc_rx_data.s1, rc_rx_data.seq, rc_rx_data.ch2,
                      rc_rx_data.ch3, g_rc_can_last_tick, fifo0);
      if (trace_enabled && trace_rx == HAL_OK) {
          if (trace_valid && hcan->Instance == CAN1)
              Trace_Rc(rx_data[4], rx_data[0] == 4u && rx_data[1] == 0u &&
                       rx_data[2] == 4u && rx_data[3] == 0u, rx_data[5]);
          else Trace_BadRx(trace_bus, 0u);
      }
#endif
      break;
    }
  case CAN_3508_M1_ID: // 0x201
  case CAN_3508_M2_ID:
  case CAN_3508_M3_ID:
  case CAN_3508_M4_ID:
  {
    static uint8_t i = 0;
    // 获取电机索引
    i = rx_header.StdId - CAN_3508_M1_ID;
    get_motor_measure(&motor_chassis[i], rx_data);
#if CHASSIS_TRACE_ENABLE
    if (trace_valid && hcan->Instance == CAN2)
        Handover_Wheel(i, motor_chassis[i].speed_rpm, HAL_GetTick());
    if (trace_enabled && trace_rx == HAL_OK) {
        if (trace_valid && hcan->Instance == CAN2) Trace_Feedback(i);
        else Trace_BadRx(trace_bus, 0u);
    }
#endif
    break;
  }

  case CAN_TRIGGER_MOTOR_ID: // 0x205, feed motor feedback
    get_motor_measure(&trigger_motor, rx_data);
    break;

  default:
    break;
  }

  // DM 电机反馈解析（仅在 CAN1 上）
  if (hcan->Instance == CAN1)
  {
    switch (rx_header.StdId)
    {
    case 0x12:
      CAN_1.p_int[0] = (rx_data[1] << 8) | rx_data[2];
      CAN_1.v_int[0] = (rx_data[3] << 4) | (rx_data[4] >> 4);
      CAN_1.t_int[0] = ((rx_data[4] & 0xF) << 8) | rx_data[5];
      CAN_1.position[0] = uint_to_float(CAN_1.p_int[0], P_MIN_4310, P_MAX_4310, 16);
      CAN_1.velocity[0] = uint_to_float(CAN_1.v_int[0], V_MIN_4310, V_MAX_4310, 12);
      CAN_1.torque[0]   = uint_to_float(CAN_1.t_int[0], T_MIN_4310, T_MAX_4310, 12);
#if CHASSIS_TRACE_ENABLE
      if (trace_valid) Handover_Yaw(CAN_1.position[0], HAL_GetTick());
#endif
    
      break;
    default:
      break;
    }
  }
}

/*
 * 读取并清除最新 CAN1 帧标志。
 * 短暂关闭中断保证 ID、长度和数据来自同一帧，退出前恢复中断状态。
 */
uint8_t CAN1_GetLatestRxFrame(uint32_t *std_id, uint8_t *dlc, uint8_t data[8])
{
  uint32_t primask = __get_PRIMASK();
  uint8_t new_frame;
  uint8_t i;

  __disable_irq();
  new_frame = g_can1_log_new;
  if (new_frame)
  {
    *std_id = g_can1_log_id;
    *dlc = g_can1_log_dlc;
    for (i = 0; i < 8U; i++)
    {
      data[i] = g_can1_log_data[i];
    }
    g_can1_log_new = 0U;
  }
  if (primask == 0U)
  {
    __enable_irq();
  }

  return new_frame;
}

/**
  * @brief          发送底盘 3508 电机控制电流(0x201,0x202,0x203,0x204)
  * @param[in]      motor1: (0x201) 3508 电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor2: (0x202) 3508 电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor3: (0x203) 3508 电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor4: (0x204) 3508 电机控制电流, 范围 [-16384,16384]
  * @retval         none
  */
void CAN_cmd_chassis_reset_ID(void)
{
  uint32_t send_mail_box;
  chassis_tx_message.StdId = 0x700;
  chassis_tx_message.IDE = CAN_ID_STD;
  chassis_tx_message.RTR = CAN_RTR_DATA;
  chassis_tx_message.DLC = 0x08;
  chassis_can_send_data[0] = 0;
  chassis_can_send_data[1] = 0;
  chassis_can_send_data[2] = 0;
  chassis_can_send_data[3] = 0;
  chassis_can_send_data[4] = 0;
  chassis_can_send_data[5] = 0;
  chassis_can_send_data[6] = 0;
  chassis_can_send_data[7] = 0;

  HAL_CAN_AddTxMessage(&hcan2, &chassis_tx_message, chassis_can_send_data, &send_mail_box);
}

/**
  * @brief          发送电机控制电流(0x201,0x202,0x203,0x204)
  * @param[in]      motor1: (0x201) 3508电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor2: (0x202) 3508电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor3: (0x203) 3508电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor4: (0x204) 3508电机控制电流, 范围 [-16384,16384]
  * @retval         none
  */
void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
{
  uint32_t send_mail_box;
  chassis_tx_message.StdId = CAN_CHASSIS_ALL_ID;
  chassis_tx_message.IDE = CAN_ID_STD;
  chassis_tx_message.RTR = CAN_RTR_DATA;
  chassis_tx_message.DLC = 0x08;
  chassis_can_send_data[0] = motor1 >> 8;
  chassis_can_send_data[1] = motor1;
  chassis_can_send_data[2] = motor2 >> 8;
  chassis_can_send_data[3] = motor2;
  chassis_can_send_data[4] = motor3 >> 8;
  chassis_can_send_data[5] = motor3;
  chassis_can_send_data[6] = motor4 >> 8;
  chassis_can_send_data[7] = motor4;

#if CHASSIS_TRACE_ENABLE
  if (trace_active) trace_active->t_req = DWT->CYCCNT;
  HAL_StatusTypeDef trace_tx = HAL_CAN_AddTxMessage(&hcan2, &chassis_tx_message, chassis_can_send_data, &send_mail_box);
  if (trace_active) {
      Trace_TxResult(DWT->CYCCNT, trace_tx == HAL_OK);
      if (trace_tx != HAL_OK) {
          g_trace.head.tx_error = hcan2.ErrorCode;
          g_trace.head.tx_esr = hcan2.Instance->ESR;
          g_trace.head.tx_tsr = hcan2.Instance->TSR;
      }
  }
#else
  HAL_CAN_AddTxMessage(&hcan2, &chassis_tx_message, chassis_can_send_data, &send_mail_box);
#endif
}

/**
  * @brief          Send feed motor current command via 0x1FF slot 1 (feedback ID 0x205)
  * @param[in]      current: M2006 current command, range [-10000,10000]
  * @retval         none
  * @note           sent on hcan2 (chassis motor bus); change to hcan1 if the motor is wired there
  */
void CAN_cmd_trigger(int16_t current)
{
  uint32_t send_mail_box;
  trigger_tx_message.StdId = CAN_TRIGGER_CMD_ID;
  trigger_tx_message.IDE = CAN_ID_STD;
  trigger_tx_message.RTR = CAN_RTR_DATA;
  trigger_tx_message.DLC = 0x08;
  trigger_can_send_data[0] = current >> 8;
  trigger_can_send_data[1] = current;
  trigger_can_send_data[2] = 0;
  trigger_can_send_data[3] = 0;
  trigger_can_send_data[4] = 0;
  trigger_can_send_data[5] = 0;
  trigger_can_send_data[6] = 0;
  trigger_can_send_data[7] = 0;

  HAL_CAN_AddTxMessage(&hcan2, &trigger_tx_message, trigger_can_send_data, &send_mail_box);
}

/**
  * @brief          Return feed motor feedback pointer
  * @param[in]      none
  * @retval         motor feedback pointer
  */
const motor_measure_t *get_trigger_motor_measure_point(void)
{
  return &trigger_motor;
}

/**
  * @brief          发送超级电容控制数据(0x061)
  * @param[in]      status: 超级电容使能状态
  * @param[in]      feedbackRefereePowerLimit: 裁判系统底盘功率上限
  * @param[in]      feedbackRefereeEnergyBuffer: 裁判系统底盘缓冲能量
  * @retval         none
  */
void CAN_cmd_SuperCap(uint8_t status, uint16_t feedbackRefereePowerLimit, uint16_t feedbackRefereeEnergyBuffer)
{
    uint32_t send_mail_box;
    SuperCap_tx_message.StdId =   CAN_SUPERCAP_TX_ID;
    SuperCap_tx_message.IDE = CAN_ID_STD;
    SuperCap_tx_message.RTR = CAN_RTR_DATA;
    SuperCap_tx_message.DLC = 0x08;
    SuperCap_can_send_data[0] = status;
    SuperCap_can_send_data[1] = feedbackRefereePowerLimit;
    SuperCap_can_send_data[2] = feedbackRefereePowerLimit >> 8;
    SuperCap_can_send_data[3] = feedbackRefereeEnergyBuffer;
    SuperCap_can_send_data[4] = feedbackRefereeEnergyBuffer >> 8;
    SuperCap_can_send_data[5] = 0;
    SuperCap_can_send_data[6] = 0;
    SuperCap_can_send_data[7] = 0;

  HAL_CAN_AddTxMessage(&CHASSIS_CAN, &SuperCap_tx_message, SuperCap_can_send_data, &send_mail_box);
}

/**
  * @brief          发送板间通信数据(0x666)
  * @param[in]      designation: 队伍颜色(红/蓝)
  * @param[in]      level: 机器人等级
  * @param[in]      heat_limit: 枪口热量上限
  * @param[in]      current_heat: 枪口当前热量
  * @param[in]      shoot_speed: 弹丸初速限制
  * @retval         none
  */
void CAN_cmd_judgedata(uint8_t designation, uint8_t level, int16_t heat_limit, int16_t current_heat,int16_t shoot_speed)
{
  uint32_t send_mail_box;
    communication_tx_message.StdId = CAN_COMMUNICATION_ID;
    communication_tx_message.IDE = CAN_ID_STD;
    communication_tx_message.RTR = CAN_RTR_DATA;
    communication_tx_message.DLC = 0x08;
    communication_can_send_data[0] = designation;//red or blue
    communication_can_send_data[1] = level;
    communication_can_send_data[2] = heat_limit >> 8;
    communication_can_send_data[3] = heat_limit;
    communication_can_send_data[4] = current_heat >> 8;
    communication_can_send_data[5] = current_heat;
    communication_can_send_data[6] = shoot_speed >> 8;
    communication_can_send_data[7] = shoot_speed;

  HAL_CAN_AddTxMessage(&CHASSIS_CAN, &communication_tx_message, communication_can_send_data, &send_mail_box);
}

/**
  * @brief          发送底盘数据(0x667)
  * @param[in]      data1: 数据1 (高字节在前)
  * @param[in]      data2: 数据2
  * @param[in]      data3: 数据3
  * @param[in]      data4: 数据4
  * @retval         none
  */
void CAN_cmd_chassis_data(int16_t data1, int16_t data2, int16_t data3, int16_t data4)
{
  uint32_t send_mail_box;
  chassis_data_tx_message.StdId = CAN_CHASSIS_DATA_ID;
  chassis_data_tx_message.IDE = CAN_ID_STD;
  chassis_data_tx_message.RTR = CAN_RTR_DATA;
  chassis_data_tx_message.DLC = 0x08;
  chassis_data_can_send_data[0] = data1 >> 8;
  chassis_data_can_send_data[1] = data1;
  chassis_data_can_send_data[2] = data2 >> 8;
  chassis_data_can_send_data[3] = data2;
  chassis_data_can_send_data[4] = data3 >> 8;
  chassis_data_can_send_data[5] = data3;
  chassis_data_can_send_data[6] = data4 >> 8;
  chassis_data_can_send_data[7] = data4;

  HAL_CAN_AddTxMessage(&CHASSIS_CAN, &chassis_data_tx_message, chassis_data_can_send_data, &send_mail_box);
}

/**
  * @brief          发送速度数据(0x777)
  * @param[in]      vx: x 方向速度 (高字节在前)
  * @param[in]      vy: y 方向速度
  * @param[in]      wz: 旋转角速度
  * @param[in]      data4: 预留数据
  * @retval         none
  */
void CAN_cmd_velocity(int16_t vx, int16_t vy, int16_t wz, int16_t data4)
{
  uint32_t send_mail_box;
  velocity_tx_message.StdId = CAN_VELOCITY_ID;
  velocity_tx_message.IDE = CAN_ID_STD;
  velocity_tx_message.RTR = CAN_RTR_DATA;
  velocity_tx_message.DLC = 0x08;
  velocity_can_send_data[0] = vx >> 8;
  velocity_can_send_data[1] = vx;
  velocity_can_send_data[2] = vy >> 8;
  velocity_can_send_data[3] = vy;
  velocity_can_send_data[4] = wz >> 8;
  velocity_can_send_data[5] = wz;
  velocity_can_send_data[6] = data4 >> 8;
  velocity_can_send_data[7] = data4;

  HAL_CAN_AddTxMessage(&CHASSIS_CAN, &velocity_tx_message, velocity_can_send_data, &send_mail_box);
}

/**
  * @brief          发送遥控器数据到底盘板 (0x300)
  * @param[in]      ch2: 遥控器通道2原始值
  * @param[in]      ch3: 遥控器通道3原始值
  * @param[in]      s1:  右拨杆档位
  * @param[in]      seq: 心跳计数, 底盘板据此判断链路是否正常
  * @retval         none
  */
void CAN_cmd_rc_data(int16_t ch2, int16_t ch3, uint8_t s1, uint8_t seq)
{
  uint32_t send_mail_box;
  rc_data_tx_message.StdId = CAN_RC_DATA_ID;
  rc_data_tx_message.IDE = CAN_ID_STD;
  rc_data_tx_message.RTR = CAN_RTR_DATA;
  rc_data_tx_message.DLC = 0x08;
  rc_data_can_send_data[0] = ch2 >> 8;
  rc_data_can_send_data[1] = ch2;
  rc_data_can_send_data[2] = ch3 >> 8;
  rc_data_can_send_data[3] = ch3;
  rc_data_can_send_data[4] = s1;
  rc_data_can_send_data[5] = seq;
  rc_data_can_send_data[6] = 0;
  rc_data_can_send_data[7] = 0;

  HAL_CAN_AddTxMessage(&CHASSIS_CAN, &rc_data_tx_message, rc_data_can_send_data, &send_mail_box);
}

/**
  * @brief          返回右摩擦轮电机数据指针
  * @param[in]      none 
  * @retval         电机数据指针  
  */  /**
  * @brief          返回底盘 3508 电机数据指针
  * @param[in]      i: 电机编号, 范围[0,3]
  * @retval         电机数据指针
  */
const motor_measure_t *get_chassis_motor_measure_point(uint8_t i)
{
  return &motor_chassis[(i & 0x03)];
}

uint8_t canx_send_data(CAN_HandleTypeDef *hcan, uint16_t id, uint8_t *data, uint32_t len)
{
  CAN_TxHeaderTypeDef tx_header;

  tx_header.StdId = id;
  tx_header.ExtId = 0;
  tx_header.IDE = 0;
  tx_header.RTR = 0;
  tx_header.DLC = len;
  /* 找到空的发送邮箱，把数据发送出去 */
  if (HAL_CAN_AddTxMessage(hcan, &tx_header, data, (uint32_t *)CAN_TX_MAILBOX0) != HAL_OK)
  {
    if (HAL_CAN_AddTxMessage(hcan, &tx_header, data, (uint32_t *)CAN_TX_MAILBOX1) != HAL_OK)
    {
      HAL_CAN_AddTxMessage(hcan, &tx_header, data, (uint32_t *)CAN_TX_MAILBOX2);
    }
  }
  return 0;
}

