#ifndef CAN_RECEIVE_H
#define CAN_RECEIVE_H

#include "main.h"

#define CHASSIS_CAN hcan1

/* CAN send and receive ID */
typedef enum
{
  CAN_CHASSIS_ALL_ID = 0x200,

  CAN_3508_M1_ID = 0x201,
  CAN_3508_M2_ID = 0x202,
  CAN_3508_M3_ID = 0x203,
  CAN_3508_M4_ID = 0x204,

  CAN_TRIGGER_MOTOR_ID = 0x205,
  CAN_TRIGGER_CMD_ID = 0x1FF,


	CAN_SUPERCAP_RX_ID = 0x051,
	CAN_SUPERCAP_TX_ID = 0x061,
	CAN_COMMUNICATION_ID = 0x666,
	CAN_CHASSIS_DATA_ID = 0x667,
	CAN_VELOCITY_ID = 0x777,
	CAN_RC_DATA_ID = 0x300,

} can_msg_id_e;

// rm motor data
typedef struct
{
  uint8_t temperate;
  uint16_t ecd;
  int16_t speed_rpm;
  int16_t given_current;
  int16_t last_ecd;
} motor_measure_t;

//板间通信结构体
typedef struct
{
	  uint8_t designation;
	  uint8_t level;
    int16_t heat_limit;
	  int16_t current_heat;
    int16_t shoot_speed;
} CommunicationTypeDef;
	typedef struct
{ 
	int16_t vx;
	int16_t vy;
	uint8_t mode;
	uint8_t gimbal_control;
	uint8_t supercap_control;	
	uint8_t trigger_control;
} Gimbal_controlTypeDef;
typedef struct
{ 
	int16_t PIDwv_out;
  int16_t PIDspin_out;
} Chassis_dataTypeDef;

// 云台板 -> 底盘板 遥控器转发数据结构体
typedef struct
{
    int16_t ch2;
    int16_t ch3;
    uint8_t s1;
    uint8_t seq;
    uint8_t s2;
} RC_dataTypeDef;

/**
 * @retval         none
 */

/**
 * @brief          Send CAN frame with ID 0x700 to clear 3508 motor error state
 * @param[in]      none
 * @retval         none
 */
extern void CAN_cmd_chassis_reset_ID(void);


/**
 * @brief          Send current commands for four chassis motors
 * @param[in]      motor1: (0x201) 3508 current command, range [-16384,16384]
 * @param[in]      motor2: (0x202) 3508 current command, range [-16384,16384]
 * @param[in]      motor3: (0x203) 3508 current command, range [-16384,16384]
 * @param[in]      motor4: (0x204) 3508 current command, range [-16384,16384]
 * @retval         none
 */
extern void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);

/**
 * @brief          Send super capacitor control data (0x061)
 * @param[in]      status: super capacitor enable status
 * @param[in]      feedbackRefereePowerLimit: chassis power limit from referee
 * @param[in]      feedbackRefereeEnergyBuffer: chassis energy buffer from referee
 * @retval         none
 */
extern void CAN_cmd_SuperCap(uint8_t status, uint16_t feedbackRefereePowerLimit, uint16_t feedbackRefereeEnergyBuffer);

/**
 * @brief          Send inter-board communication data (0x666)
 * @param[in]      designation: team color (red or blue)
 * @param[in]      level: robot level
 * @param[in]      heat_limit: shooter heat limit
 * @param[in]      current_heat: shooter current heat
 * @param[in]      shoot_speed: bullet initial speed limit
 * @retval         none
 */
extern void CAN_cmd_judgedata(uint8_t designation, uint8_t level, int16_t heat_limit, int16_t current_heat, int16_t shoot_speed);

/**
 * @brief          Send chassis data (0x667)
 * @param[in]      data1 ~ data4: payload, big-endian int16
 * @retval         none
 */
extern void CAN_cmd_chassis_data(int16_t data1, int16_t data2, int16_t data3, int16_t data4);

/**
 * @brief          Send chassis velocity data (0x777)
 * @param[in]      vx: x-axis velocity
 * @param[in]      vy: y-axis velocity
 * @param[in]      wz: angular velocity
 * @param[in]      data4: reserved
 * @retval         none
 */
extern void CAN_cmd_velocity(int16_t vx, int16_t vy, int16_t wz, int16_t data4);

/**
 * @brief          发送遥控器数据到底盘板 (0x300)
 * @param[in]      ch2: 遥控器通道2原始值
 * @param[in]      ch3: 遥控器通道3原始值
 * @param[in]      s1:  右拨杆档位
 * @param[in]      seq: 心跳计数, 底盘板据此判断链路是否正常
 * @retval         none
 */
extern void CAN_cmd_rc_data(int16_t ch2, int16_t ch3, uint8_t s1, uint8_t seq);

/**
 * @brief          解析遥控器转发帧 (0x300), 底盘板侧使用
 * @param[out]     ptr: RC_dataTypeDef 指针
 * @param[in]      data: 8字节CAN数据
 * @retval         none
 */
extern void get_rc_data(RC_dataTypeDef *ptr, uint8_t *data);

/* 0x300 遥控器转发帧接收缓存及最后接收时间戳(链路检测用) */
extern RC_dataTypeDef rc_rx_data;
extern uint32_t g_rc_can_last_tick;

/* 读取最新 CAN1 接收帧，有新帧返回 1，没有新帧返回 0 */
uint8_t CAN1_GetLatestRxFrame(uint32_t *std_id, uint8_t *dlc, uint8_t data[8]);

/* RC CAN forward frame timeout (ms): treat RC link as lost beyond this */
#define RC_CAN_TIMEOUT_MS 100

/**
 * @param[in]      none
 * @retval         motor feedback pointer
 */

/**
 * @param[in]      none
 * @retval         motor data point
 */


/**
 * @param[in]      none
 * @retval         motor data point
 */



/**
 * @brief          Return chassis 3508 motor feedback pointer
 * @param[in]      i: motor index, range [0,3]
 * @retval         motor feedback pointer
 */
extern const motor_measure_t *get_chassis_motor_measure_point(uint8_t i);


uint8_t canx_send_data(CAN_HandleTypeDef *hcan, uint16_t id, uint8_t *data, uint32_t len);

//extern __Motors_t Motors;


/**
 * @brief          Send feed motor current command (0x1FF slot 1, motor feedback ID 0x205)
 * @param[in]      current: M2006 current command, range [-10000,10000]
 * @retval         none
 */
extern void CAN_cmd_trigger(int16_t current);

/**
 * @brief          Return feed motor feedback pointer
 * @param[in]      none
 * @retval         motor feedback pointer
 */
extern const motor_measure_t *get_trigger_motor_measure_point(void);

#endif
