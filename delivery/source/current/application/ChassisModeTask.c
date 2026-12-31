#include "ChassisModeTask.h"
#include "arm_math.h"
#include "bsp_uart.h"
#include "CAN_receive.h"
#include "FIR.h"
#include "ChassisTrace.h"
#include "ChassisHandover.h"
#include "PidTunerTask.h"

#define CHASSIS_SPEED 3.0f   //底盘速度变换系数
#define MOUSE_CHASSIS_XY_SPEED 600	   //鼠标控制底盘速度变换系数
#define MOUSE_CHASSIS_W_SPEED 600   //鼠标控制底盘速度变换系数
#define CHASSIS_CMD_TIMEOUT_MS 50

/* 底盘跟随:斜坡限幅与静摩擦死区(借鉴 Climber 舵轮方案) */
#define CHASSIS_FOLLOW_RAMP_DEG   15.0f   // 跟随误差每拍最大变化量(任务周期1ms,与Climber开源一致,约15000°/s),防止角度突变导致底盘猛冲
#define CHASSIS_FOLLOW_DEADZONE   80.0f
#define CHASSIS_FOLLOW_SLEW_RATE  300.0f  // 跟随输出每拍(1ms)最大变化量,限制加速度让底盘软启动软停止,减小云台惯性反弹   // 跟随输出死区:小于该值时衰减到1%,消除零点附近的静摩擦嗡鸣和震颤


extern ChassisSpeed_t chassis;
extern RC_ctrl_t RC_Ctl;
extern DJI3508MotorReceive_t ChassisMotorReceive[4];
extern RobotInit_struct_t Infantry;
extern Gimbal_t gimbal;
extern Pid_Typedef PIDChassisFollowPosition;
extern Pid_Typedef PIDChassisFollowSpeed ;
extern float DJI3508MotorCurrent[4];
RC_ctrl_t rrrr;
Status_t Status;
#include "ChassisHandover.inc"
static uint32_t handover_pending_ack, handover_pending_yaw_tick;
extern Pid_Typedef Chassis_W;;

char Chassis_Mode_Flag=0;
float SkewPosition=0;
float SkewAngle=0;
float ResetPosition=0;
float SelfProectHandle=0.0f;

int16_t ChassisMotorAverageSpeed=0;
int ChassisWSet=0;

float Theta=0;
static float chassis_follow_yaw_ref = 0;
float ChassisFollowTargetAngle = 0;   // 底盘跟随的目标云台角度(供VOFA观测)
static int32_t follow_err = 0;
static float follow_err_ramped = 0;
static float follow_w_smooth = 0;    // 加速度限制后的跟随输出(状态变量,跨周期保持)   // 斜坡限幅后的跟随误差(状态变量,跨周期保持)
float follow_dbg_w_out = 0;    // debug mirror of follow_w_out for VOFA
float follow_dbg_w_smooth = 0; // debug mirror of follow_w_smooth for VOFA
int ChassisSpeedRaw_X=0;
int ChassisSpeedRaw_Y=0;

float SinTheTa=0;
float CosTheTa=0;
float TanTheTa=0;

float SinSP_TheTa=0;
float CosSP_TheTa=0;
float TanSP_TheTa=0;

static volatile uint8_t chassis_cmd_enable = 0;
static volatile uint32_t chassis_cmd_tick = 0;
static volatile int32_t chassis_cmd_vx = 0;
static volatile int32_t chassis_cmd_vy = 0;
static volatile int32_t chassis_cmd_wz = 0;

void chassisMode_use_cmd(int32_t vx, int32_t vy, int32_t wz)
{
    chassis_cmd_vx = vx;
    chassis_cmd_vy = vy;
    chassis_cmd_wz = wz;
   // chassis_cmd_tick = HAL_GetTick();
    chassis_cmd_enable = 1;
}

/******
 * 函数名ChassisTheta_Continuous
 * 功能说明：底盘角度连续化函数
 * 形参：无
 * 返回值：底盘连续化角度
 */
float ChassisTheta_Continuous(void)
{
    float theta;

#if Robot_ID == 3
    theta = -((gimbal.Yaw.Motor - Infantry.Yaw_init) / 360.0f * 2.0f * pi);
  
#else
    theta = -((gimbal.Yaw.Motor - Infantry.Yaw_init) / 360.0f * 2.0f * pi);
#endif

    while(theta >= 2.0f * pi)
    {
        theta -= 2.0f * pi;
    }
    while(theta < 0.0f)
    {
        theta += 2.0f * pi;
    }

    return theta;
}

/***********************************************************************************
 * 函   数  名: ChassisPositionAngle_Transfrom
 * 功 能 说 明: 角度转换函数(将电机编码值转换为角度值-180~180)
 * 形      参:当前角度与初始角度的差值
 * 返  回  值:
 * ****************************************************************************** */
float ChassisPositionAngle_Transfrom(float InitPostion)
{
   /**
     * 该函数将区分当前刻度值位于规定正方向的左边还是右边
     * 右边为正，左边为负
     * 变量SkewPosition为当前刻度与正方向刻度之差(区分正负)
     * 变量SkewAngle为当前位置离正方向的角度(区分正负)
     */
    SkewPosition=InitPostion-gimbal.Yaw.Motor;

    while(SkewPosition>=180.0f)
    {
        SkewPosition-=360.0f;
    }
    while(SkewPosition<-180.0f)
    {
        SkewPosition+=360.0f;
    }
    SkewAngle=SkewPosition;
    return -SkewAngle;
}

/***********************************************************************************
 * 函   数  名: Chassis_OmniDirectional_control
 * 功 能 说 明: 全向轮方向控制函数(3步兵模式/7哨兵模式)
 * 形      参:无
 * 返  回  值:无
 * ****************************************************************************** */
void Chassis_OmniDirectional_control()
{
    float raw_x = 0;
    float raw_y = 0;
    if((HAL_GetTick() - g_rc_can_last_tick) < RC_CAN_TIMEOUT_MS)
    {
        raw_x = (rc_rx_data.ch2 - 1024) * CHASSIS_SPEED;

        raw_y = (rc_rx_data.ch3 - 1024) * CHASSIS_SPEED;
    }

    chassis.ChassisSpeedset_X = CosTheTa * raw_x + SinTheTa * raw_y;
    chassis.ChassisSpeedset_Y = -SinTheTa * raw_x + CosTheTa * raw_y;
}

/***********************************************************************************
 * 函   数   名: Chassis_OmniDirectional_Mouse_control
 * ****************************************************************************** */
void Chassis_OmniDirectional_Mouse_control(RC_ctrl_t RC_Ctl)
{
    float raw_x = ( RC_Ctl.key.d - RC_Ctl.key.a)*MOUSE_CHASSIS_XY_SPEED*CHASSIS_SPEED;  //左右
    float raw_y = ( RC_Ctl.key.w - RC_Ctl.key.s)*MOUSE_CHASSIS_XY_SPEED*CHASSIS_SPEED;  //前后

    chassis.ChassisSpeedset_X = CosTheTa * raw_x + SinTheTa * raw_y;
    chassis.ChassisSpeedset_Y = -SinTheTa * raw_x + CosTheTa * raw_y;
}

/***********************************************************************************
 * 函   数  名: Chassis_Follow_OmniDirectional_control
 * 功 能 说 明: 全向轮底盘跟随方向控制函数
 * 形      参:无
 * 返  回  值:无
 * ****************************************************************************** */
void Chassis_Follow_OmniDirectional_control(float ResetPosition)
{
    /* All headings use the same follow setpoint */
    PIDChassisFollowPosition.SetPoint = gimbal.Yaw.Motor - ResetPosition;
}

/***********************************************************************************
 * 函   数  名: Chassis_Action_Cal
 * 功 能 说 明: 正常模式
 * 形      参:RC_Ctl.rc(rc为Remote类型) RC_Ctl.key(key为Key类型)
 * 返  回  值:无
 * ****************************************************************************** */
void Chassis_FellowAction_Cal(RC_ctrl_t RC_Ctl)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t resume_epoch = handover_epoch;
    uint8_t held = handover_state;
    int16_t held_x = handover_rc.x, held_y = handover_rc.y;
    uint32_t yaw_tick = handover_yaw_observed_tick;
    float yaw = handover_yaw_observed;
    uint8_t post_grant_yaw = held == HO_REBASE && handover_yaw_observed_valid &&
        Handover_ReadyYaw(HAL_GetTick(), handover_rebase_tick, yaw_tick);
    __set_PRIMASK(mask);
    uint8_t rebase = held == HO_REBASE && handover_ack != resume_epoch && post_grant_yaw;
    if(Chassis_Mode_Flag != Chassis_Action_Mode || rebase)
    {
        Chassis_Mode_Flag = Chassis_Action_Mode;
        chassis_follow_yaw_ref = rebase ? yaw : gimbal.Yaw.Motor;
        ChassisFollowTargetAngle = chassis_follow_yaw_ref;   // 切入跟随时记录目标角度
        follow_err = 0;
        follow_err_ramped = 0;   // 模式切换时斜坡状态一并复位,避免残留旧误差
        follow_w_smooth = 0;    // 加速度限制状态同步复位
        PID_Reset(&PIDChassisFollowPosition);
        PID_Reset(&PIDChassisFollowSpeed);
    }

    Theta = ChassisTheta_Continuous();
    SinTheTa = arm_sin_f32(Theta);
    CosTheTa = arm_cos_f32(Theta);

    if(Status.ControlMode == RCMode)
    {
        if (held == HO_PASS) {
            Chassis_OmniDirectional_control();
        } else {
            float raw_x = (held_x - 1024) * CHASSIS_SPEED;
            float raw_y = (held_y - 1024) * CHASSIS_SPEED;
            chassis.ChassisSpeedset_X = CosTheTa * raw_x + SinTheTa * raw_y;
            chassis.ChassisSpeedset_Y = -SinTheTa * raw_x + CosTheTa * raw_y;
        }
    }

    if(Status.ControlMode == MouseKeyMode)
    {
        Chassis_OmniDirectional_Mouse_control(RC_Ctl);
    }

    /* cascade follow: position loop on yaw ecd error, speed loop on chassis gyro */
    follow_err = (int32_t)(rebase ? yaw : gimbal.Yaw.Motor) - (int32_t)chassis_follow_yaw_ref;
    follow_err = (follow_err % 360 + 540) % 360 - 180;

    /* 斜坡限幅:跟随误差每拍最多逼近 CHASSIS_FOLLOW_RAMP_DEG 度,
       云台角度突变时位置环看到的是平滑轨迹,底盘不会甩尾 */
    float follow_err_delta = (float)follow_err - follow_err_ramped;
    if (follow_err_delta > CHASSIS_FOLLOW_RAMP_DEG)
        follow_err_ramped += CHASSIS_FOLLOW_RAMP_DEG;
    else if (follow_err_delta < -CHASSIS_FOLLOW_RAMP_DEG)
        follow_err_ramped -= CHASSIS_FOLLOW_RAMP_DEG;
    else
        follow_err_ramped = (float)follow_err;

    PIDChassisFollowPosition.SetPoint    = 0;
    PIDChassisFollowPosition.ActualValue = LowPass(follow_err_ramped,
                                                   PIDChassisFollowPosition.ActualValue,
                                                   K_ChassisFellowPosition);

    PIDChassisFollowSpeed.SetPoint    = PID_Calc(&PIDChassisFollowPosition);
    float follow_gyro_raw = gimbal.Yaw.GyroAngularSpeed;
    PIDChassisFollowSpeed.ActualValue = LowPass(follow_gyro_raw,
                                                PIDChassisFollowSpeed.ActualValue,
                                                K_ChassisFellowSpeed);

    float follow_w_out = PID_Calc(&PIDChassisFollowSpeed);

    /* 衰减死区:输出小于阈值时衰减到1%,要么给足电流克服静摩擦,
       要么干脆不输出,避免零点附近的电调嗡鸣与原地震颤 */
    if (fabsf(follow_w_out) < CHASSIS_FOLLOW_DEADZONE)
        follow_w_out *= 0.01f;

    /* 加速度限制(斜坡):跟随输出每拍最多变化 CHASSIS_FOLLOW_SLEW_RATE,
       底盘软启动软停止,避免急停时云台因惯性反向回弹 */
    float follow_w_delta = follow_w_out - follow_w_smooth;
    if (follow_w_delta > CHASSIS_FOLLOW_SLEW_RATE)
        follow_w_delta = CHASSIS_FOLLOW_SLEW_RATE;
    else if (follow_w_delta < -CHASSIS_FOLLOW_SLEW_RATE)
        follow_w_delta = -CHASSIS_FOLLOW_SLEW_RATE;
    follow_w_smooth += follow_w_delta;

    if (held != HO_PASS) follow_w_smooth = 0;
    chassis.ChassisSpeedset_W = follow_w_smooth;
    if (rebase) {
        handover_pending_ack = resume_epoch;
        handover_pending_yaw_tick = yaw_tick;
    }
    follow_dbg_w_out = follow_w_out;
    follow_dbg_w_smooth = follow_w_smooth;
#if CHASSIS_TRACE_ENABLE
    Trace_SyncFollow(chassis_follow_yaw_ref, (float)follow_err, follow_err_ramped,
                     PIDChassisFollowPosition.ActualValue, PIDChassisFollowSpeed.SetPoint,
                     follow_gyro_raw, PIDChassisFollowSpeed.ActualValue,
                     follow_w_out, follow_w_smooth, chassis.ChassisSpeedset_X,
                     chassis.ChassisSpeedset_Y, chassis.ChassisSpeedset_W);
#endif

}

/***********************************************************************************
 * 函   数  名: Chassis_SelfProtect_Cal
 * 功 能 说 明: 小陀螺
 * 形      参:无
 * 返  回  值:无
 * ****************************************************************************** */
void Chassis_SelfProtect_Cal(RC_ctrl_t RC_Ctl)
{
    if(Chassis_Mode_Flag!=Chassis_SelfProtect_Mode)
    {
        Chassis_Mode_Flag=Chassis_SelfProtect_Mode;
    }

    Theta = ChassisTheta_Continuous();
  
	SinTheTa=arm_sin_f32(Theta);
    CosTheTa=arm_cos_f32(Theta);
    if(Status.ControlMode==RCMode)
    {
        Chassis_OmniDirectional_control();
    }
    if(Status.ControlMode==MouseKeyMode)
    {
        Chassis_OmniDirectional_Mouse_control(RC_Ctl);
    }

    ChassisWSet = -20000; 
    ChassisMotorAverageSpeed = (ChassisMotorReceive[0].RealSpeed + ChassisMotorReceive[1].RealSpeed 
        + ChassisMotorReceive[2].RealSpeed + ChassisMotorReceive[3].RealSpeed)/4;
	Chassis_W.SetPoint = ChassisWSet;
    Chassis_W.ActualValue = (ChassisMotorAverageSpeed);
	chassis.ChassisSpeedset_W= PID_Calc(&Chassis_W);
}


/***********************************************************************************
 * 函   数  名: Chassis_Surround_Cal
 * 功 能 说 明: 无头模式
 * 形      参:无
 * 返  回  值:无
 * ****************************************************************************** */
void Chassis_Surround_Cal(RC_ctrl_t RC_Ctl)
{
    if(Chassis_Mode_Flag!=Chassis_Surround_Mode)
    {
        Chassis_Mode_Flag=Chassis_Surround_Mode;
    }
    Theta = ChassisTheta_Continuous();

    SinTheTa=arm_sin_f32(Theta);
    CosTheTa=arm_cos_f32(Theta);

    if(Status.ControlMode==RCMode)
    {
        Chassis_OmniDirectional_control();
		chassis.ChassisSpeedset_W=0;
    }
     if(Status.ControlMode==MouseKeyMode)
     {
        Chassis_OmniDirectional_Mouse_control(RC_Ctl);
	 	chassis.ChassisSpeedset_W=0;
     }
}

/***************************************************************************
 * 函   数  名: Chassis_LockUp_Cal
 * 功 能 说 明: 底盘锁死    
 * 形      参:无
 * 返  回  值:无
 * ************************************************************************ */
void Chassis_LockUp_Cal()
{
    if(Chassis_Mode_Flag!=Chassis_LockUp_Mode)
    {
        Chassis_Mode_Flag=Chassis_LockUp_Mode;
    }
    chassis.ChassisSpeedset_X=chassis.ChassisSpeedset_Y=PIDChassisFollowPosition.SetPoint=0;
	chassis.ChassisSpeedset_W=0;
}

/***********************************************************************************
 * 函   数  名: Chassis_Auto_GOGOGO
 * 功 能 说 明: 自动模式
 * 形      参:无
 * 返  回  值:无
 * ****************************************************************************** */
//启用该模式需要把 OmniDirectionalMODE 设为 7

void Chassis_Auto_GOGOGO(){

//    if(chassis_cmd_enable)
//    {
        Theta = ChassisTheta_Continuous();
		SinTheTa=arm_sin_f32(Theta);
		CosTheTa=arm_cos_f32(Theta);
        Chassis_OmniDirectional_control();

         ResetPosition=-(Theta)/6.28318f*360.0f;
		
         ChassisWSet = -3000; 
    ChassisMotorAverageSpeed = (ChassisMotorReceive[0].RealSpeed + ChassisMotorReceive[1].RealSpeed 
        + ChassisMotorReceive[2].RealSpeed + ChassisMotorReceive[3].RealSpeed)/4;
	Chassis_W.SetPoint = ChassisWSet;
    Chassis_W.ActualValue = (ChassisMotorAverageSpeed);
	chassis.ChassisSpeedset_W= PID_Calc(&Chassis_W);
        
//		chassis_cmd_enable = 0;
    
}
/*  ***********************************************************************************
 * 函   数  名: ChassisMode_Select
 * 功 能 说 明: 底盘模式选择
 * 形      参:无
 * 返  回  值:无
 * ****************************************************************************** */
void ChassisMode_Select(void)
{
#if CHASSIS_TRACE_ENABLE
    ++g_trace_mode_seq;
    __DMB();
#endif
    uint32_t rc_mask = __get_PRIMASK();
    __disable_irq();
    uint8_t rc_mode_at_publish = handover_rc.mode;
    uint32_t rc_epoch_at_publish = handover_rc.mode_epoch;
    uint32_t move_at_publish = handover_rc.move_epoch;
    __set_PRIMASK(rc_mask);
    handover_pending_ack = 0;
    short mode_at_publish = Status.ChassisMode;
    switch(mode_at_publish)
    {
        case Chassis_LockUp_Mode:
                Chassis_LockUp_Cal();
            break;

        case Chassis_Action_Mode:
			   chassis.ChassisSpeedset_W=0;
                Chassis_FellowAction_Cal(RC_Ctl);
            break;

        case Chassis_SelfProtect_Mode:
                Chassis_SelfProtect_Cal(RC_Ctl);
            break;

        // case Chassis_Solo_Mode:
        //         Chassis_Solo_Cal(RC_ctrl_t *remote_data,RC_ctrl_t key);
        //     break;

        case Chassis_Surround_Mode:
			chassis.ChassisSpeedset_W=0;
            Chassis_Surround_Cal(RC_Ctl);
            break;
		
        case Chassis_Auto_GOGO:
            Chassis_Auto_GOGOGO();
            break;
		
        default:
                Chassis_LockUp_Cal();
            break;
    }
#if CHASSIS_TRACE_ENABLE
    __DMB();
    ++g_trace_mode_seq;
#endif
    rc_mask = __get_PRIMASK();
    __disable_irq();
    if (Status.ControlMode == RCMode &&
        rc_epoch_at_publish == handover_rc.mode_epoch &&
        move_at_publish == handover_rc.move_epoch &&
        ((rc_mode_at_publish == 2u && mode_at_publish == Chassis_SelfProtect_Mode) ||
         (rc_mode_at_publish == 3u && mode_at_publish == Chassis_Action_Mode) ||
         (rc_mode_at_publish == 1u && mode_at_publish == Chassis_Surround_Mode) ||
         (rc_mode_at_publish == 0u && mode_at_publish == Chassis_LockUp_Mode))) {
        handover_mode_published = rc_epoch_at_publish;
        handover_move_published = move_at_publish;
        handover_target_published.x = chassis.ChassisSpeedset_X;
        handover_target_published.y = chassis.ChassisSpeedset_Y;
        handover_target_published.w = chassis.ChassisSpeedset_W;
        if (handover_pending_ack && handover_state == HO_REBASE &&
            handover_pending_ack == handover_epoch &&
            Handover_ReadyYaw(HAL_GetTick(), handover_rebase_tick, handover_pending_yaw_tick) &&
            Handover_Centered(handover_rc.x, handover_rc.y, HO_MOVE_COUNTS)) {
            handover_target_published.x = 0;
            handover_target_published.y = 0;
            handover_target_published.w = 0;
            handover_ack = handover_pending_ack;
        }
    } else {
        handover_mode_published = 0;
    }
    __set_PRIMASK(rc_mask);
}

uint16_t cm=0;
void ChassisMode_Task(void const * argument)
{
    vTaskDelay(1);
    while(1)
    {
        cm++;
        if(cm>500)
        {
            cm=0;
        } 
        ZeroCheck_Cal();
        ChassisMode_Select();
        #if INCLUDE_uxTaskGetStackHighWaterMark
            ChassisMode_High_Water=uxTaskGetStackHighWaterMark(NULL);
        #endif
        osDelay(3);
    }
}