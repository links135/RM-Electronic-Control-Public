#ifndef REMOTE_CONTROL_H
#define REMOTE_CONTROL_H
#include "struct_typedef.h"

/* ----------------------- RC Switch Definition----------------------------- */
#define RC_SW_UP                ((uint16_t)1)
#define RC_SW_MID               ((uint16_t)3)
#define RC_SW_DOWN              ((uint16_t)2)

#define RC_CH_VALUE_MIN         ((uint16_t)364)
#define RC_CH_VALUE_OFFSET      ((uint16_t)1024)
#define RC_CH_VALUE_MAX         ((uint16_t)1684)

/* ----------------------- Data Struct ------------------------------------- */
typedef __packed struct
{
        __packed struct
        {
                int16_t ch[5];
                char s[2];
        } rc;
        __packed struct
        {
                uint8_t press_l;
                uint8_t press_r;
                int16_t x;
                int16_t y;
                int16_t z;

        } mouse;
        __packed struct
        {
                uint16_t w,s,a,d,q,e,r,f,g,z,x,c,v,b,shift,ctrl;
        } key;

} RC_ctrl_t;

typedef struct{
unsigned int RC_DisConnect;
unsigned int F105_DisConect;
unsigned int PitchMotor_DisConnect;
unsigned int YawMotor_DisConnect;
unsigned int Gyro_DisConnect;
unsigned int Friction_DisConnect[2];
unsigned int Pluck_DisConnect;
unsigned int PC_DisConnect;
}Disconnect;

/* RC stick/switch data now arrives via the CAN1 forward frame (0x300, rc_rx_data);
   these globals are kept for the mouse/key control layer and the tuner deadman */
extern RC_ctrl_t RC_Ctl, RC_data_ed;
extern Disconnect Robot_Disconnect;
extern char RC_Control_Flag;
extern char MOUSE_Control_Flag;
extern uint8_t Remote_Receive_Flag;
extern uint32_t g_rc_last_frame_tick;

#endif
