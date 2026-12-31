#ifndef	__PID_H
#define __PID_H

#include "main.h"


typedef struct Bf_PID_T{
	
	float kp, ki, kd, kf;// PID gains
	float outMin, outMax;// PID output limits
	float iOutMin, iOutMax;// integral output limits
	float iSeparation0, iSeparation1;// integral separation and variable integral thresholds
	float iVarScheduleK;// variable integral coefficient
	float dAlpha, fAlpha;// derivative and feed-forward low-pass filter coefficients
	void  (*pid_update)(struct Bf_PID_T*);// PID update function
	
	float target, actual, out;// target, actual, and output values
	float target_ed, actual_ed, out_ed;// filtered target, actual, and output values
	float error0, error1, error2;// current, previous, and second-previous errors
	float pOut, iOut, dOut, fOut;// proportional, integral, derivative, and feed-forward outputs
	
	float errorInt;// accumulated error
} Bf_PID_T;

typedef struct{
	  float K1;			
	  float K2;
	  float Last_DeltIn;
	  float Now_DeltIn;
	  float Out;
	  float OutMax;
}FeedForward_Typedef;

/*前馈PID结构体*/
typedef struct 
{
    float K1; //增益系数K1 
    float K2; //增益系数K2 
    float Last_DeltIn; //上一次输入值
    float Pre_DeltIn; //当前输入值
    float Out;   //当前输出值
    float OutMax; //输出最大值
}FeedForward_t;

/*   PID tuning ----- Ziegler-Nichols method
		 Td/T = Kd  T/Ti = Ki   
     PID:   Ti >= 4Td    Kp = 0.6Ku   Td = 0.125Tu
     PI:    Kp = 0.45Ku  Ti = 0.83Tu
     P:     Kp = 0.5Ku
*/


typedef struct PID
	{
		float SetPoint;			// setpoint
	
		float ActualValue;  // actual value

        float DeadZone;
		float P;						// proportional gain
		float I;						// integral gain
		float D;						// derivative gain
		
		float LastError;		// previous error
		float PreError;			// current error
		float SumError;			// accumulated error
	
		float IMax;					// integral limit
		
		float POut;					// proportional output
		float IOut;					// integral output
		float DOut;					// derivative output
	    float DOut_last;    // previous derivative output
		float OutMax;       // output limit
	    float Out;          // total output
		float Out_last;     // previous output
		
		float I_U;          // upper integral limit
		float I_L;          // lower integral limit
		
		float RC_DF;        // derivative low-pass filter coefficient
}Pid_Typedef;

float PID_Calc(Pid_Typedef * P);
float PID_CalcStop(Pid_Typedef *P, float integral_limit, uint8_t inhibit_output);

/********* positional PID *********/
typedef struct
{
		float SetPoint;			// setpoint
	
		float ActualValue;  // actual value

        float DeadZone;
		
		float LastError;		// previous error
		float PreError;			// current error
		float SumError;			// accumulated error
	
		float IMax;					// integral limit
		
		float POut;					// proportional output
		float IOut;					// integral output
		float DOut;					// derivative output
	    float DOut_last;    // previous derivative output
		float OutMax;       // output limit
	    float Out;          // total output
		float Out_last;     // previous output
		
		float I_U;          // upper integral limit
		float I_L;          // lower integral limit
		
		float RC_DM;        // derivative measurement filter coefficient
		float RC_DF;        // derivative low-pass filter coefficient
	
	  float Kp0;          // initial PID gain
	  float Ki0;
  	  float Kd0;
	
	  float dKp;          // PID gain increment
	  float dKi;
	  float dKd;
	
      float stair ;	      // dynamic step size   //0.25f
	  float Kp_stair;                      //0.015f
	  float Ki_stair;                      //0.0005f
	  float Kd_stair;                      //0.001f
	  
}FuzzyPID;


float FuzzyPID_Calc(FuzzyPID *pid);
float FeedForward_Calc(FeedForward_t *FF);
void PID_Reset(Pid_Typedef *pid);
void PID_Init(Pid_Typedef *pid, float p, float i, float d, float out_max, float i_max, float dead_zone);

/**************************Bfeng PID****************************/
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef int8_t i8;
typedef int16_t i16;
typedef int32_t i32;
typedef float f32;
typedef double f64;





// void PID_Update(PID_t *p);
void PID_Update_Normal(Bf_PID_T *p);
void PID_Update_OutLimit(Bf_PID_T *p);
void PID_Update_iOutLimit(Bf_PID_T *p);
void PID_Update_iSeparation(Bf_PID_T *p);
void PID_Update_iVarSchedule_linear(Bf_PID_T *p);
void PID_Update_iVarSchedule_nonlinear(Bf_PID_T *p);
void PID_Update_iVarSchedule_SeparationNonlinear(Bf_PID_T *p);
void PID_Update_iVarSchedule_SeparationNonlinear_Feedforward(Bf_PID_T *p);
void PID_Update_GimbalMotorX(Bf_PID_T *p);
void PID_Update_GimbalMotorY(Bf_PID_T *p);
void PID_Update_ShootMotorLoad_Angle(Bf_PID_T *p);



#endif

