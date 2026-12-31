#include "PID.h"

void PID_Init(Pid_Typedef *pid, float p, float i, float d, 
                       float out_max, float i_max, float dead_zone)
{
    if (pid == NULL) return;
    
    // 基础PID参数
    pid->P = p;
    pid->I = i;
    pid->D = d;
    
    // 限幅参数
    pid->OutMax = out_max;
    pid->IMax = i_max;
    
    // 死区控制
    pid->DeadZone = dead_zone;
    
    // 积分分离参数（默认值，可根据需要调整）
    pid->I_L = out_max * 0.02f;     // 积分下限：输出限幅的2%
    pid->I_U = out_max * 0.05f;     // 积分上限：输出限幅的5%
    
    // 不完全微分系数（默认值0.1，范围0~1，越小滤波越强）
    pid->RC_DF = 0.1f;
    
    // 初始化状态变量
    pid->SetPoint = 0.0f;
    pid->ActualValue = 0.0f;
    pid->SumError = 0.0f;
    pid->PreError = 0.0f;
    pid->LastError = 0.0f;
    pid->Out = 0.0f;
    pid->Out_last = 0.0f;
    pid->POut = 0.0f;
    pid->IOut = 0.0f;
    pid->DOut = 0.0f;
    pid->DOut_last = 0.0f;
}

void PID_Reset(Pid_Typedef *pid)
{
    if (pid == NULL) return;
    
    pid->SetPoint = 0.0f;
    pid->ActualValue = 0.0f;
    pid->SumError = 0.0f;
    pid->PreError = 0.0f;
    pid->LastError = 0.0f;
    pid->Out = 0.0f;
    pid->Out_last = 0.0f;
    pid->POut = 0.0f;
    pid->IOut = 0.0f;
    pid->DOut = 0.0f;
    pid->DOut_last = 0.0f;
	
}


/**********************************************************************************************************
*函 数 名: PID_Calc
*功能说明: PID+各种优化
*形    参: PID_Struct *P  PID参数结构体
  *        ActualValue    PID计算反馈量
*返 回 值: PID反馈计算输出值
**********************************************************************************************************/
static float PID_CalcLimited(Pid_Typedef *P, float integral_limit, uint8_t stop, uint8_t inhibit_output)
{
    if (stop)
        P->SumError = LIMIT_MAX_MIN(P->SumError, integral_limit, -integral_limit);
		P->LastError = P->PreError;
		P->PreError = P->SetPoint - P->ActualValue;
	  if((ABS(P->PreError)< P->DeadZone ))   //死区控制
		{
			P->PreError = 0.0f;			
		}
		
		      //微分先行
		float DM = P->D*(P->Out - P->Out_last);   //微分先行
	
         //变速积分   (积分分离)
        if(ABS(P->PreError) < P->I_L )			
		{
	       
		P->SumError += (P->PreError+P->LastError)/2;    
		P->SumError = LIMIT_MAX_MIN(P->SumError,integral_limit,- integral_limit);
		}
		 else if( ABS(P->PreError) < P->I_U )
		{
	       //梯形积分
		P->SumError += (P->PreError+P->LastError)/2*(ABS(P->PreError) - P->I_L)/(P->I_U - P->I_L);    
		P->SumError = LIMIT_MAX_MIN(P->SumError,integral_limit,- integral_limit);		
		}
        else
        P->SumError = 0;
			
		P->POut = P->P * P->PreError;
		
		P->IOut = P->I * P->SumError;
		    
		    //不完全微分
		P->DOut_last = P->DOut; 
		P->DOut = DM * P->RC_DF + P->DOut_last * ( 1 - P->RC_DF );    
		
		P->Out_last  = P->Out;
		P->Out = LIMIT_MAX_MIN(P->POut+P->IOut+P->DOut,P->OutMax,-P->OutMax);
		
        if (inhibit_output)
        {
            P->PreError = P->LastError = 0.0f;
            P->DOut = P->DOut_last = 0.0f;
            P->Out = P->Out_last = 0.0f;
        }
        else if (stop && P->ActualValue * P->Out > 0.0f)
        {
            if (P->I != 0.0f)
            {
                float sum = -(P->POut + P->DOut) / P->I;
                P->SumError = LIMIT_MAX_MIN(sum, integral_limit, -integral_limit);
            }
            P->IOut = P->I * P->SumError;
            P->Out = 0.0f;
        }
        return P->Out; 
}

float PID_Calc(Pid_Typedef *P)
{
    return PID_CalcLimited(P, P->IMax, 0, 0);
}

float PID_CalcStop(Pid_Typedef *P, float integral_limit, uint8_t inhibit_output)
{
    return PID_CalcLimited(P, integral_limit, 1, inhibit_output);
}

/**********************************************************************************************************
*函 数 名: Pid_Cascade_Cal
*功能说明: 双环串级pid
*形    参: outside              inside  外环和内环pid结构体
  *        feedback_outside     feedback_inside 外环和内环反馈值
           pn_1                 pn_2            外环和内环输出正负调整
*返 回 值: PID反馈计算输出值
**********************************************************************************************************/
short Pid_Cascade_Cal(Pid_Typedef *outside, Pid_Typedef *inside, 
                      float feedback_outside , float feedback_inside,
                      char pn_1, char pn_2)
{
    int inttoshort;
    short result;
    outside->ActualValue = feedback_outside;
    inside->SetPoint = pn_1*PID_Calc(outside);
    inside->ActualValue = feedback_inside;
    inttoshort = pn_2*PID_Calc(inside);
    result = (short)inttoshort;
    return result;
}


/******************************
 * 函数名:FeedForward_Calc
 * 功能说明:前馈PID
 * 形参:FeedForward_TypeDef结构体
 * 返回值:前馈PID反馈计算的输出值
 * ************************** */
float FeedForward_Calc(FeedForward_t *FF)
{
    FF->Out=FF->Pre_DeltIn*FF->K1+(FF->Pre_DeltIn-FF->Last_DeltIn)*FF->K2;
    FF->Last_DeltIn=FF->Pre_DeltIn;
    return LIMIT_MAX_MIN(FF->Out,FF->OutMax,-FF->OutMax);
}


/*********模糊pid部分*/

 
#define NL   -3
#define NM	 -2
#define NS	 -1
#define ZE	 0
#define PS	 1
#define PM	 2
#define PL	 3
 
static const float fuzzyRuleKp[7][7]={
	PL,	PL,	PM,	PM,	PS,	ZE,	ZE,
	PL,	PL,	PM,	PS,	PS,	ZE,	NS,
	PM,	PM,	PM,	PS,	ZE,	NS,	NS,
	PM,	PM,	PS,	ZE,	NS,	NM,	NM,
	PS,	PS,	ZE,	NS,	NS,	NM,	NM,
	PS,	ZE,	NS,	NM,	NM,	NM,	NL,
	ZE,	ZE,	NM,	NM,	NM,	NL,	NL
};
 
static const float fuzzyRuleKi[7][7]={
	NL,	NL,	NM,	NM,	NS,	ZE,	ZE,
	NL,	NL,	NM,	NS,	NS,	ZE,	ZE,
	NL,	NM,	NS,	NS,	ZE,	PS,	PS,
	NM,	NM,	NS,	ZE,	PS,	PM,	PM,
	NS,	NS,	ZE,	PS,	PS,	PM,	PL,
	ZE,	ZE,	PS,	PS,	PM,	PL,	PL,
	ZE,	ZE,	PS,	PM,	PM,	PL,	PL
};
 
static const float fuzzyRuleKd[7][7]={
	PS,	NS,	NL,	NL,	NL,	NM,	PS,
	PS,	NS,	NL,	NM,	NM,	NS,	ZE,
	ZE,	NS,	NM,	NM,	NS,	NS,	ZE,
	ZE,	NS,	NS,	NS,	NS,	NS,	ZE,
	ZE,	ZE,	ZE,	ZE,	ZE,	ZE,	ZE,
	PL,	NS,	PS,	PS,	PS,	PS,	PL,
	PL,	PM,	PM,	PM,	PS,	PS,	PL
};
 

 //关键算法
void fuzzy( FuzzyPID*  fuzzy_PID)
{
     float e = fuzzy_PID ->PreError/ fuzzy_PID->stair;
	   float ec = (fuzzy_PID ->Out - fuzzy_PID ->Out_last) / fuzzy_PID->stair;
     short etemp,ectemp;
     float eLefttemp,ecLefttemp;    //隶属度
     float eRighttemp ,ecRighttemp; 
 
     short eLeftIndex,ecLeftIndex;  //标签
     short eRightIndex,ecRightIndex;

	  //模糊化
     if(e>=PL)
			 etemp=PL;//超出范围
		 else if(e>=PM)
			 etemp=PM;
		 else if(e>=PS)
			 etemp=PS;
		 else if(e>=ZE)
			 etemp=ZE;
		 else if(e>=NS)
			 etemp=NS;
		 else if(e>=NM)
			 etemp=NM;
		 else if(e>=NL)
			 etemp=NL;
		 else 
			 etemp=2*NL;
 
		 if( etemp == PL)
		{
		 //计算E隶属度
				eRighttemp= 0 ;    //右溢出
				eLefttemp= 1 ;
			
     //计算标签
	   eLeftIndex = 6 ;      
	   eRightIndex= 6 ;
			
		}else if( etemp == 2*NL )
    {

			//计算E隶属度
				eRighttemp = 1;    //左溢出
				eLefttemp = 0;
	
     //计算标签
	   eLeftIndex = 0 ;       
	   eRightIndex = 0 ;
			
		}	else 
    {

			//计算E隶属度
				eRighttemp=(e-etemp);  //线性函数作为隶属函数
				eLefttemp=(1- eRighttemp);
			
     //计算标签
	   eLeftIndex =(short) (etemp-NL);       //例如 etemp=2.5，NL=-3，那么得到的序列号为5  【0 1 2 3 4 5 6】
	   eRightIndex=(short) (eLeftIndex+1);
			
		}		
	   
		
		 if(ec>=PL)
			 ectemp=PL;
		 else if(ec>=PM)
			 ectemp=PM;
		 else if(ec>=PS)
			 ectemp=PS;
		 else if(ec>=ZE)
			 ectemp=ZE;
		 else if(ec>=NS)
			 ectemp=NS;
		 else if(ec>=NM)
			 ectemp=NM;
		 else if(ec>=NL)
			 ectemp=NL;
		 else 
			 ectemp=2*NL;
		 
	  
   if( ectemp == PL )
	 {
    //计算EC隶属度		 
		 ecRighttemp= 0 ;      //右溢出
		 ecLefttemp= 1 ;
			
		 ecLeftIndex = 6 ;  
	   ecRightIndex = 6 ;	 
	 
	 } else if( ectemp == 2*NL)
	 {
    //计算EC隶属度		 
		 ecRighttemp= 1 ;
		 ecLefttemp= 0 ;
			
		 ecLeftIndex = 0 ;  
	   ecRightIndex = 0 ;	 	 
	 }else
	 {
    //计算EC隶属度		 
		 ecRighttemp=(ec-ectemp);
		 ecLefttemp=(1- ecRighttemp);
			
		 ecLeftIndex =(short) (ectemp-NL);  
	   ecRightIndex= (short)(eLeftIndex+1);
	 }	

 
/*************************************反模糊*************************************/
 
 
 
 
	fuzzy_PID->dKp = fuzzy_PID->Kp_stair * (eLefttemp * ecLefttemp * fuzzyRuleKp[eLeftIndex][ecLeftIndex]                   
   + eLefttemp * ecRighttemp * fuzzyRuleKp[eLeftIndex][ecRightIndex]
   + eRighttemp * ecLefttemp * fuzzyRuleKp[eRightIndex][ecLeftIndex]
   + eRighttemp * ecRighttemp * fuzzyRuleKp[eRightIndex][ecRightIndex]);
 
	fuzzy_PID->dKi = fuzzy_PID->Ki_stair * (eLefttemp * ecLefttemp * fuzzyRuleKi[eLeftIndex][ecLeftIndex]
   + eLefttemp * ecRighttemp * fuzzyRuleKi[eLeftIndex][ecRightIndex]
   + eRighttemp * ecLefttemp * fuzzyRuleKi[eRightIndex][ecLeftIndex]
   + eRighttemp * ecRighttemp * fuzzyRuleKi[eRightIndex][ecRightIndex]);

 
	fuzzy_PID->dKd = fuzzy_PID->Kd_stair * (eLefttemp * ecLefttemp * fuzzyRuleKd[eLeftIndex][ecLeftIndex]
   + eLefttemp * ecRighttemp * fuzzyRuleKd[eLeftIndex][ecRightIndex]
   + eRighttemp * ecLefttemp * fuzzyRuleKd[eRightIndex][ecLeftIndex]
   + eRighttemp * ecRighttemp * fuzzyRuleKd[eRightIndex][ecRightIndex]);
 
}


float FuzzyPID_Calc(FuzzyPID *P)
{
	
	  P->LastError = P->PreError;
	  
	  if((ABS(P->PreError)< P->DeadZone ))   //死区控制
		{
			P->PreError = 0.0f;			
		}
		else
		{
			P->PreError = P->SetPoint - P->ActualValue;
		}
		
		fuzzy(P);      //模糊调整  kp,ki,kd   形参1当前误差，形参2前后误差的差值
	
    float Kp = P->Kp0 + P->dKp , Ki = P->Ki0 + P->dKi , Kd = P->Kd0 + P->dKd ;   //PID均模糊
//	float Kp = P->Kp0 + P->dKp , Ki = P->Ki0  , Kd = P->Kd0 + P->dKd ;           //仅PD均模糊
//	float Kp = P->Kp0 + P->dKp , Ki = P->Ki0  , Kd = P->Kd0 ;                    //仅P均模糊

		
		
		      //微分先行
		float DM = Kd*(P->Out - P->Out_last);   //微分先行	
         //变速积分
    if(ABS(P->PreError) < P->I_L )			
		{
	       //梯形积分
		P->SumError += (P->PreError+P->LastError)/2;    
		P->SumError = LIMIT_MAX_MIN(P->SumError,P->IMax,- P->IMax);
		}
		 else if( ABS(P->PreError) < P->I_U )
		{
	       //梯形积分
		P->SumError += (P->PreError+P->LastError)/2*(ABS(P->PreError) - P->I_L)/(P->I_U - P->I_L);    
		P->SumError = LIMIT_MAX_MIN(P->SumError,P->IMax,- P->IMax);		
		}
			
		P->POut = Kp * P->PreError;
		
		P->IOut = Ki * P->SumError;
		    
		    //不完全微分
		P->DOut_last = P->DOut; 
		P->DOut = DM * P->RC_DF + P->DOut_last * ( 1 - P->RC_DF );    
		
		P->Out_last  = P->Out;
		P->Out = LIMIT_MAX_MIN(P->POut+P->IOut+P->DOut,P->OutMax,-P->OutMax);
		
    return P->Out;                             

}



/**********************************************Bfeng pid**********************************************************************/
/**********************************************Bfeng pid**********************************************************************/
/**********************************************Bfeng pid**********************************************************************/
/**********************************************Bfeng pid**********************************************************************/
/**********************************************Bfeng pid**********************************************************************/
/**********************************************Bfeng pid**********************************************************************/
/**********************************************Bfeng pid**********************************************************************/


/**
 * @brief PID计算函数-无其他功能
 *           .kp, .ki, .pd
 *           .pid_update //PID计算更新方式函数指针
 * 
 * @param p 
 */
void PID_Update_Normal(Bf_PID_T *p){
	p->error1 = p->error0;
	p->error0 = p->target - p->actual;
	
	if (p->ki != 0) p->errorInt += p->error0;
	else p->errorInt = 0;
	
	p->out = p->kp * p->error0
		   + p->ki * p->errorInt
		   + p->kd * (p->error0 - p->error1);
}



/**
 * @brief PID计算函数-输出限幅
 *           .kp, .ki, .kd
 *           .outMin, .outMax //输出限幅
 *           .pid_update //PID计算更新方式函数指针
 * 
 * @param p 
 */
void PID_Update_OutLimit(Bf_PID_T *p){
	p->error1 = p->error0;
	p->error0 = p->target - p->actual;
	
	if (p->ki != 0) p->errorInt += p->error0;
	else p->errorInt = 0;
	
	p->out = p->kp * p->error0
		   + p->ki * p->errorInt
		   + p->kd * (p->error0 - p->error1);
	
	if(p->out > p->outMax) p->out = p->outMax;// 输出限幅
	else if(p->out < p->outMin) p->out = p->outMin;// 输出限幅
}



/**
 * @brief PID计算函数-积分限幅
 *           .kp, .ki, .kd
 *           .outMin, .outMax //输出限幅
 *           .iOutMin, .iOutMax //积分限幅
 *           .pid_update //PID计算更新方式函数指针
 * 
 * @param p 
 */
void PID_Update_iOutLimit(Bf_PID_T *p){
	p->error1 = p->error0;
	p->error0 = p->target - p->actual;
	
	p->iOut += p->ki *  p->error0;
	
	if(p->iOut > p->iOutMax) p->iOut = p->iOutMax;// 积分限幅
	else if(p->iOut < p->iOutMin) p->iOut = p->iOutMin;// 积分限幅
	
	
	p->out = p->kp * p->error0
		   + p->iOut
		   + p->kd * (p->error0 - p->error1);
	
	if(p->out > p->outMax) p->out = p->outMax;// 输出限幅
	else if(p->out < p->outMin) p->out = p->outMin;// 输出限幅
}



/**
 * @brief PID计算函数-积分分离
 *           .kp, .ki, .kd
 *           .outMin, .outMax //输出限幅
 *           .iOutMin, .iOutMax //积分限幅
 *           .iSeparation0 //积分分离-阈值
 *           .pid_update //PID计算更新方式函数指针
 * 
 * @param p 
 */
void PID_Update_iSeparation(Bf_PID_T *p){
	p->error1 = p->error0;
	p->error0 = p->target - p->actual;
	
	if(fabsf(p->error0) < p->iSeparation0){// 积分分离
		p->iOut += p->ki *  p->error0;

		if(p->iOut > p->iOutMax) p->iOut = p->iOutMax;// 积分限幅
		else if(p->iOut < p->iOutMin) p->iOut = p->iOutMin;// 积分限幅
	}else{
		p->iOut = 0;
	}
	
	p->out = p->kp * p->error0
		   + p->iOut
		   + p->kd * (p->error0 - p->error1);
	
	if(p->out > p->outMax) p->out = p->outMax;// 输出限幅
	else if(p->out < p->outMin) p->out = p->outMin;// 输出限幅
}



/**
 * @brief PID计算函数-变速积分-线性
 *           .kp, .ki, .kd
 *           .outMin, .outMax //输出限幅
 *           .iOutMin, .iOutMax //积分限幅
 *           .iSeparation0 //积分分离-阈值0
 *           .iSeparation1 //积分分离-阈值1，阈值0 < 阈值1
 *           .pid_update //PID计算更新方式函数指针
 * 
 * @param p 
 */
void PID_Update_iVarSchedule_linear(Bf_PID_T *p){
	p->error1 = p->error0;
	p->error0 = p->target - p->actual;
	
	// 变速积分-线性
	if(fabsf(p->error0) < p->iSeparation0){// 0~iSeparation0
		p->iOut += p->ki *  p->error0;
	}else if(fabsf(p->error0) < p->iSeparation1){// iSeparation0~iSeparation1
		p->iOut += p->ki * p->error0 * (p->iSeparation1 - fabsf(p->error0)) / (p->iSeparation1 - p->iSeparation0);
	}else{// iSeparation0~N
		p->iOut = 0;
	}
	
	if(p->iOut > p->iOutMax) p->iOut = p->iOutMax;// 积分限幅
	else if(p->iOut < p->iOutMin) p->iOut = p->iOutMin;// 积分限幅
	
	p->out = p->kp * p->error0
		   + p->iOut
		   + p->kd * (p->error0 - p->error1);
	
	if(p->out > p->outMax) p->out = p->outMax;// 输出限幅
	else if(p->out < p->outMin) p->out = p->outMin;// 输出限幅
}



/**
 * @brief PID计算函数-变速积分-非线性（1 / (k + 1)）
 *           .kp, .ki, .kd
 *           .outMin, .outMax //输出限幅
 *           .iOutMin, .iOutMax //积分限幅
 *           .iVarScheduleK //变速积分-非线性系数
 *           .pid_update //PID计算更新方式函数指针
 * 
 * @param p 
 */
void PID_Update_iVarSchedule_nonlinear(Bf_PID_T *p){
	p->error1 = p->error0;
	p->error0 = p->target - p->actual;
	
	// 变速积分-非线性
	p->iOut += p->ki *  p->error0 / (fabsf(p->error0) * p->iVarScheduleK + 1.0f);

	if(p->iOut > p->iOutMax) p->iOut = p->iOutMax;// 积分限幅
	else if(p->iOut < p->iOutMin) p->iOut = p->iOutMin;// 积分限幅
	
	p->out = p->kp * p->error0
		   + p->iOut
		   + p->kd * (p->error0 - p->error1);
	
	if(p->out > p->outMax) p->out = p->outMax;// 输出限幅
	else if(p->out < p->outMin) p->out = p->outMin;// 输出限幅
}




/**
 * @brief PID计算函数-变速积分-非线性分离
 *           .kp, .ki, .kd
 *           .outMin, .outMax //输出限幅
 *           .iOutMin, .iOutMax //积分限幅
 *           .iSeparation0 //变速积分-分离阈值0
 *           .iVarScheduleK //变速积分-非线性部分系数
 *           .pid_update //PID计算更新方式函数指针
 * 
 * @param p 
 */
void PID_Update_iVarSchedule_SeparationNonlinear(Bf_PID_T *p){
	p->error1 = p->error0;
	p->error0 = p->target - p->actual;
	
	// 变速积分-非线性
	if(fabsf(p->error0) < p->iSeparation0){// 0~iSeparation0
		p->iOut += p->ki *  p->error0;
	}else{// iSeparation0~N
		p->iOut += p->ki *  p->error0 / (fabsf(p->error0) * p->iVarScheduleK + 1.0f);
	}
	
	if(p->iOut > p->iOutMax) p->iOut = p->iOutMax;// 积分限幅
	else if(p->iOut < p->iOutMin) p->iOut = p->iOutMin;// 积分限幅
	
	p->out = p->kp * p->error0
		   + p->iOut
		   + p->kd * (p->error0 - p->error1);
	
	if(p->out > p->outMax) p->out = p->outMax;// 输出限幅
	else if(p->out < p->outMin) p->out = p->outMin;// 输出限幅
}



/**
 * @brief PID计算函数-变速积分-非线性分离+前馈
 *           .kp, .ki, .kd, .kf
 *           .outMin, .outMax //输出限幅
 *           .iOutMin, .iOutMax //积分限幅
 *           .iSeparation0 //变速积分-分离阈值0
 *           .iVarScheduleK //变速积分-非线性部分系数
 *           .pid_update //PID计算更新方式函数指针
 * 
 * @param p 
 */
void PID_Update_iVarSchedule_SeparationNonlinear_Feedforward(Bf_PID_T *p){
	p->error1 = p->error0;
	p->error0 = p->target - p->actual;
	
	if(fabsf(p->target - p->target_ed) < 7500) p->fOut = (p->target - p->target_ed) * p->kf;
	p->target_ed = p->target;
	
	// 变速积分-非线性
	if(fabsf(p->error0) < p->iSeparation0){// 0~iSeparation0
		p->iOut += p->ki *  p->error0;
	}else{// iSeparation0~N
		p->iOut += p->ki *  p->error0 / (fabsf(p->error0) * p->iVarScheduleK + 1.0f - p->iSeparation0 * p->iVarScheduleK);
	}
	
	if(p->iOut > p->iOutMax) p->iOut = p->iOutMax;// 积分限幅
	else if(p->iOut < p->iOutMin) p->iOut = p->iOutMin;// 积分限幅
	
	p->out = p->kp * p->error0
		   + p->iOut
		   + p->kd * (p->error0 - p->error1)
	       + p->fOut;
	
	if(p->out > p->outMax) p->out = p->outMax;// 输出限幅
	else if(p->out < p->outMin) p->out = p->outMin;// 输出限幅
}









/***************************************************************************************************** 
/  自定义PID计算函数
/ **************************************************************************************************** */



/**
 * @brief PID计算函数-云台X轴-变速积分-非线性（1 / (k + 1)）+不完全微分+微分先行+前馈
 *           .kp, .ki, .kd, .kf
 *           .outMin, .outMax //输出限幅
 *           .iOutMin, .iOutMax //积分限幅
 *           .iSeparation0, .iSeparation1 //变速积分-非线性系数
 *           .dAlpha, .fAlpha //低通滤波器系数
 *           .pid_update //PID计算更新方式函数指针
 * 
 * @param p 
 */
void PID_Update_GimbalMotorX(Bf_PID_T *p){
	p->error1 = p->error0;
	p->error0 = p->target - p->actual;
	
	// 比例项
	p->pOut = p->kp * p->error0;
	

	if((p->error0 > 0 && p->error1 < 0) || (p->error0 < 0 && p->error1 > 0)) p->iOut = 0;// 过零点积分清零

	// 变速积分-非线性
	if(fabsf(p->error0) < p->iSeparation0){// 0~iSeparation0
		p->iOut += p->ki *  p->error0;
	}else if(fabsf(p->error0) < p->iSeparation1){// iSeparation0~iSeparation1
		p->iOut += p->ki * p->error0 * (p->iSeparation1 - fabsf(p->error0)) / (p->iSeparation1 - p->iSeparation0);
	}else{// iSeparation0~N
		p->iOut = 0;
	}

	// 积分限幅
	if(p->iOut > p->iOutMax) p->iOut = p->iOutMax;// 积分限幅
	else if(p->iOut < p->iOutMin) p->iOut = p->iOutMin;// 积分限幅

	// 不完全微分、微分先行
	p->dOut = (1.0f - p->dAlpha) * p->kd * (p->actual_ed - p->actual) + p->dAlpha * p->dOut;
	p->actual_ed = p->actual;
	
	// 前馈一阶低通滤波滤波
	if(fabsf(p->target - p->target_ed) < 7500) p->fOut = (1.0f - p->fAlpha) * p->kf * (p->target - p->target_ed) + p->fAlpha * p->fOut;
	p->target_ed = p->target;
	
	p->out = p->pOut
		   + p->iOut
		   + p->dOut
	       + p->fOut;
	// 输出限幅
	if(p->out > p->outMax) p->out = p->outMax;// 输出限幅
	else if(p->out < p->outMin) p->out = p->outMin;// 输出限幅
}




/**
 * @brief PID计算函数-云台Y轴-变速积分-非线性（1 / (k + 1)）+不完全微分+微分先行+前馈+输出偏移
 *           .kp, .ki, .kd, .kf
 *           .outMin, .outMax //输出限幅
 *           .iOutMin, .iOutMax //积分限幅
 *           .iSeparation0, .iSeparation1 //变速积分-线性系数
 *           .dAlpha, .fAlpha //低通滤波器系数
 *           .pid_update //PID计算更新方式函数指针
 * 
 * @param p 
 */
void PID_Update_GimbalMotorY(Bf_PID_T *p){
	p->error1 = p->error0;
	p->error0 = p->target - p->actual;
	
	// 比例项
	p->pOut = p->kp * p->error0;
	
	if((p->error0 > 0 && p->error1 < 0) || (p->error0 < 0 && p->error1 > 0)) p->iOut = 0;// 过零点积分清零
	
	// 变速积分-线性
	if(fabsf(p->error0) < p->iSeparation0){// 0~iSeparation0
		p->iOut += p->ki *  p->error0;
	}else if(fabsf(p->error0) < p->iSeparation1){// iSeparation0~iSeparation1
		p->iOut += p->ki * p->error0 * (p->iSeparation1 - fabsf(p->error0)) / (p->iSeparation1 - p->iSeparation0);
	}else{// iSeparation1~N
		p->iOut = 0;
	}

	// 积分限幅
	if(p->iOut > p->iOutMax) p->iOut = p->iOutMax;// 积分限幅
	else if(p->iOut < p->iOutMin) p->iOut = p->iOutMin;// 积分限幅

	// 不完全微分、微分先行
	p->dOut = (1.0f - p->dAlpha) * p->kd * (p->actual_ed - p->actual) + p->dAlpha * p->dOut;
	p->actual_ed = p->actual;
	
	// 前馈一阶低通滤波滤波
	if(fabsf(p->target - p->target_ed) < 7500) p->fOut = (1.0f - p->fAlpha) * p->kf * (p->target - p->target_ed) + p->fAlpha * p->fOut;
	p->target_ed = p->target;
	
	p->out = p->pOut
		   + p->iOut
		   + p->dOut
	       + p->fOut;
	
	// 输出限幅
	if(p->out > p->outMax) p->out = p->outMax;// 输出限幅
	else if(p->out < p->outMin) p->out = p->outMin;// 输出限幅
}



/**
 * @brief PID计算函数-云台X轴-变速积分-非线性（1 / (k + 1)）+不完全微分+前馈
 *           .kp, .ki, .kd, .kf
 *           .outMin, .outMax //输出限幅
 *           .iOutMin, .iOutMax //积分限幅
 *           .iVarScheduleK //变速积分-非线性系数
 *           .dAlpha, .fAlpha //低通滤波器系数
 *           .pid_update //PID计算更新方式函数指针
 * 
 * @param p 
 */
void PID_Update_ShootMotorLoad_Angle(Bf_PID_T *p){
	p->error1 = p->error0;
	p->error0 = p->target - p->actual;
	
	// 比例项
	p->pOut = p->kp * p->error0;
	
	// 变速积分-非线性
	if(fabsf(p->error0) < p->iSeparation0){// 0~iSeparation0
		p->iOut += p->ki *  p->error0;
	}else{// iSeparation0~N
		p->iOut += p->ki *  p->error0 / (fabsf(p->error0) * p->iVarScheduleK + 1.0f - p->iSeparation0 * p->iVarScheduleK);
	}
//	p->iOut += p->ki *  p->error0 / (fabsf(p->error0) * p->iVarScheduleK + 1.0f);
	// 积分限幅
	if(p->iOut > p->iOutMax) p->iOut = p->iOutMax;// 积分限幅
	else if(p->iOut < p->iOutMin) p->iOut = p->iOutMin;// 积分限幅

	// 不完全微分
	p->dOut = (1.0f - p->dAlpha) * p->kd * (p->error0 - p->error1) + p->dAlpha * p->dOut;
	p->actual_ed = p->actual;
	
	// 前馈一阶低通滤波滤波
	if(fabsf(p->target - p->target_ed) < 120000) p->fOut = (1.0f - p->fAlpha) * p->kf * (p->target - p->target_ed) + p->fAlpha * p->fOut;
	p->target_ed = p->target;
	
	p->out = p->pOut
		   + p->iOut
		   + p->dOut
	       + p->fOut;
	// 输出限幅
	if(p->out > p->outMax) p->out = p->outMax;// 输出限幅
	else if(p->out < p->outMin) p->out = p->outMin;// 输出限幅
}






