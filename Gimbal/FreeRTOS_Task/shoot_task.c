/*******************************************************************************
                      版权所有 (C), 2025-NCUROBOT
 *******************************************************************************
  文 件 名   : shoot_task.c
  版 本 号   : V1.0
  作    者   : 胡俊杰
  生成日期   : 2025.9.20
  最近修改   : 
  功能描述   : 摩擦轮、拨盘，热量限制，堵转，单发，弹速
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "shoot_task.h"
#include "mode_task.h"
#include "chassis_comm.h"
#include "auto_aim.h"
#include "pid.h"
#include "M3508.h"
#include "mode_task.h"
#include "detection_task.h"
#include "DM4310.h"
/* 内部宏定义 ----------------------------------------------------------------*/
#define Limit_Range(x,min,max) ((x) < (max)? ((x) > (min)? (x):(min)):(max))
/* 内部自定义数据类型的变量 --------------------------------------------------*/
pid_t Friction_Motor_L_Speed_PID,Friction_Motor_R_Speed_PID,Friction_Motor_M_Speed_PID;//摩擦轮PID
pid_t Dial_Motor_Pos_PID;//拨盘PID
Shoot_Heat_Data_t Shoot_Heat_Data;//射击热量相关数据
/* 内部变量 ------------------------------------------------------------------*/
float Shoot_Freq;  //射频,单位Hz
float Bullet_Speed;//弹速,单位m/s

float Bullet_Speed_Error;//弹速误差，单位m/s
//当前与上次发射模式
static uint8_t Shoot_Mode,Shoot_Mode_Last;//修改和获取模式时要使用函数而不是直接修改或者读变量
//摩擦轮的目标转速
float Friction_Target_Speed;//摩擦轮目标转速，单位rpm
float Friction_Target_Speed_ClosedLoop;//摩擦轮闭环目标转速，单位rpm
float Friction_Target_Speed_User;//键鼠控制的摩擦轮目标转速，单位rpm
//拨盘目标转速、位置
float Dial_Target_Speed;//拨盘速度，用于连发控制,单位rad/s
double Dial_Target_Pos;//拨盘位置，用于单发控制,单位rad
//电机输出电流
float Dial_Motor_Current;//拨盘电机输出电流

float Friction_Motor_L_Current;//摩擦轮左电机输出电流
float Friction_Motor_R_Current;//摩擦轮右电机输出电流
float Friction_Motor_M_Current;//摩擦轮中电机输出电流
//虚拟热量
float Virtual_Heat;
//拨盘初始位置
float Dial_Magazine_Init_Pos;
float Dial_Motor_Get_Pos_Deal;
//标志位
uint8_t Friction_Flag;   //摩擦轮是否要开启标志位
uint8_t Dial_Flag;       //拨盘是否要开启标志位
uint8_t Dial_Heat_Flag;  //热量控制是否允许拨盘动的标志位
uint8_t Fire_Remote_Flag;//遥控开火标志位（未开启自瞄时，Dial_Flag=Fire_Remote_Flag,开启自瞄时，Dial_Flag=Fire_Remote_Flag && minipc_rx.fire_status）
uint8_t Dial_Choose_Flag;//拨盘位置选择越界标志位
uint32_t Single_Fire_Cnt;//单发间隔时间计数
uint32_t Reverse_Cnt;    //反转时间计数

/* 内部函数原型声明 ----------------------------------------------------------*/
void Shoot_Freq_Control(void);//射频控制
void Bullet_Speed_Control(void);//弹速控制
void Shoot_Motor_PID_Init(void);//pid初始化
void Shoot_Continuous_Fire_Control(void);
void Shoot_Single_Fire_Control(void);
void Shoot_Stop_Fire_Control(void);
void Shoot_Reverse_Control(void);
void Shoot_Heat_Control_Init(void);
void Shoot_Heat_Control(void);
uint8_t Shoot_Mode_Get(void);
void Shoot_Dial_Stall_Flag_Deal(void);
void Virtual_Heat_Caculate(void);

void Shoot_Motor_Enable(void);

void Shoot_Data_Init(void);



static float angleNormalize(float ang);

void Dial_Magazine_Pos_Get(uint16_t n, float x, float* outArr);//找弹丸槽位置
void Dial_Magazine_Init_Pos_Choose(uint16_t n,float x,float* arr);
void Dial_Magazine_Init_Pos_Comfirm(void);


float Dial_Magazine_Pos[DIAL_CAPACITY];//拨盘弹槽位置

void Dial_Magazine_Init_Pos_Get(void);


/* 函数主体部分 --------------------------------------------------------------*/
/**
  * @brief		发射任务函数
  * @param[out]	none
  * @param[in]	none
  * @retval		none
  * @attention          
*/
void Shoot_Task(void *argument)
{
  /* USER CODE BEGIN Shoot_Task */
	Shoot_Motor_PID_Init();
	Shoot_Heat_Control_Init();
	Shoot_Data_Init();
	Shoot_Motor_Enable();
    TickType_t previousWakeTime = xTaskGetTickCount();
  /* Infinite loop */
  for(;;)
  {
	  //确保电机时刻是使能的
	  Shoot_Motor_Enable();
	  Shoot_Heat_Control();//热量控制
	  Virtual_Heat_Caculate();//虚拟热量计算
	  Shoot_Dial_Stall_Flag_Deal();//堵转标志位处理
	  Dial_Magazine_Init_Pos_Get();//拨盘初始位置设置
	  //射击模式判断与控制
	  switch(Shoot_Mode_Get())
	  {
		  //停止开火，摩擦轮，拨盘位控停转
		  case STOP_FIRE_MODE:
		       Shoot_Stop_Fire_Control();
		  break;
		  //单发，摩擦轮速控，拨盘位控
		  case SINGLE_FIRE_MODE:
			   Shoot_Single_Fire_Control();
		  break;
		  //连发，摩擦轮速控，拨盘位控
		  case CONTINUOUS_FIRE_MODE:
			   Shoot_Continuous_Fire_Control();		  
		  break;
		  //堵转后，摩擦轮速控，拨盘位控反转
		  case REVERSE_MODE:
			   Shoot_Reverse_Control();
		  break;
	      default:
			   Shoot_Stop_Fire_Control();
		  break;
	  }
//	  Dial_Magazine_Init_Pos_Comfirm();//拨盘确定已经计算获取到初始位置
	  //电机通信
	  Gimbal_Friction_Current_Control(Friction_Motor_L_Current,Friction_Motor_R_Current,Friction_Motor_M_Current);//三个摩擦轮电机
	  Gimbal_Dial_Current_Control(Dial_Motor_Current);//拨盘电机 
	  
     vTaskDelayUntil(&previousWakeTime,SHOOT_TASK_PERIOD);                              
  }
  /* USER CODE END Shoot_Task */
}


void Shoot_Motor_Enable(void)
{
	static uint16_t cnt3;
	if(Dial_Motor.Error!=1)
	{
		if(cnt3 < 500/SHOOT_TASK_PERIOD)
		{
			cnt3++;
		}
		else
	    {
		   cnt3=0;
		   DM4310P_Enable(&hcan2,DIAL_MOTOR_CAN_ID);
	    }
	}
	else
	{
		Dial_Motor.Error = 0;
	}
}



/**
  * @brief		数据初始化
  * @param[in]	none
  * @retval		none
  * @attention  给一些数据赋予初始值             
*/
void Shoot_Data_Init(void)
{
    Friction_Target_Speed_User = Friction_Target_Speed_ClosedLoop = FRICTION_SPEED_DEFAULT;
	Dial_Heat_Flag=ON;
}


void Dial_Magazine_Init_Pos_Get(void)
{
	//保证只在电机上电后记录一次
	static uint8_t last_ID=0;
	if(last_ID==0 && Dial_Motor.ID!=0)
	{
		Dial_Magazine_Pos_Get(DIAL_CAPACITY,DIAL_MAGAZINE_POS,Dial_Magazine_Pos);//获取每个弹槽的位置
	    Dial_Magazine_Init_Pos_Choose(DIAL_CAPACITY,Dial_Motor_Get_Pos,Dial_Magazine_Pos);//选择小于当前角度，并且离得最近的弹槽位置作为初始位置
	}
    if(Dial_Motor.ID==0)
	{
		Dial_Motor_Current=0;	
	}
	last_ID = Dial_Motor.ID;
}

//确定已经计算拨盘初始位置后再允许拨盘转动
void Dial_Magazine_Init_Pos_Comfirm(void)
{
	Dial_Motor_Get_Pos_Deal = Dial_Motor_Get_Pos;
	if(Dial_Choose_Flag == 0 && Dial_Motor_Get_Pos != 0) // 上电了不可能刚好为0
	{
		if(Dial_Motor_Get_Pos_Deal > -3.14159265358979323846f && Dial_Motor_Get_Pos_Deal < 0)
		{
			Dial_Motor_Get_Pos_Deal += 2.0f * (float)3.14159265358979323846;
		}
		// 有时候过零处理不生效，但Dial_Motor_Get_Pos_Deal以及后续拨弹计算用的都是total的值
		// 因为还没找出原因，所以先直接去处理total
		if(Dial_Motor_Get_Pos_Deal > 0)
		{
			Dial_Choose_Flag = 1;
		}
	}
	// 做一层保险
	if(Dial_Motor_Get_Pos_Deal > 2.0f * 3.14159265358979323846f)
	{
		Dial_Motor_Get_Pos_Deal -= 2.0f * (float)3.14159265358979323846;
	}
}

/********************************************射击模式修改与获取*****************************************************/
/**
  * @brief		 获取当前射击模式
  * @param[out]	 none	
  * @param[in]	 none
  * @retval		 none
  * @attention   none             
*/
uint8_t Shoot_Mode_Get(void)
{
	return Shoot_Mode;
}

/**
  * @brief		 获取上次的射击模式
  * @param[out]	 none	
  * @param[in]	 none
  * @retval		 none
  * @attention   none         
*/
uint8_t Shoot_Mode_Last_Get(void)
{
	return Shoot_Mode_Last;
}

/**
  * @brief		 在真正切换模式时清除射击各模式标志位等数据
  * @param[out]	 none	
  * @param[in]	 none
  * @retval		 none
  * @attention   none         
*/
void Shoot_Mode_Change_Clear(void)
{
	Single_Fire_Cnt=0;
	Reverse_Cnt=0;
	//Dial_Target_Pos = Dial_Motor_Get_Pos;//令拨盘目标位置等于当前位置，防止在切换为连续/单次射击时拨盘目标位置比当前位置不一致而拨盘直接转动射击
}
/**
  * @brief		 改变射击模式
  * @param[out]	 none	
  * @param[in]	 none
  * @retval		 none
  * @attention   选择射击模式时不能直接令 Shoot_Mode = ***;
                 而是要通过本函数来选择，因为不同模式之间存在着不同的联系关系，并且需要记录切换成当前模式前的上一个模式
				 当射击模式真的切换时会顺带清除射击相关的标志位
*/
void Shoot_Mode_Change(uint8_t Mode)
{
	if(Shoot_Mode_Get() == REVERSE_MODE )//如果当前正处于反转模式且要切换的模式不是停止模式则直接返回，不让切换模式
		return;
	if(Shoot_Mode != Mode)//若当前云台模式变化了则记录变化前一刻的模式
	{
		Shoot_Mode_Last = Shoot_Mode;  //给云台上一次模式赋值
		Shoot_Mode_Change_Clear();     //清除射击相关的标志位
	}
	Shoot_Mode = Mode;
}	

/********************************************射击模式控制*****************************************************/


/**
  * @brief		摩擦轮和拨盘电机的PID初始化
  * @param[out] none
  * @param[in]	none
  * @retval		none
  * @attention  none
                
*/
void Shoot_Motor_PID_Init(void)
{
	 //摩擦轮电机PID初始化
	 PID_Param_Init(&Friction_Motor_L_Speed_PID,POSITION_PID,16384,1200,13,0,0);	
     PID_Param_Init(&Friction_Motor_R_Speed_PID,POSITION_PID,16384,1200,13,0,0);
	 PID_Param_Init(&Friction_Motor_M_Speed_PID,POSITION_PID,16384,1200,13,0,0);
     //拨盘电机PID初始化	
	// PID_Improve_Param_Init(&Dial_Motor_Pos_PID,        7.0,    1.0f,  0.0f,  30,  0.1f,  0.1);
	 PID_Improve_Param_Init(&Dial_Motor_Pos_PID,        7.0f,    1.0f,  0.0f,  30,  0,  0.05);
}

/**
  * @brief		停止发射模式
  * @param[out] none
  * @param[in]	none
  * @retval		none
  * @attention  none            
*/
void Shoot_Stop_Fire_Control(void)
{
	 //开关
	Shoot_Motor_Switch(ON,ON);
	//拨盘、摩擦轮标志位置OFF
	Friction_Flag = Dial_Flag = OFF;
	//摩擦轮直接失力不断电还会转半天，故需要电机主动缓慢停下
	if(Friction_Target_Speed<1000)
	{
		Friction_Target_Speed=0;
	}
	else
	{
		Friction_Target_Speed-=10;
	}
	Dial_Target_Speed=0;//拨盘转速变为0
	//摩擦轮转速控制电流
	Friction_Motor_L_Current = PID_Calc(&Friction_Motor_L_Speed_PID, Friction_Motor_L_Get_Speed , -Friction_Target_Speed);//左边摩擦轮速度
	Friction_Motor_R_Current = PID_Calc(&Friction_Motor_R_Speed_PID, Friction_Motor_R_Get_Speed , Friction_Target_Speed);//右边摩擦轮速度	
    Friction_Motor_M_Current = PID_Calc(&Friction_Motor_M_Speed_PID, Friction_Motor_M_Get_Speed , -Friction_Target_Speed);//中间摩擦轮速度		
	//拨盘控制电流
	Dial_Magazine_Init_Pos_Comfirm();
	Dial_Motor_Current = PID_Improve_Calc(&Dial_Motor_Pos_PID, Dial_Motor_Get_Pos_Deal,Dial_Motor_Get_Speed, Dial_Target_Pos);
	
	if(fabs(Dial_Target_Pos - Dial_Motor_Get_Pos) > 0.1f)
	{
		Friction_Flag = ON;
	}
	else
	{
		Friction_Flag = OFF;
	}
}

/**
  * @brief		连续发射模式
  * @param[out] none
  * @param[in]	none
  * @retval		none
  * @attention  none            
*/
void Shoot_Continuous_Fire_Control(void)
{
	//开关
	Shoot_Motor_Switch(ON,ON);
	//开火判断
	if(Gimbal_Mode_Get()==AUTO_AIM_ARMOR_MODE || Gimbal_Mode_Get()==AUTO_AIM_BIG_BUFF_MODE || Gimbal_Mode_Get()==AUTO_AIM_SMALL_BUFF_MODE)//如果是自瞄模式且识别到了目标开火标志Dial_Flag由遥控和miniPC共同决定
		Dial_Flag = minipc_rx.fire_status && Fire_Remote_Flag;//
	else//否则就由遥控单独决定
		Dial_Flag = Fire_Remote_Flag;
	
	//检查发射前摩擦轮是否已经启动了
	if(Dial_Flag==ON)
	{
		Friction_Flag=ON;//如果摩擦轮忘开了还开火，则启动摩擦轮
	    if(Detection_Flag.Friction_Speed)//摩擦轮基本达到目标转速时拨盘再动
		{
			Dial_Flag=ON;
		}
		else
		{
			Dial_Flag=OFF;
		}
	}
	//射频控制
	Shoot_Freq_Control();
	//拨盘目标位置按照目标速度增加
	Dial_Target_Pos += Dial_Target_Speed/1000.0*SHOOT_TASK_PERIOD;
	
	//弹速控制
	Bullet_Speed_Control();
	//摩擦轮电机控制电流PID计算
	Friction_Motor_L_Current = PID_Calc(&Friction_Motor_L_Speed_PID, Friction_Motor_L_Get_Speed , -Friction_Target_Speed);//左边摩擦轮速度
	Friction_Motor_R_Current = PID_Calc(&Friction_Motor_R_Speed_PID, Friction_Motor_R_Get_Speed , Friction_Target_Speed);//右边摩擦轮速度	
    Friction_Motor_M_Current = PID_Calc(&Friction_Motor_M_Speed_PID, Friction_Motor_M_Get_Speed , -Friction_Target_Speed);//中间摩擦轮速度		
	//拨盘电机控制电流PID计算
	Dial_Motor_Current =  PID_Improve_Calc(&Dial_Motor_Pos_PID, Dial_Motor_Get_Pos,Dial_Motor_Get_Speed, Dial_Target_Pos);
}

/**
  * @brief		单发模式
  * @param[out] none
  * @param[in]	none
  * @retval		none
  * @attention         
*/
void Shoot_Single_Fire_Control(void)
{
	//开关
	Shoot_Motor_Switch(ON,ON);
//	Shoot_Motor_Switch(OFF,ON);
	if(Gimbal_Mode_Get()==AUTO_AIM_ARMOR_MODE || Gimbal_Mode_Get()==AUTO_AIM_BIG_BUFF_MODE || Gimbal_Mode_Get()==AUTO_AIM_SMALL_BUFF_MODE )//如果是自瞄模式开火标志Dial_Flag由遥控和miniPC共同决定
		Dial_Flag = minipc_rx.fire_status && Fire_Remote_Flag;//
	else//否则就由遥控决定
		Dial_Flag = Fire_Remote_Flag;
	
	if(Dial_Heat_Flag==0)
		Dial_Flag=Fire_Remote_Flag=0;
	
	//检查发射前摩擦轮是否已经启动了
	if(Dial_Flag==ON)
	  {
		 Friction_Flag=ON;//如果摩擦轮忘开了还开火，则启动摩擦轮
	     if(Detection_Flag.Friction_Speed)//摩擦轮基本达到目标转速时拨盘再动
		 {
			Dial_Flag=ON;
		 }
		 else
		 {
			Dial_Flag=OFF;
		 }
	  }
	
	//每次单发至少会有DIAL_SINGLE_SHOOT_MIN_INTERVAL_TIME的时间间隔
	if(Single_Fire_Cnt>0)
		Single_Fire_Cnt--;
	if(Dial_Flag==ON && Single_Fire_Cnt==0)
	{
		Shoot_Heat_Data.bullet_num++;//射出弹丸计数加一
		
		//防止堵转等情况造成影响
		Shoot_Heat_Data.bullet_num=Limit_Range(Shoot_Heat_Data.bullet_num,(Dial_Motor_Get_Pos+0.5f*DIAL_SINGLE_SHOOT_ADD_POS-Dial_Magazine_Init_Pos)/DIAL_SINGLE_SHOOT_ADD_POS,(Dial_Motor_Get_Pos+0.5f*DIAL_SINGLE_SHOOT_ADD_POS-Dial_Magazine_Init_Pos)/DIAL_SINGLE_SHOOT_ADD_POS+1);
		
		Dial_Flag=Fire_Remote_Flag=OFF;//拨盘标志位再清零
		Virtual_Heat +=  Shoot_Heat_Data.one_bullet_consume;//虚拟热量增加
		Single_Fire_Cnt =  DIAL_SINGLE_SHOOT_MIN_INTERVAL_TIME/SHOOT_TASK_PERIOD;
		Dial_Target_Pos = Dial_Magazine_Init_Pos + Shoot_Heat_Data.bullet_num*DIAL_SINGLE_SHOOT_ADD_POS;		
	}

	//弹速控制
	Bullet_Speed_Control();
	
	//摩擦轮电机控制电流PID计算
	Friction_Motor_L_Current = PID_Calc(&Friction_Motor_L_Speed_PID, Friction_Motor_L_Get_Speed , -Friction_Target_Speed);//左边摩擦轮速度
	Friction_Motor_R_Current = PID_Calc(&Friction_Motor_R_Speed_PID, Friction_Motor_R_Get_Speed , Friction_Target_Speed);//右边摩擦轮速度	
    Friction_Motor_M_Current = PID_Calc(&Friction_Motor_M_Speed_PID, Friction_Motor_M_Get_Speed , -Friction_Target_Speed);//中间摩擦轮速度				

	//是否慢速拨拨盘
	static float Dial_Target_Pos_Give=0;

	if(fabs(Dial_Target_Pos_Give-Dial_Target_Pos)<0.01)
		Dial_Target_Pos_Give = Dial_Target_Pos;
	else
		Dial_Target_Pos_Give += ( Dial_Target_Pos_Give<Dial_Target_Pos?0.008 : -0.008);
	
	if(SLOW_DIAL_SWITCH)
	   Dial_Motor_Current =  PID_Improve_Calc(&Dial_Motor_Pos_PID, Dial_Motor_Get_Pos,Dial_Motor_Get_Speed, Dial_Target_Pos_Give);
	else
	   Dial_Motor_Current =  PID_Improve_Calc(&Dial_Motor_Pos_PID, Dial_Motor_Get_Pos,Dial_Motor_Get_Speed, Dial_Target_Pos);
}

/**
  * @brief		反转模式
  * @param[out] none
  * @param[in]	none
  * @retval		none
  * @attention  none           
*/
void Shoot_Reverse_Control(void)
{
	//开关
	Shoot_Motor_Switch(ON,ON);
	
	if(Reverse_Cnt==0)
	{
		Shoot_Heat_Data.bullet_num-=2;
		Dial_Target_Pos = Dial_Magazine_Init_Pos + Shoot_Heat_Data.bullet_num*DIAL_SINGLE_SHOOT_ADD_POS;
	}

	Reverse_Cnt++;
	if(Reverse_Cnt>=DIAL_REVERSE_TIME/SHOOT_TASK_PERIOD)
	{
		Reverse_Cnt=0;
		Detection_Flag.Dial_Stall=0;//清除堵转检测标志位
	    Shoot_Heat_Data.bullet_num+=1;
		Shoot_Mode=Shoot_Mode_Last_Get();//切换回上一个模式
	}
	//摩擦轮电机控制电流PID计算
   	Friction_Motor_L_Current = PID_Calc(&Friction_Motor_L_Speed_PID, Friction_Motor_L_Get_Speed , -Friction_Target_Speed);//左边摩擦轮速度
	Friction_Motor_R_Current = PID_Calc(&Friction_Motor_R_Speed_PID, Friction_Motor_R_Get_Speed , Friction_Target_Speed);//右边摩擦轮速度	
    Friction_Motor_M_Current = PID_Calc(&Friction_Motor_M_Speed_PID, Friction_Motor_M_Get_Speed , -Friction_Target_Speed);//中间摩擦轮速度			
	//拨盘电机控制电流PID计算
	Dial_Motor_Current =  PID_Improve_Calc(&Dial_Motor_Pos_PID, Dial_Motor_Get_Pos,Dial_Motor_Get_Speed, Dial_Target_Pos);
}

/**
  * @brief		堵转标志位处理
  * @param[in]		
  * @param[out]		
  * @retval				
*/
void Shoot_Dial_Stall_Flag_Deal(void)
{
	if(Detection_Flag.Dial_Stall==1)
	{
		Shoot_Mode_Change(REVERSE_MODE);//切换为反转模式
	}
}
/********************************************射频，弹速控制*****************************************************/
/**
  * @brief		射频控制函数
  * @param[out] none
  * @param[in]	none
  * @retval		none
  * @attention             
*/
void Shoot_Freq_Control(void)
{
	if(Dial_Flag==OFF)//如果拨盘标志位为0则拨盘目标转速为0
	{
		Dial_Target_Speed=0;
	}
	else//如果拨盘标志位为ON,则根据热量冷却等数据计算拨盘转速
	{
	    //根据射频计算出拨盘电机转子的转速（rpm）
		Dial_Target_Speed = Shoot_Heat_Data.shoot_freq/DIAL_CAPACITY*DIAL_REDUCTION_RATIO*36*60;
	}
}

/**
  * @brief		弹速控制函数
  * @param[out] none
  * @param[in]	none
  * @retval		none
  * @attention  控制摩擦轮的转速Friction_Speed       
*/
void Bullet_Speed_Control(void)
{
	if(Friction_Flag==ON)
	{
		if(BULLET_SPEED_CLOSED_LOOP_SWITCH)//如果弹速闭环开启则利用裁判系统传回数据对弹速进行闭环控制
		{
			if((Referee_Data.shooter_initial_speed_last ==Referee_Data.shooter_initial_speed) ||\
			(Referee_Data.shooter_initial_speed>(BULLET_SPEED_TARGET-0.15) && Referee_Data.shooter_initial_speed<(BULLET_SPEED_TARGET+0.15)) \
			|| (Referee_Data.shooter_initial_speed<9.0f) || (Referee_Data.shooter_initial_speed>15.0f))
			{
				//如果裁判系统反馈射速在一个很接近目标速度的合理范围,或裁判系统射速不变时,或者传回数据明显有错时则不做任何处理
				return ;
			}
			else 
			{
				Bullet_Speed_Error=3*(Referee_Data.shooter_initial_speed-BULLET_SPEED_TARGET);
				Friction_Target_Speed_ClosedLoop+=-(Bullet_Speed_Error<-6?-6:(Bullet_Speed_Error>6?6:Bullet_Speed_Error));
			}
			Friction_Target_Speed_ClosedLoop=Limit_Range(Friction_Target_Speed_ClosedLoop,FRICTION_SPEED_DEFAULT-300,FRICTION_SPEED_DEFAULT+300);//限幅
			Friction_Target_Speed = Friction_Target_Speed_ClosedLoop;
		}
		else//如果弹速闭环关闭的话则用用户手动调的值
		{
			Friction_Target_Speed = Friction_Target_Speed_User;
			Friction_Target_Speed = Limit_Range(Friction_Target_Speed,FRICTION_SPEED_DEFAULT-500,FRICTION_SPEED_DEFAULT+500);//限幅
		}
	}
	else
	{
		if(Friction_Target_Speed<1000)
		{
			Friction_Target_Speed=0;
		}
		else
		{
			Friction_Target_Speed-=15;
		}
		
	}
}
/********************************************热量控制*****************************************************/
/**
  * @brief		热量控制初始化
  * @param[in]		
  * @param[out]		
  * @retval				
*/
void Shoot_Heat_Control_Init(void)
{
	//联盟赛爆发优先
	Shoot_Heat_Data.one_bullet_consume = 100;
	Shoot_Heat_Data.safe_heat_remaining = 1*Shoot_Heat_Data.one_bullet_consume;
	Referee_Data.shooter_barrel_cooling_val = Referee_Data.shooter_barrel_cooling_val;
	Referee_Data.shooter_heat_limit = Referee_Data.shooter_heat_limit;
	Referee_Data.shooter_heat = Referee_Data.shooter_heat;
	Shoot_Heat_Data.max_shoot_freq=MAX_SHOOT_FREQUNCY;
}


/**
  * @brief		热量控制
  * @param[in]	none
  * @param[out]	none
  * @retval		单发射击，剩余热量小于安全值则不让射
*/
void Shoot_Heat_Control(void)
{
	//若不需要热量控制退出函数
    if(SHOOT_HEAT_CONTROL_SWITCH != ON)
	{
		Dial_Heat_Flag=ON;
		return;
	}
	//更新热量相关数据
	Shoot_Heat_Data.shooter_barrel_cooling_value = Referee_Data.shooter_barrel_cooling_val;//每秒冷却
	Shoot_Heat_Data.shooter_heat_limit           = Referee_Data.shooter_heat_limit;//最大热量限制

	if(VTRTUAL_HEAT_SWITCH)
	    Shoot_Heat_Data.shooter_heat = Virtual_Heat;//使用虚拟热量作为当前热量
	else
	    Shoot_Heat_Data.shooter_heat = Referee_Data.shooter_heat ;//使用裁判系统热量作为当前热量
			
	Shoot_Heat_Data.heat_remaining = Shoot_Heat_Data.shooter_heat_limit - Shoot_Heat_Data.shooter_heat;//计算剩余热量
    
	if(Shoot_Heat_Data.heat_remaining<Shoot_Heat_Data.safe_heat_remaining)//剩余热量小于安全值则不让射
		Dial_Heat_Flag=OFF;
	else
		Dial_Heat_Flag=ON;
}

//虚拟热量计算，避免裁判系统热量反馈不及时
void Virtual_Heat_Caculate(void)
{
//	//虚拟热量计算
//	if(Dial_Flag)//如果在开火则虚拟热量根据射频增加
//	{
//		Virtual_Heat+=100*Shoot_Heat_Data.shoot_freq/1000.0f*SHOOT_TASK_PERIOD;
//	}
//	
//	
//	if(    Dial_Flag)//如果在开火则虚拟热量根据射频增加
//	{
//		Virtual_Heat+=100*Shoot_Heat_Data.shoot_freq/1000.0f*SHOOT_TASK_PERIOD;
//	}
	//自然冷却
	if(Virtual_Heat-(Shoot_Heat_Data.shooter_barrel_cooling_value/1000.0f*SHOOT_TASK_PERIOD)<0)
		Virtual_Heat=0;
	else
	    Virtual_Heat-=Shoot_Heat_Data.shooter_barrel_cooling_value/1000.0f*SHOOT_TASK_PERIOD;
}


/**
  * @brief		角度归一化：把任意角度约束到 [-PI, PI]
  * @param[in]	ang：待归一角度
  * @param[out] none
  * @retval		归一角度
*/
static float angleNormalize(float ang)
{
    while (ang >  3.14159265358979323846) ang -= 2.0f * 3.14159265358979323846;
    while (ang < -3.14159265358979323846) ang += 2.0f * 3.14159265358979323846;
    return ang;
}
/**
  * @brief		拨盘弹槽位置获取
  * @param[in]	n:等分份数  x:已知某一个等分点角度 
  * @param[out]	outArr:存储结果数组(容量≥n)
  * @retval		none
*/
void Dial_Magazine_Pos_Get(uint16_t n, float x, float* arr)
{
    if(n <= 1 || arr == NULL) return;
    float step = (2.0f * (float)3.14159265358979323846) / (float)n;
    // 先生成所有等分点
    for(uint16_t i = 0; i < n; i++)
    {
        float curAng = x + (float)i * step;
        arr[i] = angleNormalize(curAng);
    }
	//冒泡排序从小到大
    for(uint16_t i = 0; i < n - 1; i++)
	{
		for(uint16_t j = 0; j < n - 1 - i; j++)
		{
			if(arr[j] > arr[j+1])   
			{
				float tmp = arr[j];
				arr[j] = arr[j+1];
				arr[j+1] = tmp; 
			}
		}
	}
}
/**
  * @brief		拨盘弹槽初始位置选择
  * @param[in]	
  * @param[out]	
  * @retval		none
*/
void Dial_Magazine_Init_Pos_Choose(uint16_t n,float x,float* arr)
{
	// 安全判断
    if (arr == NULL || n <= 0) return ;

	float nearest = arr[n - 1];	// 先等于最后一个最大的角度
	
    // 数组已经从小到大排序，直接遍历找最后一个 < x 的值
    for (uint16_t i = 0; i < n; i++) 
	{
        if (arr[i] < x+0.05) //这里x+0.05是为了防止基本到达该位置了还选择下一个位置
		{
            nearest = arr[i]; // 不断更新，最后留下的就是最近的
        }
    }
	if(nearest != arr[n - 1])
	{
		Dial_Choose_Flag = 1;
	}
    Dial_Magazine_Init_Pos=nearest;
    Dial_Target_Pos=nearest;
}
