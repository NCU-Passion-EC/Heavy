/*******************************************************************************
                      版权所有 (C), 2025-NCUROBOT
 *******************************************************************************
  文 件 名   : imu_task.c
  版 本 号   : V1.0
  作    者   : 胡俊杰
  生成日期   : 2024.9.20
  最近修改   : 2025.6.22
  功能描述   : 关于IMU的任务（欧拉角解算，角速度，加速度低通滤波，世界坐标系下的加速度，恒温控制，附带适应不同安装姿态，零偏纠正的功能）
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "imu_task.h"
#include "QuaternionEKF.h"
#include "bsp_dwt.h"
#include "tim.h"
#include "pid.h"
#include "arm_math.h"
#include "BMI088driver.h"
#include "FreeRTOS.h"
#include "task.h"
/* 内部宏定义 ----------------------------------------------------------------*/

/* 内部自定义数据类型的变量 --------------------------------------------------*/

/* 内部变量 ------------------------------------------------------------------*/
IMU_t IMU;                     //存储着imu测得与解算得到得各数据的结构体
pid_t IMU_Temp_PID;            //IMU温控pid
/* 内部函数原型声明 ----------------------------------------------------------*/
void IMU_Get_Data(uint32_t ms); //读取BMI088的角速度，加速度与温度的数据,同时做适应不同安装姿态并做零偏校准
void IMU_TempCtrl_Init(void);  //恒温控制初始化
void IMU_TempCtrl(void);       //恒温控制
void IMU_Matrix_Update(void);  //旋转矩阵更新
/* 函数主体部分 --------------------------------------------------------------*/
/**
  * @brief		IMU任务函数
  * @param[out]	none
  * @param[in]	none
  * @retval		none
  * @attention  注意该任务需要较高的优先级，否则可能会导致每次解算的周期不稳定，进而导致解算得到的欧拉角数据不准        
*/
void IMU_Task(void *argument)
{
  /* USER CODE BEGIN IMU_Task */
	DWT_Init();                                              				 //dwt初始化
    IMU_QuaternionEKF_Init(10, 0.001, 10000000, 1, 0.001f,0); 				 //ekf初始化（参数不用动，除了倒二参数计算周期不为1ms的话需要改变）
	while(BMI088_init());                                                    //BMI088初始化
	IMU_TempCtrl_Init();                                                     //IMU温控初始化          
 	TickType_t previousWakeTime = xTaskGetTickCount();
  /* Infinite loop */
  for(;;)
  {
	  IMU_Get_Data(0);                                                        //读取BMI088的角速度，加速度与温度的数据,同时做适应不同安装姿态并做零偏校准
	  for(uint8_t i=0;i<3;i++)                                                //角速度和加速度低通滤波
	  {
		 IMU.gyro_last[i] = IMU.gyro[i];
		 IMU.gyro[i] = 0.3f*IMU.gyro_last[i] + 0.7f*IMU.gyro_raw[i];
		  
		 IMU.accel_last[i] = IMU.accel[i];
		 IMU.accel[i] = 0.3f*IMU.accel_last[i] + 0.7f*IMU.accel_raw[i];
	  }
	  IMU_Matrix_Update();                                                   //更新旋转矩阵
	  IMU.yaw_last = IMU.yaw;                                                //将现在的yaw赋值给yaw_last 
	  IMU_QuaternionEKF_Update(IMU.gyro_raw[0],IMU.gyro_raw[1],IMU.gyro_raw[2],IMU.accel_raw[0],IMU.accel_raw[1],IMU.accel_raw[2]);  //ekf姿态解算部分
	 //ekf获取姿态角度函数
	 IMU.pitch= Get_Pitch()/360.0*2*PI;										 //获得pitch
	 IMU.roll = Get_Roll() /360.0*2*PI;										 //获得roll
	 IMU.yaw  = Get_Yaw()  /360.0*2*PI;										 //获得yaw                      

	  if(IMU.yaw-IMU.yaw_last<-PI)                                           //记录绕Z轴的旋转圈数
	  {
		   IMU.cnt++;	
	  }
	  else if(IMU.yaw-IMU.yaw_last>PI)
	  {
		   IMU.cnt--;
	  }                                                      
	 
	  IMU.yaw_total=IMU.cnt*2*PI+IMU.yaw;                 			         //得到可以范围在负无穷到正无穷连续变化的yaw_total
	  IMU_TempCtrl();                                                        //恒温控制
      vTaskDelayUntil(&previousWakeTime,IMU_TASK_PERIOD);                                  //这里的绝对延时必须为1ms,否则解算得到的数据将过大或过小（若偏要改，则要把IMU_QuaternionEKF_Init倒二的参数一起修改至同周期）
  }
  /* USER CODE END IMU_Task */
}


/**
  * @brief		IMU温控初始化
  * @param[out]	none
  * @param[in]	none
  * @retval		none	
  * @attention  none
*/
void IMU_TempCtrl_Init(void)
{
	PID_Param_Init(&IMU_Temp_PID, POSITION_PID ,IMU_TEMP_PID_MAX_OUT, IMU_TEMP_PID_MAX_IOUT, IMU_TEMP_PID_KP, IMU_TEMP_PID_KI, IMU_TEMP_PID_KD);//pid输出范围0~10000      
	HAL_TIM_PWM_Start(&IMU_TEMP_TIM, IMU_TEMP_TIM_CHANNEL);                                 //启动PWM进行加热
}


/**
  * @brief		IMU温控
  * @param[out]	none
  * @param[in]	none
  * @retval		none	
  * @attention  对IMU的恒温控制是通过获得IMU温度和控制输出PWM的占空比来闭环实现的，mos管作为开关元件，
                接收 PWM 信号后高频导通 / 截止，控制加热电阻两端24V电压的通断时间，注意调整这些恒温控制相关参数时要接入24V输入再调
*/
void IMU_TempCtrl(void)
{
	if(IMU.temperate>=IMU_TEMP_TARGET-2)                            //当温度达到与目标温度差2度后，减少PID的积分输出，提前刹车，使得温度更快趋于稳定
	{
		IMU_Temp_PID.max_iout=IMU_TEMP_PID_MAX_IOUT/2;
		IMU_Temp_PID.Ki=IMU_TEMP_PID_KI/3;
	}
	
	PID_Calc(&IMU_Temp_PID, IMU.temperate, IMU_TEMP_TARGET);        //PID计计算输出算得到PWM输出比较寄存器的值
	
	if(IMU_Temp_PID.pos_out < 0)                            //如果PID计算输出得出负数则让其输出为零，毕竟PWM只能主动加热，不能主动降温
	{
		IMU_Temp_PID.pos_out=0;
	}
	
	__HAL_TIM_SET_COMPARE(&IMU_TEMP_TIM, IMU_TEMP_TIM_CHANNEL ,IMU_TEMP_PID_FEEDFORWARD+IMU_Temp_PID.pos_out);//设置PWM占空比

}

/**
  * @brief		更新世界坐标系下的加速度
  * @param[out]	none
  * @param[in]	none
  * @retval		none	
  * @attention  IMU.accel_n[0],IMU.accel_n[1],IMU.accel_n[2]分别是机器人沿着世界坐标系，x(前后)，y(左右)，z(上下)方向上的加速度（不受机身或者说IMU相对地面的倾角所带来的影响）
                注意，这里令syaw为0,cyaw为1可以理解是为了让得到的世界坐标系下沿着x，y轴的加速度方向可以跟随着IMU一起绕z轴旋转，这样得到的accel_n[0],accel_n[1]便直接是
	            机器人本身沿着前后和左右方向的加速度，所以其实严格来讲也不能说accel_n[0],accel_n[1]是世界坐标系下的加速度）
*/
void IMU_Matrix_Update(void)
{
	float syaw,cyaw;
	float spitch,cpitch;
	float sroll,croll;
   
	//计算欧拉角的余弦、正弦值
	//这里令syaw为0,cyaw为1可以理解是为了让得到的世界坐标系下沿着x，y轴的加速度方向可以跟随着IMU一起绕z轴旋转，
	syaw = 0.0f;
	cyaw = 1.0f;
	spitch = arm_sin_f32(IMU.pitch);
	cpitch = arm_cos_f32(IMU.pitch);	
	sroll = arm_sin_f32(IMU.roll);
	croll = arm_cos_f32(IMU.roll);
		
	//旋转矩阵
    float temp_matrix[3][3] = {	cyaw*cpitch, -syaw*croll+cyaw*spitch*sroll, syaw*sroll+cyaw*spitch*croll,          
							    syaw*cpitch, cyaw*croll+syaw*spitch*sroll,  -cyaw*sroll+syaw*spitch*croll,
							    -spitch,     cpitch*sroll,                  cpitch*croll                  };

	//更新世界坐标系下的加速度							
	IMU.accel_n[0]=temp_matrix[0][0]*IMU.accel[0]+temp_matrix[0][1]*IMU.accel[1]+temp_matrix[0][2]*IMU.accel[2];//x
	IMU.accel_n[1]=temp_matrix[1][0]*IMU.accel[0]+temp_matrix[1][1]*IMU.accel[1]+temp_matrix[1][2]*IMU.accel[2];//y
	IMU.accel_n[2]=temp_matrix[2][0]*IMU.accel[0]+temp_matrix[2][1]*IMU.accel[1]+temp_matrix[2][2]*IMU.accel[2];//z			
									
}


/**
  * @brief		IMU获取数据
  * @param[out]	none
  * @param[in]	校准用的ms数：ms
  * @retval		none	
  * @attention  本函数在读取IMU(BMI088)的数据时还实现了两个功能：
  功能1：适应不同的IMU安装姿态。通过改变imu_task.h里的宏定义即可适配不同安装姿态，不用再担忧各数据的方向改变问题（只要不是斜着装就行）
  功能2：校准零漂。理论上ms数越大校准值就越精准，建议先给一个比较大的ms（至少5000、6000，给15000、20000更好），然后打开调试待IMU.gyro_offset[i]、IMU.accel_scale 
  计算出来后复制，然后把值复制粘贴到对应的宏定义中。然后再ms给0，接着正常使用就好。（校准时IMU基本平放后不要动就好，稍微有点不平对校准影响不大）
  更换新板子、更换安装姿态、设定温度变化或者好久没校准过了，都应该重新再校准一遍。

*/
void IMU_Get_Data(uint32_t ms)
{
	static uint32_t ms_cnt=0;//记录计算单次补偿量时过了毫秒
	//用于计算校准值
	static float gyrosum[3]={0};
	static float accelsum=0;
	
	float gyro[3],accel[3];                         //用来暂时存储角速度、加速度数据
	BMI088_read(gyro, accel, &IMU.temperate);       //读取BMI088的角速度，加速度与温度数据
	float temporary;								//作为临时变量方便交换数据
	
	//适应不同安装姿态的条件编译代码
#ifdef IMU_X_POSITIVE_90_DEGREES
	temporary = gyro[1];
	gyro[1]   = - gyro[2];
	gyro[2]   = temporary;
	temporary = accel[1];
	accel[1]  = - accel[2];
	accel[2]  = temporary;
#endif
#ifdef IMU_X_OPPSITE_90_DEGREES
	temporary = gyro[1];
	gyro[1]   = gyro[2];
	gyro[2]   = - temporary;
	temporary = accel[1];
	accel[1]  = accel[2];
	accel[2]  = - temporary;
#endif
#ifdef IMU_X_180_DEGREES
	gyro[1]   = - gyro[1];
	gyro[2]   = - gyro[2];
	accel[1]  = - accel[1];
	accel[2]  = - accel[2];
#endif
	
#ifdef IMU_Y_POSITIVE_90_DEGREES
	temporary = gyro[0];
	gyro[0]   = gyro[2];
	gyro[2]   = - temporary;
	temporary = accel[0];
	accel[0]  = accel[2];
	accel[2]  = - temporary;
#endif
#ifdef IMU_Y_OPPSITE_90_DEGREES
	temporary = gyro[0];
	gyro[0]   = - gyro[2];
	gyro[2]   = temporary;
	temporary = accel[0];
	accel[0]  = - accel[2];
	accel[2]  = temporary;
#endif
#ifdef IMU_Y_180_DEGREES
	gyro[0]   = - gyro[0];
	gyro[2]   = - gyro[2];
	accel[0]  = - accel[0];
	accel[2]  = - accel[2];
#endif

#ifdef IMU_Z_POSITIVE_90_DEGREES
	temporary = gyro[0];
	gyro[0]   = -gyro[1];
	gyro[1]   = temporary;
	temporary = accel[0];
	accel[0]  = -accel[1];
	accel[1]  = temporary;
#endif
#ifdef IMU_Z_OPPSITE_90_DEGREES
	temporary = gyro[0];
	gyro[0]   = gyro[1];
	gyro[1]   = -temporary;
	temporary = accel[0];
	accel[0]  = accel[1];
	accel[1]  = -temporary;
#endif
#ifdef IMU_Z_180_DEGREES
	gyro[0]   = - gyro[0];
	gyro[1]   = - gyro[1];
	accel[0]  = - accel[0];
	accel[1]  = - accel[1];
#endif
	

	if(ms==0)//如果校准ms数为0即不需要再校准，则校准值以宏定义的值为准
	{
		IMU.gyro_offset[0] = GX_OFFSET;
		IMU.gyro_offset[1] = GY_OFFSET;
		IMU.gyro_offset[2] = GZ_OFFSET;
		IMU.accel_scale    = ACCEL_SCALE;
	}
	else//如果校准ms数不为0即需要校准，则校准值以现在的测试计算值为准
	{
		if(ms_cnt ==0 )
		{
			//先给一个默认值，防止干扰校准
			IMU.gyro_offset[0] = 0;
			IMU.gyro_offset[1] = 0;
			IMU.gyro_offset[2] = 0;
			IMU.accel_scale    = 1;
		}
		if(ms_cnt<0xFFFFFFFF)//防止ms_cnt溢出
		ms_cnt++;//ms_cnt每次加一
		if(ms_cnt < ms+1000 && ms_cnt >= 1000)//前1000次不计入，防止一开始数据不稳定造成干扰，所以其实校准全过程花的时间比给的时间长1秒
		{
			for(uint8_t i=0;i<3;i++)                                             
			{
				gyrosum[i]  += gyro[i];
			}
			accelsum += IMU.accel_n[2];   //这里的Z轴的加速度用世界坐标系下的加速度，这样可以避免校准时IMU摆放不太平带来的误差
		}
		else if(ms_cnt == ms+1000)//计算校准值
		{
			for(uint8_t i=0;i<3;i++)                                             
			{
				IMU.gyro_offset[i]  = gyrosum[i]/ms;
			}
			IMU.accel_scale = G_REAL / (accelsum/ms);
		}
	}

	//赋值并根据校准值校准
	for(uint8_t i=0;i<3;i++)                                             
	{
		IMU.gyro_raw[i]  = gyro[i] - IMU.gyro_offset[i];
		IMU.accel_raw[i] = accel[i]*IMU.accel_scale;
	}
	//当yaw轴角速度绝对值小于该值时视为0，这样可以让静止时的yaw很稳定
	//YAW_CHEAT的值越大稳定效果越强，但会导致慢速转动时误判转速为0，YAW_CHEAT的值太小的话又没什么效果，不需要的话给0或者注释掉就行
#ifdef YAW_CHEAT
	if(fabsf(IMU.gyro_raw[2])<YAW_CHEAT)
			IMU.gyro_raw[2]=0;
#endif	
}

