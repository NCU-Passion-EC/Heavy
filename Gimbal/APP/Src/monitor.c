#include "monitor.h"
/* 内部宏定义 ----------------------------------------------------------------*/

/* 内部自定义数据类型的变量 --------------------------------------------------*/
Detection_Flag_t Detection_Flag;

/* 内部变量 ------------------------------------------------------------------*/
#define abs(x) ((x)>0?(x):-(x))

/* 内部函数原型声明 ----------------------------------------------------------*/

/* 函数主体部分 --------------------------------------------------------------*/
// /**
//   * @brief		堵转检测任务函数
//   * @param[out]	none
//   * @param[in]	none
//   * @retval		none
//   * @attention  如果标志位已经置1了就不检测了，还认为是堵转，堵转标志位需要在其他地方手动清0       
// */
// uint8_t Dial_Stall_Detect(void)
// {
// 	static uint32_t cnt=0;
	
// 	//如果标志位已经置1了就不检测了，还认为是堵转，堵转标志位需要在其他地方手动清0
// 	if(Detection_Flag.Dial_Stall==1)
// 	{
// 		return 1;
// 	}
// 	//检测是否堵转计数
// 	if((Shoot_Mode_Get()== CONTINUOUS_FIRE_MODE || Shoot_Mode_Get() == SINGLE_FIRE_MODE ) \
// 		 && Dial_Motor_Get_Speed < 0.1 && (Dial_Motor.Tor > 5.8f)&& cnt<DIAL_STALL_TIME/DETECTION_TASK_PERIOD )
// 	{
// 		cnt+=2;
// 	}
// 	else 
// 	{
// 		if(cnt>0)
// 			cnt--;
// 	}
// 	//若计数大于一定值则清零计数并返回1
// 	if(cnt>=DIAL_STALL_TIME/DETECTION_TASK_PERIOD)
// 	{		
// 		cnt = 0;
// 		return 1;
// 	}
// 	else
// 		return  0;
// }

