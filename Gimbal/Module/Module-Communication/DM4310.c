/*******************************************************************************
                      版权所有 (C), 2024-NCUROBOT
 *******************************************************************************
  文 件 名   : jointMotor_control.c
  版 本 号   : V1.0
  作    者   : 胡俊杰
  生成日期   : 2024.9.20
  最近修改   : 
  功能描述   : 达妙DM-J4310P-2EC电机的控制函数(暂时只包含MIT模式,因为用不到位置和速度控制模式)
  函数列表   :  
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "DM4310.h"
#include "shoot_task.h"
/* 内部宏定义 ----------------------------------------------------------------*/
#define Limit_Range(x,min,max) ((x) < (max)? ((x) > (min)? (x):(min)):(max))//限幅
/* 内部自定义数据类型的变量 --------------------------------------------------*/
DM4310P_Pack_t Yaw_Motor,Pitch_Motor,Dial_Motor;
/* 内部变量 ------------------------------------------------------------------*/

/* 内部函数原型声明 ----------------------------------------------------------*/

/* 函数主体部分 --------------------------------------------------------------*/
/**
************************************************************************
* @brief:      	float_to_uint: 浮点数转换为无符号整数函数
* @param[in]:   x_float:	待转换的浮点数
* @param[in]:   x_min:		范围最小值
* @param[in]:   x_max:		范围最大值
* @param[in]:   bits: 		目标无符号整数的位数
* @retval:     	无符号整数结果
* @details:    	将给定的浮点数 x 在指定范围 [x_min, x_max] 内进行线性映射，映射结果为一个指定位数的无符号整数
************************************************************************
**/
static uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    
    return (uint16_t) ((x-offset)*((float)((1<<bits)-1))/span);
}

/**
************************************************************************
* @brief:      	uint_to_float: 无符号整数转换为浮点数函数
* @param[in]:   x_int: 待转换的无符号整数
* @param[in]:   x_min: 范围最小值
* @param[in]:   x_max: 范围最大值
* @param[in]:   bits:  无符号整数的位数
* @retval:     	浮点数结果
* @details:    	将给定的无符号整数 x_int 在指定范围 [x_min, x_max] 内进行线性映射，映射结果为一个浮点数
************************************************************************
**/
static float uint_to_float(int x_int, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}

/**
  * @brief          DM4310P电机初始化
  * @param[out]     none
  * @param[in]      none
  * @retval         设零点的同时也会使能电机
*/
void DM4310P_Init(void)
{    
	
}
/**
  * @brief		MIT模式下的电机控制函数
  * @param[out]	none
  * @param[in]: ID:	    电机CAN ID，指定目标电机
  * @param[in]: pos:	位置给定值
  * @param[in]: vel:	速度给定值
  * @param[in]: kp:		位置比例系数
  * @param[in]: kd:		位置微分系数
  * @param[in]: tor:	转矩给定值
  * @retval		none	
  * @attention  可以粗略理解为电机最终输出力矩tor_out = tor + kp*(pos - pos_now) + kd*(vel - vel_now) 
				注意这里的参数输入的就直接是输出轴的参数,且只有在mode为ColsedLoop(闭环伺服控制)时，后5个参数才有作用
*/
void DM4310P_MIT_Control(CAN_HandleTypeDef * hcan,uint16_t ID, float pos, float vel, float kp, float kd, float tor)
{
	CAN_TxHeaderTypeDef  CAN_TxHeader;
	uint8_t DATA[8];
	uint32_t CAN_Tx_Malibox;
	
	CAN_TxHeader.StdId = ID;
	CAN_TxHeader.IDE = CAN_ID_STD;
	CAN_TxHeader.RTR = CAN_RTR_DATA;
	CAN_TxHeader.DLC = 0X08;
	
	//输入参数限幅
	pos=Limit_Range(pos,P_MIN,P_MAX);
	vel=Limit_Range(vel,V_MIN,V_MAX);
	kp=Limit_Range(kp,KP_MIN,KP_MAX);
	kd=Limit_Range(kd,KD_MIN,KD_MAX);
	tor=Limit_Range(tor,T_MIN,T_MAX);
	
	
    uint16_t pos_tmp,vel_tmp,kp_tmp,kd_tmp,tor_tmp;
	
	pos_tmp = float_to_uint(pos,  P_MIN,  P_MAX,  16);
    vel_tmp = float_to_uint(vel,  V_MIN,  V_MAX,  12);
	kp_tmp  = float_to_uint(kp,   KP_MIN, KP_MAX, 12);
	kd_tmp  = float_to_uint(kd,   KD_MIN, KD_MAX, 12);
    tor_tmp = float_to_uint(tor,  T_MIN,  T_MAX,  12);

	DATA[0] = (pos_tmp >> 8);
	DATA[1] = pos_tmp;
	DATA[2] = (vel_tmp >> 4);
	DATA[3] = ((vel_tmp&0xF)<<4)|(kp_tmp>>8);
	DATA[4] = kp_tmp;
	DATA[5] = (kd_tmp >> 4);
	DATA[6] =  ((kd_tmp&0xF)<<4)|(tor_tmp>>8);
	DATA[7] = tor_tmp;
	
	HAL_CAN_AddTxMessage(hcan, &CAN_TxHeader, DATA, &CAN_Tx_Malibox);	
	
}
/**
  * @brief          DM4310P电机力控
  * @param[out]     none
  * @param[in]      ID：电机ID Torque：扭矩
  * @retval         none
  * @attention      扭矩会被限制在MAX_DM4310P_TORQUE内
*/
void DM4310P_Torque_Control(CAN_HandleTypeDef * hcan,uint16_t ID,float Torque)
{
	DM4310P_MIT_Control(hcan,ID,0.0f,0.0f,0.0f,0.0f,Torque);
}
/**
  * @brief          DM4310P电机力,阻尼控制
  * @param[out]     none
  * @param[in]      ID：电机ID Torque：扭矩  Damp：阻尼
  * @retval         none
  * @attention      扭矩会被限制在MAX_DM4310P_TORQUE内
*/
void DM4310P_Torque_Damp_Control(CAN_HandleTypeDef * hcan,uint16_t ID,float Torque,float Damp)
{
	DM4310P_MIT_Control(hcan,ID,0.0f,0.0f,0.0f,Damp,Torque);
}
//CMD_MOTOR_MODE     控制电机(相当于使能)
//CMD_RESET_MODE     刷新模式（相当于失能）
//CMD_ZERO_POSITION  设置当前位置为零点
void DM4310P_ControlCmd(CAN_HandleTypeDef * hcan,uint8_t cmd,uint16_t ID)
{
	
	CAN_TxHeaderTypeDef  CAN_TxHeader;
    uint32_t CAN_Tx_Malibox;
	CAN_TxHeader.StdId = ID;
	CAN_TxHeader.IDE = CAN_ID_STD;
	CAN_TxHeader.RTR = CAN_RTR_DATA;
	CAN_TxHeader.DLC = 0X08;
	
	
    uint8_t buf[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00};
    switch(cmd)
    {
        case CMD_MOTOR_MODE:
            buf[7] = 0xFC;
        break;        
        case CMD_RESET_MODE:
            buf[7] = 0xFD;
        break;
        case CMD_ZERO_POSITION:
            buf[7] = 0xFE;
        break;
        case CMD_CLEAR_ERROR:
            buf[7] = 0xFB;
        break;
        default:
        return; /* 直接退出函数 */
    }
	HAL_CAN_AddTxMessage(hcan, &CAN_TxHeader, buf, &CAN_Tx_Malibox);	
}

//设置零点
void DM4310P_SetZeroPosition(CAN_HandleTypeDef * hcan,uint16_t ID)
{
	DM4310P_ControlCmd(hcan,CMD_ZERO_POSITION,ID);

}
//电机使能
void DM4310P_Enable(CAN_HandleTypeDef * hcan,uint16_t ID)
{
	DM4310P_ControlCmd(hcan,CMD_MOTOR_MODE,ID);
}
//电机失能
void DM4310P_Disable(CAN_HandleTypeDef * hcan,uint16_t ID)
{
	DM4310P_ControlCmd(hcan,CMD_RESET_MODE,ID);

}
//电机清除错误
void DM4310P_ClearError(CAN_HandleTypeDef * hcan,uint16_t ID)
{
	DM4310P_ControlCmd(hcan,CMD_CLEAR_ERROR,ID);

}
/**
  * @brief          DM4310P电机解包
  * @param[out]     Pack：指向DM4310P_Pack_t结构的指针，包含电机相关信息
  * @param[out]     data：指向包含反馈数据的数组指针
  * @param[in]      none
  * @retval         none
*/
void DM4310P_Conversion(DM4310P_Pack_t* Pack,uint8_t* data)
{
    Pack->ID    = data[0]&0x0F;
    Pack->Error = data[0]>>4;
	
	int p_int = (data[1]<<8)|data[2]; 
	int v_int = (data[3]<<4)|(data[4]>>4);
	int t_int = ((data[4]&0xF)<<8)|data[5];
	Pack->Tmos  = (float)(data[6]);
	Pack->Tcoil = (float)(data[7]);
	
	Pack->Pos = uint_to_float(p_int, P_MIN, P_MAX, 16); 
	Pack->Vel = uint_to_float(v_int, V_MIN, V_MAX, 12); 
	Pack->Tor = uint_to_float(t_int, T_MIN, T_MAX, 12); 
	
	if( Pack->msg_cnt<10)
	{
		Pack->msg_cnt++;
	}
	else
	{
		if( Pack->Pos-Pack->Pos_Last < -3.1415926f)
		{
			Pack->cnt++;
		}
		else if(Pack->Pos-Pack->Pos_Last > 3.1415926f)
		{
			Pack->cnt--;
		}	
	}
 	Pack->Pos_Last=Pack->Pos;
	if(Dial_Choose_Flag == 0 && Pack->ID == DIAL_MOTOR_MST_ID)
	{
		Pack->Pos_Total=Pack->Pos;
		Pack->cnt = 0;
	}
	else
	{
		Pack->Pos_Total=Pack->Pos + Pack->cnt*2*3.1415926f;
	}

}



