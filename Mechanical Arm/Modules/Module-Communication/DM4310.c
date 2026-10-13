/*******************************************************************************
                      版权所有 (C), 2024-NCUROBOT
 *******************************************************************************
  文 件 名   : jointMotor_control.c
  版 本 号   : V1.0
  作    者   : 胡俊杰
  生成日期   : 2024.9.20
  最近修改   : 
  功能描述   : 达妙DM-J4340P-2EC电机的控制函数(暂时只包含MIT模式,因为用不到位置和速度控制模式)
  函数列表   :  
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "DM4310.h"

/* 内部宏定义 ----------------------------------------------------------------*/
#define Limit_Range(x,min,max) ((x) < (max)? ((x) > (min)? (x):(min)):(max))//限幅

#define CMD_MOTOR_MODE      0x01
#define CMD_RESET_MODE      0x02
#define CMD_ZERO_POSITION   0x03
#define CMD_CLEAR_ERROR     0x04

//当使用不同的模式时，把CANID加上对应模式的值作为真正发送的ID
#define MIT_MODE 	0x000
#define POS_MODE	0x100
#define SPEED_MODE	0x200

#define P_MIN -3.1415926f
#define P_MAX 3.1415926f
#define V_MIN -30.0f
#define V_MAX 30.0f
#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 5.0f
#define T_MIN -10.0f
#define T_MAX 10.0f

/* 内部自定义数据类型的变量 --------------------------------------------------*/
DM4310_Pack_t Pitch3_Motor;
DM4310_Pack_t Roll1_Motor;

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
  * @brief		MIT模式下的电机控制函数
  * @param[out]	none
  * @param[in]: CANID:	    电机CAN ID，指定目标电机
  * @param[in]: pos:	位置给定值
  * @param[in]: vel:	速度给定值
  * @param[in]: kp:		位置比例系数
  * @param[in]: kd:		位置微分系数
  * @param[in]: tor:	转矩给定值
  * @retval		none	
  * @attention  可以粗略理解为电机最终输出力矩tor_out = tor + kp*(pos - pos_now) + kd*(vel - vel_now) 
				注意这里的参数输入的就直接是输出轴的参数,且只有在mode为ColsedLoop(闭环伺服控制)时，后5个参数才有作用
*/
void DM4310_MIT_Control(CAN_HandleTypeDef * hcan,uint16_t CANID, float pos, float vel, float kp, float kd, float tor)
{
	CAN_TxHeaderTypeDef  CAN_TxHeader;
	uint8_t DATA[8];
	
	CAN_TxHeader.StdId = CANID;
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

	/* 等待空闲邮箱，避免第4帧因邮箱满而发送失败 */
    uint32_t timeout = 1000;
    while (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0)
    {
        if (--timeout == 0) return;
    }
	
	HAL_CAN_AddTxMessage(hcan, &CAN_TxHeader, DATA, (uint32_t *)CAN_TX_MAILBOX0);	
	
}

///**
//  * @brief          DM4310电机力控
//  * @param[out]     none
//  * @param[in]      ID：电机ID Torque：扭矩
//  * @retval         none
//  * @attention      扭矩会被限制在MAX_DM4310_TORQUE内
//*/
//void DM4310_Torque_Control(CAN_HandleTypeDef * hcan,uint16_t ID,float Torque)
//{
//	DM4310_MIT_Control(hcan,ID,0.0f,0.0f,0.0f,0.0f,Torque);
//}

//CMD_MOTOR_MODE     控制电机(相当于使能)
//CMD_RESET_MODE     刷新模式（相当于失能）
//CMD_ZERO_POSITION  设置当前位置为零点
void DM4310_ControlCmd(CAN_HandleTypeDef * hcan,uint8_t cmd,uint16_t CANID)
{
	CAN_TxHeaderTypeDef  CAN_TxHeader;

	CAN_TxHeader.StdId = CANID;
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

	/* 等待空闲邮箱，避免第4帧因邮箱满而发送失败 */
    uint32_t timeout = 1000;
    while (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0)
    {
        if (--timeout == 0) return;
    }

	HAL_CAN_AddTxMessage(hcan, &CAN_TxHeader, buf, (uint32_t *)CAN_TX_MAILBOX0);	
}

// 设置零点（把当前输出轴位置设为零点）
void DM4310_SetZeroPosition(CAN_HandleTypeDef * hcan,uint16_t CANID)
{
	DM4310_ControlCmd(hcan,CMD_ZERO_POSITION,CANID);
}

//电机使能
void DM4310_Enable(CAN_HandleTypeDef * hcan,uint16_t CANID)
{
	DM4310_ControlCmd(hcan,CMD_MOTOR_MODE,CANID);
}

//电机失能
void DM4310_Disable(CAN_HandleTypeDef * hcan,uint16_t CANID)
{
	DM4310_ControlCmd(hcan,CMD_RESET_MODE,CANID);
}

//电机清除错误
void DM4310_ClearError(CAN_HandleTypeDef * hcan,uint16_t CANID)
{
	DM4310_ControlCmd(hcan,CMD_CLEAR_ERROR,CANID);
}

/**
  * @brief          DM4310电机解包
  * @param[out]     Pack：指向DM4310_Pack_t结构的指针，包含电机相关信息
  * @param[out]     data：指向包含反馈数据的数组指针
  * @param[in]      none
  * @retval         none
*/
void DM4310_Conversion(DM4310_Pack_t* Pack,uint8_t* data)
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
	
	if( Pack->Pos - Pack->Pos_Last < -3.1415926f)
	{
		Pack->cnt++;
	}
	else if(Pack->Pos - Pack->Pos_Last > 3.1415926f)
	{
		Pack->cnt--;
	}
	Pack->Pos_Total = Pack->Pos + Pack->cnt*2*3.1415926f;
	Pack->Pos_Last  = Pack->Pos;
	Pack->Vel_Last  = Pack->Vel;
}
