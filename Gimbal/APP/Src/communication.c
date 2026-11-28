/*******************************************************************************
  文 件 名   : auto_aim.c
  版 本 号   : V1.1
  作    者   : 
  生成日期   : 
  最近修改   : 视觉串口收发加 CRC16；自定义控制器角度 CAN 广播
  功能描述   : 解包与发包
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "communication.h"
#include "can_port.h"
#include "crc_check.h"
#include "usart.h"
#include "mode_manager.h"
#include "imu.h"
#include "bsp_usart.h"
#include "version.h"
#include <math.h>
#include <string.h>	//strchr/strstr：从 BUILD_VERSION 解析版本段
#include <stddef.h>	//NULL：板上靠 HAL 头间接带入，主机测试没有，显式包含

/* 内部宏定义 ----------------------------------------------------------------*/

/* 内部自定义数据类型的变量 --------------------------------------------------*/
Minipc_Tx_Struct minipc_tx; //发送给minipc的数据
Minipc_Rx_Struct minipc_rx; //接收来自minipc的数据
Referee_Data_t Referee_Data; //底盘转发的裁判系统摘要
/* 内部变量 ------------------------------------------------------------------*/
uint8_t Minipc_Rx_Buffer[MINIPC_RX_LEN];
uint32_t Minipc_Rx_Ok_Cnt;			//CRC 通过的帧数
uint32_t Minipc_Rx_Err_Cnt;			//校验失败的帧数
volatile uint32_t Minipc_Rx_Time;	//最近一次解包成功的时间

/* 四条广播的分频计数器。放文件作用域而不是函数内 static，是为了能被
 * Gimbal_Communication_Cnt_Reset() 归零 —— 主机测试要按下发帧数做精确断言，
 * 函数内 static 的相位会从上一个用例带过来。 */
static uint8_t Minipc_Tx_Cnt;
static uint8_t Remote_Tx_Cnt;
static uint8_t Custom_Tx_Cnt;
static uint8_t UIData_Tx_Cnt;
static uint16_t Version_Tx_Cnt;	//0x150 分频 500 超出 uint8_t，用 uint16_t

/* 内部函数原型声明 ----------------------------------------------------------*/
static int16_t Arm_Angle_Pack(float angle_rad);

/* 函数主体部分 --------------------------------------------------------------*/
/**
  * @brief		四条广播的分频计数归零
  * @attention  只在测试或人工重同步时调用；运行期归零最多让某一帧晚发一个分频周期。
*/
void Gimbal_Communication_Cnt_Reset(void)
{
	Minipc_Tx_Cnt = 0;
	Remote_Tx_Cnt = 0;
	Custom_Tx_Cnt = 0;
	UIData_Tx_Cnt = 0;
	Version_Tx_Cnt = 0;
}

/**
  * @brief		视觉数据解包-uart
  * @param[out]	buff：接收数组
  * @param[in]	len：本次收到的字节数，必须等于 MINIPC_RX_LEN
  * @retval		VISION_OK 解包成功；VISION_ERROR 校验不通过
  * @attention  校验不过直接返回，minipc_rx 保持上一帧有效值。
*/
uint8_t Gimbal_MiniPC_Data_Get(uint8_t *buff, uint16_t len)
{
	uint16_t crc_recv;
	uint16_t crc_calc;

	if((buff == NULL) || (len != MINIPC_RX_LEN))
	{
		Minipc_Rx_Err_Cnt++;
		return VISION_ERROR;
	}
	if((buff[0] != MINIPC_FRAME_HEAD) || (buff[MINIPC_RX_LEN - 1] != MINIPC_FRAME_TAIL))
	{
		Minipc_Rx_Err_Cnt++;
		return VISION_ERROR;
	}
	/* CRC16 低字节在前，覆盖 [0 .. MINIPC_RX_CRC_LEN-1] */
	crc_recv = (uint16_t)(buff[MINIPC_RX_CRC_LEN] | ((uint16_t)buff[MINIPC_RX_CRC_LEN + 1] << 8));
	crc_calc = Get_CRC16_Check_Sum(buff, MINIPC_RX_CRC_LEN, MINIPC_CRC16_INIT);
	if(crc_recv != crc_calc)
	{
		Minipc_Rx_Err_Cnt++;
		return VISION_ERROR;
	}

	/* 全部校验过了才动 minipc_rx */
	minipc_rx.frame_header			 =  buff[0];
	minipc_rx.frame_tail 			 =  buff[MINIPC_RX_LEN - 1];
	minipc_rx.crc16					 =  crc_recv;
	minipc_rx.yaw_vision_angle		 =  (int16_t)(buff[3] << 8 | buff[2])/1000.0f;
	minipc_rx.pitch_vision_angle	 =  (int16_t)(buff[5] << 8 | buff[4])/1000.0f;
	minipc_rx.roll_vision_angle		 =  (int16_t)(buff[7] << 8 | buff[6])/1000.0f;
	minipc_rx.fire_status			 =	buff[8];
	minipc_rx.rotate_flag			 =	buff[9];
	minipc_rx.aimcenter_flag		 = 	buff[10];
	minipc_rx.direction				 =  buff[11]; 
	minipc_rx.num					 =  buff[12]; 
	//视觉发过来的数据有时候会出现没识别到东西然后发过来角度都是零，但是发过来识别标志位仍然还是1的问题，视觉那边不去处理这个问题旧那就只好电控这边处理
	if(buff[3]==0 && buff[2]==0 && buff[5]==0 && buff[4]==0)
		minipc_rx.state_flag = 0;
	else
		minipc_rx.state_flag = buff[1];

	Minipc_Rx_Ok_Cnt++;
	Minipc_Rx_Time = HAL_GetTick();
	return VISION_OK;
}

/**
  * @brief		视觉数据发送-uart
  * @attention  CRC16 覆盖 frame_header..aim_status，必须最后算。
*/
void Gimbal_MiniPC_Data_Send(void)
{
	//控制周期 2ms，÷4 → 8ms/125Hz；一帧 11 字节约 0.96ms，占用约 12% 带宽
	if(++Minipc_Tx_Cnt < MINIPC_TX_DIV) return;
	Minipc_Tx_Cnt = 0;

	int16_t pitch_radian = IMU.pitch  * 1000;
	int16_t yaw_radian   = IMU.yaw * 1000;
	
	minipc_tx.frame_header  = MINIPC_TX_HEAD;
	minipc_tx.mode		    = 0;
	// minipc_tx.shoot_speed	= Referee_Data.shooter_initial_speed*10;
	minipc_tx.cmd1 			= pitch_radian >> 8;
	minipc_tx.cmd2 		    = pitch_radian;
	minipc_tx.cmd3			= yaw_radian >> 8;
	minipc_tx.cmd4 		    = yaw_radian;
	minipc_tx.aim_status    = 0;		//视觉侧暂不用，固定 0
	if(Gimbal_Mode_Get()==AUTO_AIM_ARMOR_MODE)//自瞄模式（打装甲板）
		minipc_tx.mode = 2;
	minipc_tx.crc16 		= (uint16_t)Get_CRC16_Check_Sum((uint8_t *)&minipc_tx, MINIPC_TX_CRC_LEN, MINIPC_CRC16_INIT);
	minipc_tx.frame_tail    = MINIPC_TX_TAIL;
	//通过串口发送数据给minipc
	HAL_UART_Transmit_DMA(&MINIPC_HUART,(uint8_t *)&minipc_tx,sizeof(minipc_tx));
}

/**
  * @brief		汇总云台侧链路在线状态，供 0x110 第 7 字节广播
  * @retval		状态位图，见 GIMBAL_FLAG_*
  * @attention  IMU 一位只看温度是否落在 0~80℃，不是芯片级自检。
*/
static uint8_t Gimbal_Status_Flags_Get(void)
{
	uint32_t now = HAL_GetTick();
	uint8_t  flags = 0;

	if((now - Remote_Update_Time) < REMOTE_ONLINE_HOLD_MS)
		flags |= GIMBAL_FLAG_REMOTE_ONLINE;

	if((IMU.temperate > 0.0f) && (IMU.temperate < 80.0f))
		flags |= GIMBAL_FLAG_IMU_OK;

	if((now - Minipc_Rx_Time) < VISION_ONLINE_HOLD_MS)
		flags |= GIMBAL_FLAG_VISION_ONLINE;

	if((now - VT13_Rx_Time) < VT13_ONLINE_HOLD_MS)
		flags |= GIMBAL_FLAG_VT13_ONLINE;

	return flags;
}

/**
  * @brief		广播遥控器数据-can
  * @attention  每 2ms 调用一次，内部按 REMOTE_TX_DIV 分频，实际 10ms/帧。
*/
void Gimbal_Remote_Data_Send(void)
{
	uint8_t CAN_TX_DATA[8];

	if(++Remote_Tx_Cnt < REMOTE_TX_DIV) return;	//分频发送，见 REMOTE_TX_DIV
	Remote_Tx_Cnt = 0;

	CAN_TX_DATA[0] = Remote_Pack.key.v >> 8;
	CAN_TX_DATA[1] = Remote_Pack.key.v;
	CAN_TX_DATA[2] = Remote_Pack.rc.ch2 >> 8;
	CAN_TX_DATA[3] = Remote_Pack.rc.ch2;
	CAN_TX_DATA[4] = Remote_Pack.rc.ch3 >> 8;
	CAN_TX_DATA[5] = Remote_Pack.rc.ch3;
	CAN_TX_DATA[6] = (Remote_Pack.rc.mode_selection & 0x0F) | ((Remote_Pack.rc.switch_toggle & 0x0F) << 4);	// 新遥控
	// CAN_TX_DATA[6] = (Remote_Pack.rc.s1 & 0x0F) | ((Remote_Pack.rc.s2 & 0x0F) << 4);	// 旧遥控
	CAN_TX_DATA[7] = Gimbal_Status_Flags_Get();	//链路在线位图

	//统一走发送队列，避免与CAN2 TX完成中断抢邮箱；入队失败已由 CAN_Tx_Drop_Cnt 记录
	(void)RM_Bus_Send(&COMMUNICATION_HCAN, REMOTE_DATA_ID, CAN_TX_DATA);	
}

/**
  * @brief		角度压成 10 位定点数，单位 0.01rad，饱和到 [-512, 511]
*/
static int16_t Arm_Angle_Pack(float angle_rad)
{
	float scaled = roundf(angle_rad * ARM_ANGLE_TX_SCALE);

	if(scaled > (float)ARM_ANGLE_TX_MAX) return ARM_ANGLE_TX_MAX;
	if(scaled < (float)ARM_ANGLE_TX_MIN) return ARM_ANGLE_TX_MIN;
	return (int16_t)scaled;
}

/**
  * @brief		广播自定义控制器数据-can（0x140）
  * @attention  angle[0..5] 压进一帧，格式见头文件。
  *             每 2ms 调用一次，内部按 CUSTOM_TX_DIV 分频，实际 10ms/帧。
*/
void Gimbal_Custom_Data_Send(void)
{
	uint8_t CAN_TX_DATA[8];
	uint64_t bit_stream = 0;
	uint8_t i;

	if(++Custom_Tx_Cnt < CUSTOM_TX_DIV) return;	//分频发送，见 CUSTOM_TX_DIV
	Custom_Tx_Cnt = 0;

	for(i = 0; i < ARM_ANGLE_TX_NUM; i++)
	{
		/* 直接按下标取：Remote_Pack_t 是 packed 结构，取成员地址会触发未对齐访问告警 */
		int16_t packed = Arm_Angle_Pack(Remote_Pack.arm_angle.angle[i]);

		bit_stream |= (uint64_t)((uint16_t)packed & ARM_ANGLE_TX_MASK) << (ARM_ANGLE_TX_BITS * i);
	}
	for(i = 0; i < 8; i++)
		CAN_TX_DATA[i] = (uint8_t)(bit_stream >> (8 * i));	//小端拆字节

	//统一走发送队列，避免与CAN2 TX完成中断抢邮箱；入队失败已由 CAN_Tx_Drop_Cnt 记录
	(void)RM_Bus_Send(&COMMUNICATION_HCAN, CUSTOM_DATA_ID, CAN_TX_DATA);
}

/**
  * @brief		广播云台发射信息-can
  * @param[in]	云台模式：gimbal_mode，摩擦轮开启标志位：fri_flag, 摩擦轮速度： fri_speed，视觉识别标志位： autoaim_status					
*/
void Gimbal_UI_Data_Send(uint8_t gimbal_mode ,uint8_t fri_flag, uint16_t fri_speed, uint8_t autoaim_recog_status ,uint8_t autoaim_fire_status,uint16_t bullet_num )
{
	uint8_t CAN_TX_DATA[8];
	if(++UIData_Tx_Cnt < UIDATA_TX_DIV) return;	//分频发送，见 UIDATA_TX_DIV
	UIData_Tx_Cnt = 0;

	CAN_TX_DATA[0] = gimbal_mode;
	CAN_TX_DATA[1] = fri_flag;
	CAN_TX_DATA[2] = fri_speed>>8;
	CAN_TX_DATA[3] = fri_speed;
	CAN_TX_DATA[4] = autoaim_recog_status;
	CAN_TX_DATA[5] = autoaim_fire_status;
	CAN_TX_DATA[6] = bullet_num>>8;
	CAN_TX_DATA[7] = bullet_num;

	//统一走发送队列，避免与CAN2 TX完成中断抢邮箱；入队失败已由 CAN_Tx_Drop_Cnt 记录
	(void)RM_Bus_Send(&COMMUNICATION_HCAN, UI_DATA_ID, CAN_TX_DATA);
}	

/**
  * @brief		广播云台固件版本号-can（0x150，低频 1Hz）
  * @attention  8 字节机读编码，格式见 communication.h「版本号 CAN 帧格式」。
  *             版本段从 BUILD_VERSION（git describe，形如 v0.1.1-3-gdc93531）解析：
  *             去首字符 'v' 后按 '.' 切三段，遇 '-' 或数字结束即停，缺省补 0。
  *             每 2ms 调用一次，内部按 VERSION_TX_DIV 分频，实际 1Hz。
  *             发送入队失败统一由 CAN_Tx_Drop_Cnt 记录，不阻塞控制周期。
*/
void Gimbal_Version_Data_Send(void)
{
	uint8_t CAN_TX_DATA[8];
	const char *ver = BUILD_VERSION;	//如 "v0.1.1-3-gdc93531"，最坏 "unknown"
	const char *sha = BUILD_GIT_SHA8;	//8 位短 SHA，如 "dc93531a"
	const char *p;
	unsigned v[3] = {0, 0, 0};
	unsigned i;
	size_t n;

	if(++Version_Tx_Cnt < VERSION_TX_DIV) return;	//分频发送，见 VERSION_TX_DIV
	Version_Tx_Cnt = 0;

	/* --- 解析 major/minor/patch：跳过 'v'，按 '.' 切三段，遇非数字或结束停止 --- */
	p = ver;
	if(*p == 'v' || *p == 'V') p++;
	for(i = 0; i < 3; i++)
	{
		while(*p >= '0' && *p <= '9')
		{
			v[i] = v[i] * 10u + (unsigned)(*p - '0');
			p++;
		}
		if(*p == '.') p++;	//进入下一段
		else break;			//'-'(提交计数)、'g'(SHA)、'\0'、或异常 → 结束
	}

	/* --- 取短 SHA 前 4 字节（ASCII，高位在前）；不足 4 位补 0 占位 --- */
	for(i = 0; i < 4; i++)
	{
		if(sha[i] != '\0')
			CAN_TX_DATA[3 + i] = (uint8_t)sha[i];
		else
			CAN_TX_DATA[3 + i] = '0';
	}

	/* --- 判 dirty：git describe 对未提交改动会追加 -dirty --- */
	n = strlen(BUILD_VERSION);
	CAN_TX_DATA[7] = (n >= 6 && strcmp(BUILD_VERSION + n - 6, "-dirty") == 0) ? 1u : 0u;

	CAN_TX_DATA[0] = (uint8_t)v[0];
	CAN_TX_DATA[1] = (uint8_t)v[1];
	CAN_TX_DATA[2] = (uint8_t)v[2];

	//统一走发送队列，避免与CAN2 TX完成中断抢邮箱；入队失败已由 CAN_Tx_Drop_Cnt 记录
	(void)RM_Bus_Send(&COMMUNICATION_HCAN, VERSION_DATA_ID, CAN_TX_DATA);
}

/**
  * @brief      接收底盘转发的裁判系统摘要-can（0x130）
  * @param[in]  Data：8 字节，多字节字段高字节在前，排布见底盘 Chassis_Referee_Data_Send()
  * @attention  冷却值本侧只有一字节，底盘已饱和到 255 再发，这里高字节恒为 0。
*/
void Referee_Data_Conversion(uint8_t * Data)
{
	Referee_Data.shooter_initial_speed_last = Referee_Data.shooter_initial_speed;
	Referee_Data.level						 = Data[0];
	Referee_Data.shooter_barrel_cooling_val	 = (Data[1] << 8) + Data[2];
	Referee_Data.shooter_heat_limit			 = (Data[3] << 8) + Data[4];
	Referee_Data.shooter_heat				 = (Data[5] << 8) + Data[6];
	Referee_Data.shooter_initial_speed		 = Data[7] / 10.0f;
}
