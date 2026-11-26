/*******************************************************************************
  文 件 名   : communication.c
  版 本 号   : V1.0
  生成日期   : 2026.11.27
  最近修改   :
  功能描述   : 机械臂与云台的板间通信（FDCAN3），接收云台广播的遥控数据与关节目标角
  函数列表   : 1) Manipulator_Remote_Data_Get  接收遥控数据  0x110
              2) Manipulator_Arm_Angle_Get    接收关节目标角 0x140
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "communication.h"
#include "bsp_usart.h"		//Remote_Pack
#include <stddef.h>			//NULL：板上靠 HAL 头间接带入，主机测试没有，显式包含

/* 内部宏定义 ----------------------------------------------------------------*/
/* 摇杆中值与死区：和云台侧 DR16/VT13 解包保持一致，摇杆回中时会在 1024 附近偏几个数 */
#define RC_MIDDLE       1024
#define RC_DEAD_ZONE    5
#define RC_HALF_RANGE   660.0f		//(1684-364)/2，把 364~1684 归一化到 -1~1

/* 内部变量 ------------------------------------------------------------------*/
uint8_t           Gimbal_Status_Flags;	//云台 0x110 第 7 字节的在线状态位图
volatile uint32_t Gimbal_Rx_Time;		//最近一次收到云台广播的时间
uint32_t          Gimbal_Rx_Ok_Cnt;		//成功解析的云台帧数

/* 函数主体部分 --------------------------------------------------------------*/
/**
  * @brief		接收云台广播的遥控数据（0x110）
  * @param[in]	data：CAN 收到的 8 字节，多字节字段高字节在前
  *               [0..1] 键盘位图 key.v   [2..3] ch2   [4..5] ch3
  *               [6] 低 4 位 mode_selection，高 4 位 switch_toggle   [7] 链路位图
  * @attention  直接写本板 Remote_Pack，上层代码不必区分数据来自云台 0x110 还是调试用的
  *             huart7 VT13 兼容链路。只写 key.v 不拆 press_*：0x110 只带位图，再拆会和
  *             本板解包结果混用，所以按键判断统一用 key.v & KEY_PRESSED_OFFSET_*。
*/
void Manipulator_Remote_Data_Get(uint8_t *data)
{
	int16_t ch2;
	int16_t ch3;

	if(data == NULL) return;

	Remote_Pack.key.v = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);

	ch2 = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
	ch3 = (int16_t)(((uint16_t)data[4] << 8) | data[5]);

	if((ch2 - RC_MIDDLE < RC_DEAD_ZONE) && (ch2 - RC_MIDDLE > -RC_DEAD_ZONE))
		ch2 = RC_MIDDLE;
	if((ch3 - RC_MIDDLE < RC_DEAD_ZONE) && (ch3 - RC_MIDDLE > -RC_DEAD_ZONE))
		ch3 = RC_MIDDLE;

	Remote_Pack.rc.ch2     = ch2;
	Remote_Pack.rc.ch3     = ch3;
	Remote_Pack.rc.std_ch2 = (ch2 - RC_MIDDLE) / RC_HALF_RANGE;
	Remote_Pack.rc.std_ch3 = (ch3 - RC_MIDDLE) / RC_HALF_RANGE;

	Remote_Pack.rc.mode_selection = (uint8_t)(data[6] & 0x0F);
	Remote_Pack.rc.switch_toggle  = (uint8_t)((data[6] >> 4) & 0x0F);

	Gimbal_Status_Flags = data[7];

	/* 这里刻意不刷新 Remote_Update_Time：那个时间戳只服务于 Remote_Input_Scale，
	   而 scale 乘的是本板 Esp32_Pack（见 motor_config.c 的 HandleMode_Target_Set）。
	   若让 0x110 也去刷新它，手柄断流时只要云台还在发帧，scale 就不衰减，
	   机械臂会按最后一帧摇杆一直跑 —— 正是衰减机制要防的事。云台链路用 Gimbal_Rx_Time 单独记。 */
	Gimbal_Rx_Time = HAL_GetTick();
	Gimbal_Rx_Ok_Cnt++;
}

/**
  * @brief		接收云台广播的关节目标角（0x140）
  * @param[in]	data：CAN 收到的 8 字节，6 个 10 位补码角度的小端位流
  * @attention  只写 angle[0..5]；angle[6]（clamp）不走这条帧，保持原值不动。
  *             10 位补码需自行做符号扩展：raw & 0x200 则为负，减 0x400。
*/
void Manipulator_Arm_Angle_Get(uint8_t *data)
{
	uint64_t bit_stream = 0;
	uint8_t  i;

	if(data == NULL) return;

	for(i = 0; i < 8; i++)
		bit_stream |= (uint64_t)data[i] << (8 * i);	//小端拼回位流

	for(i = 0; i < ARM_ANGLE_RX_NUM; i++)
	{
		int16_t raw = (int16_t)((bit_stream >> (ARM_ANGLE_RX_BITS * i)) & ARM_ANGLE_RX_MASK);

		if((raw & ARM_ANGLE_RX_SIGN) != 0)		//10 位补码符号扩展
			raw = (int16_t)(raw - 0x400);

		Remote_Pack.arm_angle.angle[i] = (float)raw / ARM_ANGLE_RX_SCALE;
	}

	Remote_Pack.arm_angle.cnt++;	//链路存活计数
	Gimbal_Rx_Time = HAL_GetTick();
	Gimbal_Rx_Ok_Cnt++;
}
