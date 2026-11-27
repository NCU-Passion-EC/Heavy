/*******************************************************************************
  文 件 名   : communication.c
  版 本 号   : V1.1
  作    者   : 
  生成日期   : 2026-11-27
  最近修改   : 裁判系统数据改用公共仓 rm_referee_protocol，不再自建结构体
  功能描述   : 底盘与云台的板间通信（CAN）
  函数列表   :
              1) Chassis_Comm_Init            初始化（裁判系统解析上下文）
              2) Chassis_Referee_Data_Update  喂裁判系统串口数据
              3) Chassis_Remote_Data_Get      接收云台广播的遥控数据   0x110
              4) Chassis_Gimbal_Info_Get      接收云台广播的发射状态   0x120
              5) Chassis_Referee_Data_Send    发送裁判系统摘要给云台   0x130
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "communication.h"
#include "can_port.h"
#include "bsp_usart.h"		//Remote_Pack / Remote_Update_Time
#include "remote_data.h"	//KEY_PRESSED_OFFSET_*、Remote_Pack_t
#include <stddef.h>			//NULL：板上靠 HAL 头间接带入，主机测试没有，显式包含

/* 内部宏定义 ----------------------------------------------------------------*/
/* 摇杆中值死区：与 rm-common 里 DR16_Conversion 的处理保持一致，
   摇杆回中时可能会在 1024 附近偏几个数 */
#define RC_MIDDLE       1024
#define RC_DEAD_ZONE    5
#define RC_HALF_RANGE   660.0f		//(1684-364)/2，把 364~1684 归一化到 -1~1

/* 0x130 里冷却值只留一字节（云台侧 Referee_Data_t 该字段是 uint8_t），
   超了就饱和，别让高位被截断后变成另一个数 */
#define COOLING_MAX     255U

/* 内部自定义数据类型的变量 --------------------------------------------------*/

/* 内部变量 ------------------------------------------------------------------*/
RM_Referee_Ctx_t  Referee_Ctx;		//裁判系统解析上下文 + 全量数据快照
Gimbal_Info_t     Gimbal_Info;
uint8_t           Gimbal_Status_Flags;	//云台 0x110 第 7 字节的在线状态位图
volatile uint32_t Gimbal_Rx_Time;	//最近一次收到云台广播的时间
uint32_t          Gimbal_Rx_Ok_Cnt;	//成功解析的云台帧数

static uint8_t Referee_Tx_Cnt;

/* 内部函数原型声明 ----------------------------------------------------------*/

/* 函数主体部分 --------------------------------------------------------------*/
/**
  * @brief		板间通信初始化
  * @attention  只清零裁判系统解析上下文，放在 BSP_CAN_Init / BSP_USART_Init 之后调一次。
*/
void Chassis_Comm_Init(void)
{
	RM_Referee_Ctx_Init(&Referee_Ctx);
}

/**
  * @brief		喂一段裁判系统串口数据
  * @param[in]	data：本次收到的字节串；len：本次实际收到的字节数
  * @attention  拼帧、CRC 校验、命令码分发、写快照全在 RM_Referee_Ctx_Push() 里，本函数不解析。
  *             可以喂半帧或几帧，解析器自己拼；串口回调里传 Size，不要传缓冲长度。
*/
void Chassis_Referee_Data_Update(const uint8_t *data, uint16_t len)
{
	if((data == NULL) || (len == 0U)) return;

	(void)RM_Referee_Ctx_Push(&Referee_Ctx, data, len, HAL_GetTick());
}

/**
  * @brief		接收云台广播的遥控数据（0x110）
  * @param[in]	data：CAN 收到的 8 字节，多字节字段高字节在前
  *               [0..1] 键盘位图 key.v   [2..3] ch2   [4..5] ch3
  *               [6] 低 4 位 mode_selection，高 4 位 switch_toggle   [7] 链路位图
  * @attention  直接写本板 Remote_Pack，底盘其它代码无需区分数据来自 DR16 还是云台。
  *             只写 key.v 不拆 press_*：0x110 只带位图，再拆会和本板 DR16 的标志位混用。
*/
void Chassis_Remote_Data_Get(uint8_t *data)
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

	/* 只有云台明确报告遥控在线才刷新计时：云台自己丢了遥控时停止计时，
	   Remote_Input_Scale 80ms 后衰减、500ms 后进 STOP。本板 DR16 独立刷新，二者是"或"。 */
	if((Gimbal_Status_Flags & GIMBAL_FLAG_REMOTE_ONLINE) != 0U)
	{
		Remote_Update_Time = HAL_GetTick();
	}

	Gimbal_Rx_Time = HAL_GetTick();
	Gimbal_Rx_Ok_Cnt++;
}

/**
  * @brief		接收云台广播的发射状态（0x120）
  * @param[in]	data：CAN 收到的 8 字节，多字节字段高字节在前
  *               [0] 模式  [1] 摩擦轮开启  [2..3] 摩擦轮转速
  *               [4] 视觉识别  [5] 视觉开火  [6..7] 剩余弹量
  * @attention  底盘不参与发射，这些量用于调试观察和 UI 联动。
*/
void Chassis_Gimbal_Info_Get(uint8_t *data)
{
	if(data == NULL) return;

	Gimbal_Info.gimbal_mode    = data[0];
	Gimbal_Info.friction_on    = data[1];
	Gimbal_Info.friction_speed = (uint16_t)(((uint16_t)data[2] << 8) | data[3]);
	Gimbal_Info.autoaim_recog  = data[4];
	Gimbal_Info.autoaim_fire   = data[5];
	Gimbal_Info.bullet_num     = (uint16_t)(((uint16_t)data[6] << 8) | data[7]);

	Gimbal_Rx_Time = HAL_GetTick();
	Gimbal_Rx_Ok_Cnt++;
}

/**
  * @brief		把裁判系统摘要发给云台（0x130）
  * @attention  云台侧收包在 Referee_Data_Conversion()，多字节字段高字节在前：
  *               [0] 等级  [1..2] 冷却值  [3..4] 热量上限
  *               [5..6] 当前热量  [7] 弹速 ×10
  *             数据全部来自 Referee_Ctx 快照，本函数只搬运；没收到过命令时字段为 0。
  *             云台侧是定长结构装不下更多字段，要扩得两边一起改。
*/
void Chassis_Referee_Data_Send(void)
{
	uint8_t  CAN_TX_DATA[8];
	uint16_t cooling;
	uint16_t heat_limit;
	uint16_t heat;
	uint16_t speed_x10;

	if(++Referee_Tx_Cnt < REFEREE_TX_DIV) return;
	Referee_Tx_Cnt = 0;

	/* 取快照里最新一帧的值；uint16 直接搬运，float 弹速压成 0.1 m/s 的整数 */
	cooling    = Referee_Ctx.ref.robot_status.shooter_barrel_cooling_value;
	heat_limit = Referee_Ctx.ref.robot_status.shooter_barrel_heat_limit;
	heat       = Referee_Ctx.ref.power_heat_data.shooter_17mm_barrel_heat;
	speed_x10  = (uint16_t)(Referee_Ctx.ref.shoot_data.initial_speed * 10.0f + 0.5f);

	if(cooling > COOLING_MAX) cooling = COOLING_MAX;		//云台侧该字段只有一字节
	if(speed_x10 > 255U)      speed_x10 = 255U;				//一字节装不下就饱和，别回绕成 0

	CAN_TX_DATA[0] = Referee_Ctx.ref.robot_status.robot_level;
	CAN_TX_DATA[1] = (uint8_t)(cooling >> 8);
	CAN_TX_DATA[2] = (uint8_t)(cooling & 0x00FF);
	CAN_TX_DATA[3] = (uint8_t)(heat_limit >> 8);
	CAN_TX_DATA[4] = (uint8_t)(heat_limit & 0x00FF);
	CAN_TX_DATA[5] = (uint8_t)(heat >> 8);
	CAN_TX_DATA[6] = (uint8_t)(heat & 0x00FF);
	CAN_TX_DATA[7] = (uint8_t)speed_x10;

	//统一走发送队列，避免与CAN2 TX完成中断抢邮箱；入队失败已由 CAN_Tx_Drop_Cnt 记录
	(void)RM_Bus_Send(&COMMUNICATION_HCAN, REFEREE_DATA_ID, CAN_TX_DATA);
}
