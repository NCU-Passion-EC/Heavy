/*******************************************************************************
  文 件 名   : communication.h
  版 本 号   : V1.1
  作    者   : 
  生成日期   : 
  最近修改   : 视觉串口收发加 CRC16 校验；自定义控制器关节角度 CAN 广播
  功能描述   : 解包与发包
*******************************************************************************/
#ifndef __COMMUNICATION_H
#define __COMMUNICATION_H
/* 包含头文件 ---------------------------------------------------------------*/
#include <stdint.h>
#include "usbd_cdc_if.h"
#include "can.h"
/* 本模块向外部提供的宏定义 -------------------------------------------------*/
#define MINIPC_HUART  huart6   
#define COMMUNICATION_HCAN  hcan2     //用于板间通信的CAN 

#define VISION_RX_BUFFER_SIZE  24 	//接收视觉数据时提供的数组大小

#define VISION_OK  		2
#define VISION_BLOCK 	1
#define VISION_ERROR 	0

#define REMOTE_DATA_ID  		0x110
#define UI_DATA_ID	 			0x120
#define	REFEREE_DATA_ID 		0x130
#define CUSTOM_DATA_ID			0x140	//自定义控制器 6 个关节角度（10bit × 6 压在一帧里）
#define VERSION_DATA_ID			0x150	//云台固件版本号广播（低频，供板间总线各节点识别版本）

/* 三条广播的发送分频：控制周期 2ms，÷5 得 10ms 一帧（100Hz）。
   源头 0x0311 上限 75Hz、底盘模式任务 100Hz，再快只是白占总线。
   视觉链路是独占串口，÷4 得 8ms 一帧（125Hz）就够。
   版本帧只需定位"烧的是哪次提交"，1Hz 足够：2ms × 500 = 1000ms。 */
#define REMOTE_TX_DIV			5		//0x110 分频
#define CUSTOM_TX_DIV			5		//0x140 分频
#define MINIPC_TX_DIV			4		//串口视觉帧分频
#define UIDATA_TX_DIV			5		//0x120 分频
#define VERSION_TX_DIV			500		//0x150 分频：2ms × 500 = 1Hz

/* ------------------------- 版本号 CAN 帧格式（0x150） -----------------------
 * 8 字节机读编码，供板间总线上的底盘/机械臂/上位机识别云台固件版本：
 *   [0] major  [1] minor  [2] patch      —— 语义化版本三段，来自 git describe 的 tag 部分
 *   [3..6] short_sha[4]（ASCII，高位在前）—— BUILD_GIT_SHA8 前 4 字节，足以在同一仓库内定位提交
 *   [7] dirty  —— 1=工作区有未提交改动（-dirty 构建），0=干净构建
 * 例：tag v0.1.1、SHA8 前 4 字节 "dc93"、干净构建 → [0]=0 [1]=1 [2]=1 [3..6]="dc93" [7]=0
 * 完整版本号（含提交计数与 8 位 SHA）可由 BUILD_VERSION 直接读，见 version.h。
 * -------------------------------------------------------------------------*/

/* -------- 0x110 第 7 字节：云台侧链路在线位图（底盘侧同名宏必须一致） -------- */
#define GIMBAL_FLAG_REMOTE_ONLINE   (1U << 0)	//遥控在线（DR16 或 VT13 任一有帧）
#define GIMBAL_FLAG_IMU_OK          (1U << 1)	//IMU 读数正常
#define GIMBAL_FLAG_VISION_ONLINE   (1U << 2)	//视觉串口有帧
#define GIMBAL_FLAG_VT13_ONLINE     (1U << 3)	//图传链路有数据（含 0x0311）
#define GIMBAL_FLAG_RESERVED_MASK   0xF0U		//高 4 位保留
#define VISION_ONLINE_HOLD_MS       100     //视觉在线判据，ms

/* ------------------------- 视觉串口帧格式（含 CRC16） -----------------------
 * CRC16 用公共仓 crc_check.c：poly 0x1021 反射、init 0xFFFF、无最终异或
 * （CRC-16/MCRF4XX，check 0x6F91），结果低字节在前。
 *
 * 视觉 -> 云台（MINIPC_RX_LEN）
 *   [0] 0xAA  [1] state_flag
 *   [2..3] yaw / [4..5] pitch / [6..7] roll：int16 小端，/1000 rad
 *   [8] fire  [9] rotate  [10] aimcenter  [11] direction  [12] num
 *   [13..14] CRC16（覆盖 [0..12]，低字节在前）  [15] 0xBB
 *
 * 云台 -> 视觉（MINIPC_TX_LEN）
 *   [0] 0xFF  [1] mode（0 普通 / 2 自瞄）  [2] shoot_speed
 *   [3..4] pitch / [5..6] yaw：int16 大端，/1000 rad
 *   [7] aim_status  [8..9] CRC16（覆盖 [0..7]）  [10] 0xFE
 * 帧头帧尾只管分帧，能否使用完全由 CRC16 决定。
 * -------------------------------------------------------------------------*/
#define MINIPC_FRAME_HEAD   0xAA
#define MINIPC_FRAME_TAIL   0xBB
#define MINIPC_RX_LEN       16                      //接收帧总长（含帧头帧尾与 CRC16）
#define MINIPC_RX_CRC_LEN   (MINIPC_RX_LEN - 3)     //参与 CRC16 的字节数：帧头 + 数据段，不含 CRC 与帧尾

#define MINIPC_TX_HEAD      0xFF
#define MINIPC_TX_TAIL      0xFE
#define MINIPC_TX_LEN       11                      //发送帧总长（含帧头帧尾与 CRC16）
#define MINIPC_TX_CRC_LEN   (MINIPC_TX_LEN - 3)     //参与 CRC16 的字节数：帧头 + 数据段

#define MINIPC_CRC16_INIT   0xFFFF                  //与 crc_check.c 内部初值保持一致

/* ------------------------ 自定义控制器角度 CAN 广播格式 ---------------------
 * angle[0..5] 各压成 10 位补码定点数，一帧 8 字节装 6 个。
 * 单位 0.01 rad（=保留两位小数），范围 -512~+511 即 -5.12~+5.11 rad。
 * 按 64 位小端位流：第 i 个占 bit[10i..10i+9]，bit[60..63] 置 0。
 * 接收侧需自行做 10 位符号扩展：raw = (acc>>10i)&0x3FF; if(raw&0x200) raw-=0x400;
 * -------------------------------------------------------------------------*/
#define ARM_ANGLE_TX_NUM        6       //实际广播的关节角度个数（angle[0..5]）
#define ARM_ANGLE_TX_BITS       10      //每个角度占的位数
#define ARM_ANGLE_TX_MASK       0x03FF  //10 位掩码
#define ARM_ANGLE_TX_SCALE      100.0f  //0.01 rad / LSB，等价于保留两位小数
#define ARM_ANGLE_TX_MAX        511     //10 位补码上限，+5.11 rad
#define ARM_ANGLE_TX_MIN        (-512)  //10 位补码下限，-5.12 rad

/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/
typedef struct
{
	uint8_t 		frame_header; 		    //帧头0xAA
	uint8_t 		state_flag;     		//当前状态：【0 未瞄准目标 】【 1识别到目标】
	uint8_t 		frame_tail; 	  	    //帧尾0xBB
	uint8_t			vision_block_flag;		//视觉卡死标志
	uint8_t			Identification_status;	//视觉识别状态
	
	uint8_t			fire_status;            //开火许可
	uint8_t 		rotate_flag;            //小陀螺
	uint8_t  		aimcenter_flag;         //打中心标志位（一般不用管）
	uint8_t         direction;              //方向（一般不用管）
	uint8_t 		num;
	uint16_t		crc16;					//帧内 CRC16（低字节在前），只在解包成功时才有意义
	
	float 			yaw_vision_angle;       //yaw
	float			pitch_vision_angle;     //pitch
	float			roll_vision_angle;      //roll（一般云台用的是二轴的，没有roll，故这个变量基本都是0，一般不用管）
	
}Minipc_Rx_Struct;

typedef struct {
	uint8_t 		frame_header; 		  		//帧头0xFF
	uint8_t 		mode;						//mode
	uint8_t		    shoot_speed;				//shoot_speed,弹速
	uint8_t 		cmd1;     					//cmd1
	uint8_t 		cmd2;     					//cmd2 
	uint8_t 		cmd3;     					//cmd1
	uint8_t  		cmd4;     					//cmd2 	
	uint8_t 		aim_status;
	uint16_t 		crc16;						//CRC16（低字节在前），覆盖 frame_header..aim_status
	uint8_t 		frame_tail; 	  	  		//帧尾0xFE
}__attribute__((packed))Minipc_Tx_Struct;

typedef struct{
	
	uint8_t 	level;
	uint8_t 	shooter_barrel_cooling_val;
	uint16_t 	shooter_heat_limit ;
	uint16_t 	shooter_heat;
	float 		shooter_initial_speed;
	float 		shooter_initial_speed_last;
	
}Referee_Data_t;

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/
extern Minipc_Rx_Struct minipc_rx, last_minipc_rx; //接收来自minipc的数据
extern Minipc_Tx_Struct minipc_tx; //发送给minipc的数据
extern uint8_t minipc_tx_mode;
extern uint8_t Minipc_Rx_Buffer[MINIPC_RX_LEN];
extern Referee_Data_t Referee_Data;
/* 视觉链路运行态计数：调试器里观察。Err 长时间增长说明对面还是旧格式或线束有问题 */
extern uint32_t Minipc_Rx_Ok_Cnt;		//CRC 校验通过并成功解包的帧数
extern uint32_t Minipc_Rx_Err_Cnt;		//帧头/帧尾/长度/CRC 任一不通过的帧数
extern volatile uint32_t Minipc_Rx_Time;	//最近一次解包成功的时间，用于判视觉在线
/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void Gimbal_MiniPC_Data_Send(void);
uint8_t Gimbal_MiniPC_Data_Get(uint8_t *buff, uint16_t len);
void Gimbal_UI_Data_Send(uint8_t gimbal_mode ,uint8_t fri_flag, uint16_t fri_speed, uint8_t autoaim_recog_status ,uint8_t autoaim_fire_status,uint16_t bullet_num );
void Gimbal_Remote_Data_Send(void);
void Gimbal_Custom_Data_Send(void);
void Referee_Data_Conversion(uint8_t * Data);
void Gimbal_Version_Data_Send(void);
void Gimbal_Communication_Cnt_Reset(void);	//分频计数归零，供测试用

#endif


