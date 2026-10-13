/********************************************************************************/
#ifndef __REMOTE_CONTROL_H
#define __REMOTE_CONTROL_H
/* 包含头文件 ---------------------------------------------------------------*/
#include "bsp_usart.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "usart.h"

/* 本模块向外部提供的宏定义 -------------------------------------------------*/
#define REMOTE_HUART  huart3     //用于接收遥控器数据的串口
#define REMOTE_RX_LEN 18         //一帧遥控器的数据包字节数

#define KEY_PRESSED_OFFSET_W     ((uint16_t)1 << 0)
#define KEY_PRESSED_OFFSET_S     ((uint16_t)1 << 1)
#define KEY_PRESSED_OFFSET_A     ((uint16_t)1 << 2)
#define KEY_PRESSED_OFFSET_D     ((uint16_t)1 << 3)
#define KEY_PRESSED_OFFSET_SHIFT ((uint16_t)1 << 4)
#define KEY_PRESSED_OFFSET_CTRL  ((uint16_t)1 << 5)
#define KEY_PRESSED_OFFSET_Q     ((uint16_t)1 << 6)
#define KEY_PRESSED_OFFSET_E     ((uint16_t)1 << 7)
#define KEY_PRESSED_OFFSET_R     ((uint16_t)1 << 8)
#define KEY_PRESSED_OFFSET_F     ((uint16_t)1 << 9)
#define KEY_PRESSED_OFFSET_G     ((uint16_t)1 << 10)
#define KEY_PRESSED_OFFSET_Z     ((uint16_t)1 << 11)
#define KEY_PRESSED_OFFSET_X     ((uint16_t)1 << 12)
#define KEY_PRESSED_OFFSET_C     ((uint16_t)1 << 13)
#define KEY_PRESSED_OFFSET_V     ((uint16_t)1 << 14)
#define KEY_PRESSED_OFFSET_B     ((uint16_t)1 << 15)

#define Left_Press          (Remote_Pack.mouse.press_l==1)
#define Left__NoPress       (Remote_Pack.mouse.press_l==0)
#define Right_Press         (Remote_Pack.mouse.press_r==1)
#define Right_NoPress       (Remote_Pack.mouse.press_r==0)

#define W_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_W)
#define S_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_S)
#define A_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_A)
#define D_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_D)

#define SHIFT_Press         (Remote_Pack.key.v & KEY_PRESSED_OFFSET_SHIFT)
#define CTRL_Press          (Remote_Pack.key.v & KEY_PRESSED_OFFSET_CTRL)

#define Q_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_Q)
#define E_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_E)
#define R_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_R)
#define F_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_F)
#define G_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_G)
#define Z_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_Z)
#define X_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_X)
#define C_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_C)
#define V_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_V)
#define B_Press             (Remote_Pack.key.v & KEY_PRESSED_OFFSET_B)

#define UNLOCK 	0x00U
#define LOCK 	0x01U
#define FILTER 	0x02U



//////////////////////////////////////////////////////////////////图传
#define VIDEO_TRANSMISSION_HUART  huart1     //用于接收图传数据的串口

#define    LEN_HEADER    5        //帧头长度
#define    LEN_CMDID     2        //命令码长度
#define    LEN_TAIL      2	      //帧尾CRC16
#define VIDEO_TRANSMISSION_RX_BUFFER_SIZE  60
#define New_RC_Data_Length		21
/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/

/*
   根据遥控器文档：
左摇杆：    右摇杆：
左右为ch2   左右为ch0
上下为ch3   上下为ch1

                         上 1684           
左    中     右       
364   1024   1684        中 1024

                         下  364  
*/
typedef struct
{
	 struct
	{
		  
			int16_t ch0;
			int16_t ch1;
			int16_t ch2;
			int16_t ch3;
		    //标准化后的通道值，范围变为-1~+1
			float std_ch0;
		    float std_ch1;
			float std_ch2;
			float std_ch3;
		
			uint8_t s1;
		    uint8_t s2;
	} rc;
	 struct
	{
			int16_t x;
			int16_t y;
			int16_t z;
			uint8_t press_l;
			uint8_t press_r;
	}mouse;
	 struct
	{
			uint16_t v;
	} key;

} __attribute__((packed)) Remote_Pack_t;

typedef enum
{
	SW_UP=1,    
	SW_MID=3,
	SW_DOWN=2,
}SW;//注意拨杆上中下对应132而不是123



typedef struct
{
	uint8_t  SOF;
	uint16_t DataLength;
	uint8_t  Seq;
	uint8_t  CRC8;
	
} __attribute__((packed))FrameHeader;

typedef struct
{
	uint16_t			cmdID;                              //命令码ID
	FrameHeader 		frame_header; 		  //帧头0xFF
	int16_t 		angle_yaw;     			//yaw angle
	int16_t 		angle_pit;     			//pitch angle 
    int16_t 		angle_rol;     			//pitch angle 
    uint8_t 		state_flag;     		//当前状态
	uint8_t         move_flag;
	int16_t 		distance;     			//目标距离

	int32_t	 		 last_joints_value[5];
	int32_t			joints_value[5];
	uint8_t 		state;
	
	uint8_t 	   rx[30];
	
	uint8_t        new_rc_data[21];
	
	Remote_Pack_t  mousekey_struct;
	uint8_t 	   mousekey[12];
	uint8_t 		frame_tail; 	  	  //帧尾0xFE
	
	
}Video_Transmission_Rx_t;

typedef struct
{
	 struct
	{
			int16_t ch0;
			int16_t ch1;
			int16_t ch2;
			int16_t ch3;
			uint8_t switch_toggle;
		    uint8_t pause_button;
			uint8_t left_button;
			uint8_t right_button;
			int16_t dial_wheel;
		    uint8_t trigger_button;
			uint8_t mode_selection;

	} __attribute__((packed)) rc;
	struct
	{
			int16_t x;
			int16_t y;
			int16_t z;
			uint8_t press_l;
			uint8_t press_r;
			uint8_t press_mid;
		
			uint8_t new_press_w;
			uint8_t new_press_s;
			uint8_t new_press_a;
			uint8_t new_press_d;
			uint8_t new_press_shift;
			uint8_t new_press_ctrl;
			uint8_t new_press_q;
			uint8_t new_press_e;
			uint8_t new_press_r;
			uint8_t new_press_f;
			uint8_t new_press_g;
			uint8_t new_press_z;
			uint8_t new_press_x;
			uint8_t new_press_c;
			uint8_t new_press_v;
			uint8_t new_press_b;
	} __attribute__((packed))mouse;
	struct
	{
			uint16_t v;
	} __attribute__((packed)) key;

	uint16_t crc_16;

}__attribute__((packed)) New_RC_ctrl_t;
/* 本模块向外部提供的变量声明 -----------------------------------------------*/

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/
extern Remote_Pack_t Remote_Pack;
extern uint8_t Remote_Buffer[REMOTE_RX_LEN];



extern uint8_t Video_Transmission_Buffer[VIDEO_TRANSMISSION_RX_BUFFER_SIZE];
extern Video_Transmission_Rx_t Video_Transmission_Rx ;


extern New_RC_ctrl_t new_rc_ctrl;
/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void Remote_Conversion(uint8_t *remote_buf, Remote_Pack_t *Remote_pack);
void Video_Transmission_Conversion( uint8_t *buff, Video_Transmission_Rx_t *Customization,uint8_t rxdata_len);
#endif

