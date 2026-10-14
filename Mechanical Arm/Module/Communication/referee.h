#ifndef __REFEREE_H
#define __REFEREE_H
#include "main.h"
#include "string.h"

#define Limit_Range(x,min,max) ((x) < (max)? ((x) > (min)? (x):(min)):(max))

#define RD_huart  huart7	//与裁判系统通信所用串口，这里定义方便修改接的串口

#define REFEREE_RX_BUFFER_SIZE  256 //接收裁判系统数据时提供的缓冲数组大小
#define REFEREE_TX_BUFFER_SIZE  256


#define CHASSIS_POWER_LIMIT        		   referee.robot_status.chassis_power_limit//digital_power_get.chassisPowerLimit//60							//底盘上限功率    
#define CHASSIS_REAL_TIME_POWER       	   digital_power_get.chassisPower.chassisPowerf										//底盘实时功率
#define CHASSIS_BUFFER_ENERGY			   referee.power_heat_data.buffer_energy										//底盘缓冲能量

/*通信协议
frame_header (5-byte) 
cmd_id (2-byte) 
data (n-byte) 
frame_tail (2-byte，CRC16，整包校验)
*/
#define    LEN_HEADER    5        //帧头长度
#define    LEN_CMDID     2        //命令码长度
#define    LEN_TAIL      2	      //帧尾CRC16


/*frame_header 格式
SOF      data_length   seq(数据包）    CRC8
1-byte     2-byte      1-byte         1-byte */
/* 一帧数据 = frame_header(帧头) + cmd_id(命令码ID) + data(数据) + frame_tail(帧尾) */ 

#define    FRAME_HEADER_SOF         (0xA5)  //帧头标识

/* 自定义帧头 */
typedef struct
{
	uint8_t  SOF;
	uint16_t DataLength;
	uint8_t  Seq;
	uint8_t  CRC8;
	
}__attribute__((packed))xFrameHeader;

typedef signed char int8_t;
typedef signed short int int16_t;
typedef signed int int32_t;
typedef signed long long int64_t;

/* exact-width unsigned integer types */
typedef unsigned char uint8_t;
typedef unsigned short int uint16_t;
typedef unsigned int uint32_t;
typedef unsigned long long uint64_t;
typedef _Bool bool_t;
typedef float fp32;
typedef double fp64;

/*****************CMD_ID********************/

   
/*  
    命令码      数据段长度   说明                            发送频率
	ID: 0x0001  Byte:  11   比赛状态数据       				1Hz     
	ID: 0x0002  Byte:  1    比赛结果数据         			比赛结束后发送      
	ID: 0x0003  Byte:  32   比赛机器人血量数据   			3Hz
	ID: 0x0101  Byte:  4    场地事件数据   					1Hz
	ID: 0x0102  Byte:  4    场地补给站动作标识数据    		补给站弹丸释放时触发发送
	ID: 0X0104  Byte:  3    己方收到的裁判警告数据           判罚/判负时触发发送，其余1HZ   							 
	ID: 0X0105  Byte:  3    飞镖发射相关数据   			    1Hz
	ID: 0X0201  Byte:  13   机器人性能体系数据        		10Hz
	ID: 0X0202  Byte:  16   定盘实时功率和枪口热量数据   	    50Hz      
	ID: 0x0203  Byte:  12   机器人位置数据           		1Hz
	ID: 0x0204  Byte:  6    机器人增益数据           		3Hz
	ID: 0x0205  Byte:  2    空中支援时间数据    			    1Hz
	ID: 0x0206  Byte:  1    伤害状态数据           			伤害发生后发送
	ID: 0x0207  Byte:  7    实时射击数据           			子弹发射后发送
	ID: 0x0208  Byte:  6    允许发弹量相关数据				10Hz
	ID: 0x0209  Byte:  4    机器人 RFID 状态          		3Hz
	ID: 0x020A  Byte:  6    飞镖选手端指令数据               3Hz
	ID: 0x020B  Byte:  40   地面机器人位置数据，对哨兵机器人发送，以 1Hz 频率
	ID: 0x020C  Byte:  6    雷达标记进度数据，向雷达发送，以 1Hz 频率发送
	ID: 0x020D  Byte:  4  	哨兵自主决策信息同步				1Hz
	ID: 0x020E  Byte:  1	雷达自主决策信息同步				1Hz
	ID: 0x0301  Byte:  n    机器人间交互数据(n<=112)         发送方触发发送,频率上限为10Hz
	ID：0x0302  Byte:  30   自定义控制器与机器人交互数据      发送方触发发送，频率上限为30Hz
	ID：0x0303  Byte:  12   选手端小地图交互数据				 选手端触发发送			
	ID: 0x0304	Byte:  12	键鼠、鼠标信息，通过图传串口发送   30Hz
	ID: 0x0305  Byte:  10	选手端小地图接收雷达数据			 频率上限为 10Hz
	ID: 0x0306  Byte:  8    自定义控制器与选手端交互数据      发送方触发发送，频率上限为 30Hz
	ID: 0x0307  Byte:  105  选手端小地图接收哨兵数据          频率上限为 1Hz
	ID: 0x0308  Byte:  34 	选手端小地图接收机器人数据		 频率上限为 3Hz
*/

typedef enum
{ 
	ID_GAME_STATE       					= 0x0001,//比赛状态数据
	ID_GAME_RESULT 	   						= 0x0002,//比赛结果数据
	ID_GAME_ROBOT_HP        				= 0x0003,//比赛机器人血量数据
	ID_EVENT_DATA 							= 0x0101,//场地事件数据 
	ID_SUPPLY_PROJRCTILE_ACTION   	        = 0x0102,//场地补给站动作标识数据
	ID_REFEREE_WARNING						= 0x0104,//己方收到的裁判系统判罚数据，警告发生后发送
	ID_DART_INFO							= 0x0105,//飞镖相关数据
	ID_GAME_ROBOT_STATUS    				= 0x0201,//机器人状态数据
	ID_POWER_HEAT_DATA    					= 0x0202,//实时功率热量数据
	ID_GAME_ROBOT_POS        				= 0x0203,//机器人位置数据
	ID_BUFF									= 0x0204,//机器人增益数据
	ID_AIR_SUPPORT_DATA						= 0x0205,//空中机器人
	ID_HURT_DATA							= 0x0206,//伤害状态数据
	ID_SHOOT_DATE							= 0x0207,//实时射击数据
	ID_PROJECTILE_ALLOWANCE					= 0x0208,//允许发弹量相关数据，对地面机器人和空中机器人发送，以 10Hz频率发送
	ID_RFID_STATUS							= 0x0209,//机器人 RFID 状态
	ID_DART_CLIENT_CMD						= 0x020A,//飞镖机器人客户端指令数据
	ID_GROUND_ROBOT_POSITION_DATA		    = 0x020B,//地面机器人位置数据，对哨兵机器人发送，以 1Hz 频率发送
	ID_RADAR_MARK_DATA						= 0x020C,//雷达标记进度数据，向雷达发送，以 1Hz 频率发送
	ID_SENTRY_INFO							= 0x020D,//哨兵自主决策信息同步
	ID_RADAR_INFO							= 0x020E,//雷达自主决策信息同步
	ID_ROBOT_INTERACTION_DATA				= 0x0301,//机器人间交互数据，上限10HZ
	
	ID_CUSTOM_ROBOT_DATA  					= 0x0302,//自定义控制器与机器人交互数据，发送方触发发送，频率上限为30Hz
	ID_MAP_COMMAND                          = 0x0303,//客户端下发小地图数据
	ID_REMOTE_CONTROL     					= 0x0304,//同步键盘、鼠标信息，通过图传串口发送 
	ID_MAD_ROBOT_DATA            	        = 0x0305,//选手端小地图接收雷达数据
	ID_CUSTOM_CLIENT_DATA 					= 0x0306,//自定义控制器与选手端交互数据，发送方触发发送，频率上限为30Hz
	ID_MAD_DATA          					= 0x0307,//选手端小地图接收哨兵数据，频率上限为 1Hz
	ID_CUSTOM_INFO            			    = 0x0308,//选手端小地图接收机器人数据
	ID_ROBOT_CUSTOM_DATA                    = 0X0309, //自定义控制器接收机器人数据 频率上限为10Hz 
} xCmdID_e;

//各cmd_id所对应数据的长度（不包含帧头帧尾和cmd_id长度）,根据官方协议来定义长度
typedef enum
{
	LEN_GAME_STATE       				    =11, //0x0001,比赛状态数据
	LEN_GAME_RESULT 	   					=1, //0x0002,比赛结果数据
//	LEN_GAME_ROBOT_HP        				=32, //0x0003,比赛机器人血量数据
	LEN_GAME_ROBOT_HP        				=16, //0x0003,比赛机器人血量数据
	LEN_EVENT_DATA 							=4,//0x0101,场地事件数据 
	LEN_REFEREE_WARNING						=3, //0x0104,己方收到的裁判系统人工判罚数据，警告发生后发送
	LEN_DART_INFO							=3, //0x0105,飞镖相关数据
	LEN_GAME_ROBOT_STATUS    				=13,//0x0201,机器人状态数据
//	LEN_POWER_HEAT_DATA    					=16, //0x0202,实时功率热量数据
	LEN_POWER_HEAT_DATA    					=14, //0x0202,实时功率热量数据
	LEN_GAME_ROBOT_POS        				=12, //0x0203,机器人位置数据
	LEN_BUFF								=8, //0x0204,机器人增益数据
	LEN_HURT_DATA							=1, //0x206,机器人扣血来源
	LEN_AIR_SUPPORT_DATA					=2, //0x0205,空中机器人支援数据，这个已经被删了
	LEN_SHOOT_DATE							=7, //0x0207,实时射击数据
//	LEN_PROJECTILE_ALLOWANCE				=6, //0x0208,允许发弹量相关数据，对地面机器人和空中机器人发送
	LEN_PROJECTILE_ALLOWANCE				=8, //0x0208,允许发弹量相关数据，对地面机器人和空中机器人发送
	LEN_RFID_STATUS							=5, //0x0209,机器人 RFID 状态
	LEN_DART_CLIENT_CMD						=6, //0x020A,飞镖机器人客户端指令数据
	LEN_GROUND_ROBOT_POSITION_DATA		    =40, //0x020B,地面机器人位置数据，对哨兵机器人发送
	LEN_RADAR_MARK_DATA						=2, //0x020C,雷达标记进度数据，向雷达发送，以 
	LEN_SENTRY_INFO							= 6,//0x020D哨兵自主决策信息同步
	LEN_RADAR_INFO							=1,//0x020E雷达自主决策信息同步
	
	LEN_CUSTOM_ROBOT_DATA					=30, //0x0302,自定义控制器与机器人交互数据，发送方触发发送
	LEN_MAP_COMMAND               	   	    =12, //0x0303,客户端小地图交互数据
	LEN_REMOTE_CONTROL     					=12, //0x0304,键盘、鼠标信息，通过图传串口发送，这个被删了
	
//	LEN_MAD_ROBOT_DATA               	    =10, //0x0305,客户端小地图接收信息
	LEN_MAD_ROBOT_DATA               	    =48, //0x0305,客户端小地图接收信息
	LEN_CUSTOM_CLIENT_DATA 				 	=8,//0x0306,自定义控制器与选手端交互数据，发送方触发发送，这个被删了
//	LEN_MAD_DATA				          	=103, //0x0307,选手端小地图接收哨兵数据
	LEN_MAD_DATA				          	=105, //0x0307,选手端小地图接收哨兵数据
	LEN_CUSTOM_INFO             		    =34,//0x0308选手端小地图接收机器人数据	
	LEN_ROBOT_CUSTOM_DATA                   =30 ,//0x0309自定义控制器接收机器人数据
} RefereeData_len_e;



/* ID: 0x0001  Byte:  11    比赛状态数据 */
typedef struct
{
 uint8_t game_type : 4;         //比赛类型
 uint8_t game_progress : 4;			//当前比赛阶段
 uint16_t stage_remain_time;
 uint64_t SyncTimeStamp;				//UNIX时间
}__attribute__((packed))game_status_t;


/* ID: 0x0002  Byte:  1    比赛结果数据 */
typedef struct
{
 uint8_t winner;
}__attribute__((packed))game_result_t;


/* ID: 0x0003  Byte: 32  比赛机器人血量数据 */
typedef struct
{
//  uint16_t red_1_robot_HP; //红 1 英雄机器人血量，未上场以及罚下血量为 0
//  uint16_t red_2_robot_HP; //红 2 工程机器人血量
//  uint16_t red_3_robot_HP; //红3步兵机器人血量
//  uint16_t red_4_robot_HP; //4步兵机器人血量
//  uint16_t reserved;       //保留位 
//  uint16_t red_7_robot_HP; //红7哨兵机器人血量 
//  uint16_t red_outpost_HP; //红方前哨站血量
//  uint16_t red_base_HP;// 红方基地血量
//  uint16_t blue_1_robot_HP; //蓝1英雄机器人血量
//  uint16_t blue_2_robot_HP; //蓝2工程机器人血量
//  uint16_t blue_3_robot_HP; //蓝3步兵机器人血量
//  uint16_t blue_4_robot_HP; //蓝4步兵机器人血量
//  uint16_t reserved1; //保留位
//  uint16_t blue_7_robot_HP; //蓝7哨兵机器人血量
//  uint16_t blue_outpost_HP; //蓝方前哨站血量
//  uint16_t blue_base_HP; //蓝方基地血量
	
	uint16_t ally_1_robot_HP; //己方1英雄机器人血量
	uint16_t ally_2_robot_HP; //己方2工程机器人血量
	uint16_t ally_3_robot_HP; //己方3步兵机器人血量
	uint16_t ally_4_robot_HP; //己方4步兵机器人血量
	uint16_t reserved; //保留位
	uint16_t ally_7_robot_HP; //己方7哨兵机器人血量
	uint16_t ally_outpost_HP; //己方前哨站血量
	uint16_t ally_base_HP; //己方基地血量
	
} __attribute__((packed))game_robot_HP_t;




/* ID: 0x0101  Byte:  4    场地事件数据 */
typedef struct 
{ 
	uint32_t event_type;
	
}__attribute__((packed))event_data_t;

/* ID: 0x0102  Byte:  4    补给站动作标识数据 */
typedef struct 
{ 
	uint8_t reserved;
	uint8_t supply_robot_id;
	uint8_t supply_projectile_step;
	uint8_t supply_projectile_num;
	
}__attribute__((packed)) ext_supply_projectile_action_t;


/* ID: 0x0104  Byte:  3    己方收到的裁判系统人工判罚数据 */
typedef struct
{
 uint8_t level;
 uint8_t offending_robot_id;
 uint8_t count;
}__attribute__((packed))referee_warning_t;


/* ID: 0x0105  Byte:  3    飞镖数据 */
typedef struct
{
	uint8_t dart_remaining_time;
	uint16_t dart_info;
}__attribute__((packed))dart_info_t;


/* ID: 0X0201  Byte: 13    机器人状态数据 */
typedef struct
{
	uint8_t robot_id;
	uint8_t robot_level;
	uint16_t current_HP; 
	uint16_t maximum_HP;
	uint16_t shooter_barrel_cooling_value;
	uint16_t shooter_barrel_heat_limit;
	uint16_t chassis_power_limit; 
	uint8_t power_management_gimbal_output : 1;
	uint8_t power_management_chassis_output : 1; 
	uint8_t power_management_shooter_output : 1;
}__attribute__((packed))robot_status_t;


/* ID: 0X0202  Byte: 16    实时功率热量数据 */
typedef struct
{
   uint16_t reserved; //保留位 
  uint16_t reserved1; //保留位 
  float reserved2; //保留位 
  uint16_t buffer_energy; //缓冲能量（单位：J）
//  uint16_t shooter_17mm_1_barrel_heat; //第1个17mm发射机构的射击热量
//  uint16_t shooter_17mm_2_barrel_heat; //第2个17mm发射机构的射击热量
  uint16_t shooter_17mm_barrel_heat; //17mm发射机构的射击热量
  uint16_t shooter_42mm_barrel_heat; //42mm发射机构的射击热量
}__attribute__((packed))power_heat_data_t;


/* ID: 0x0203  Byte: 16    机器人位置数据 */
typedef struct
{
	float x;
	float y;
	float angle;
}__attribute__((packed))robot_pos_t;


/* ID: 0x0204  Byte: 8    机器人增益和底盘能量数据 */
typedef struct
{
	uint8_t recovery_buff;      //机器人回血增益（百分比，值为10表示每秒恢复血量上限的10%）
	uint16_t cooling_buff;      //机器人射击热量冷却增益具体值（直接值，值为x表示热量冷却增加x/s） 
	uint8_t defence_buff;       //机器人防御增益（百分比，值为50表示50%防御增益）
	uint8_t vulnerability_buff; //机器人负防御增益（百分比，值为30表示-30%防御增益） 
	uint16_t attack_buff;       //机器人攻击增益（百分比，值为50表示50%攻击增益）
	uint8_t remaining_energy;   //bit 0-6：机器人剩余能量值反馈，以 16 进制标识机器人剩余能量值比例，仅在机器人剩余能量小于 50%时反馈，其余默认反馈 0x80。机器人初始能量视为100% 
								//bit 0：在剩余能量≥125%时为1，其余情况为0 
								//bit 1：在剩余能量≥100%时为1，其余情况为0 
								//bit 2：在剩余能量≥50%时为1，其余情况为0 
								//bit 3：在剩余能量≥30%时为1，其余情况为0 
								//bit 4：在剩余能量≥15%时为1，其余情况为0 
								//bit 5：在剩余能量≥5%时为1，其余情况为0 
								//bit 6：在剩余能量≥1%时为1，其余情况为0 
}__attribute__((packed))buff_t;


/* ID: 0x0205  Byte:  2    空中机器人状态数据 */
typedef struct
{
	uint8_t airforce_status;
	uint8_t time_remain;
}__attribute__((packed))air_support_data_t;


/* ID: 0x0206  Byte:  1   伤害状态数据 */
typedef struct
{
	uint8_t armor_id : 4;
	uint8_t HP_deduction_reason : 4;
}__attribute__((packed))hurt_data_t;

/* ID: 0x0207  Byte:  7    实时射击数据 */
typedef struct
{
	uint8_t bullet_type;
	uint8_t shooter_number;
	uint8_t launching_frequency;
	float initial_speed;
}__attribute__((packed))shoot_data_t;


/* ID: 0x0208  Byte: 6    允许发弹量相关数据，对地面机器人和空中机器人发送 */
typedef struct
{
	uint16_t projectile_allowance_17mm;
	uint16_t projectile_allowance_42mm;
	uint16_t remaining_gold_coin;
	uint16_t projectile_allowance_fortress;	//堡垒增益点剩余可提供的17mm弹丸发单量
}__attribute__((packed))projectile_allowance_t;

/* ID: 0x0209  Byte:  4    机器人 RFID 状态 */
typedef  struct 
{ 
  uint32_t rfid_status;  
  uint8_t rfid_status_2; 
}__attribute__((packed))rfid_status_t; 


/* ID: 0x020A  Byte: 6    飞镖机器人客户端指令数据 */
typedef struct
{
	uint8_t dart_launch_opening_status;
	uint8_t reserved;
	uint16_t target_change_time;
	uint16_t latest_launch_cmd_time;
}__attribute__((packed))dart_client_cmd_t;

/* ID: 0x020B  Byte: 40   地面机器人位置数据，对哨兵机器人
场地围挡在红方补给站附近的交点为坐标原点，沿场地长边向蓝方为 X 轴正方向，沿场地短边向红方停机坪为 Y 轴正方向。发送 */

typedef struct
{
  float hero_x;        //己方英雄机器人位置x轴坐标，单位：m
  float hero_y;        //己方英雄机器人位置y轴坐标，单位：m
  float engineer_x;    //己方工程机器人位置x轴坐标，单位：m
  float engineer_y;    //己方工程机器人位置y轴坐标，单位：m 
  float standard_3_x;  //己方3号步兵机器人位置x轴坐标，单位：m
  float standard_3_y;  //己方3号步兵机器人位置y轴坐标，单位：m 
  float standard_4_x;  //己方4号步兵机器人位置x轴坐标，单位：m
  float standard_4_y;  //己方4号步兵机器人位置y轴坐标，单位：m
  float reserved;      //保留位 
 float reserved1;      //保留位 

}__attribute__((packed))ground_robot_position_t;

/* ID: 0x020C  Byte: 2   雷达标记进度数据，向雷达发送*/
typedef struct 
{ 
  uint16_t mark_progress;  //bit 0：对方 1 号英雄机器人易伤情况 
//bit 1：对方 2 号工程机器人易伤情况 
//bit 2：对方 3 号步兵机器人易伤情况 
//bit 3：对方 4 号步兵机器人易伤情况 
//bit 4：对方空中机器人特殊标识情况 
//bit 5：对方哨兵机器人易伤情况 
//bit 6：己方 1 号英雄机器人特殊标识情况 
//bit 7：己方 2 号工程机器人特殊标识情况 
//bit 8：己方 3 号步兵机器人特殊标识情况
//bit 9：己方 4 号步兵机器人特殊标识情况 
//bit 10：己方空中机器人特殊标识情况 
//bit 11：己方哨兵机器人特殊标识情况 
//bit 12-15：保留位 	
}__attribute__((packed))radar_mark_data_t; 

/* ID: 0x020D  Byte: 6   哨兵自主决策信息*/
typedef struct
{
  uint32_t sentry_info; 
  uint16_t sentry_info_2;
} __attribute__((packed))sentry_info_t;

/* ID: 0x020E  Byte: 1   雷达自主决策信息*/
typedef struct
{
 uint8_t radar_info;
} __attribute__((packed))radar_info_t;

/* ID: 0x0302  Byte: 30  自定义控制器交互数据*/
typedef struct
{
 uint8_t data[30];
}__attribute__((packed))custom_robot_data_t;

/* ID: 0x0303  Byte: 12   客户端下发信息*/
typedef struct
{
	float target_position_x;
	float target_position_y;
	uint8_t cmd_keyboard;
	uint8_t target_robot_id;
	uint8_t cmd_source;
}__attribute__((packed))map_command_t;

/* ID: 0x0304  Byte: 10  通过遥控器发送的键鼠遥控数据将同步通过图传链路发送给对应机器人。*/
typedef struct
{
	int16_t mouse_x;
	int16_t mouse_y;
	int16_t mouse_z;
	int8_t left_button_down;
	int8_t right_button_down;
	uint16_t keyboard_value;
	uint16_t reserved;
}__attribute__((packed))remote_control_t;

/* ID: 0x0305  Byte: 10    客户端接收信息
雷达可通过常规链路向己方所有选手端发送对方机器人的坐标数据，该位置会在己方选手端小地图显示*/

typedef struct
{
	uint16_t target_robot_id;
	float target_position_x;
	float target_position_y;
}__attribute__((packed))map_robot_data_t;

/* ID: 0x0306  Byte: 8    操作手可使用自定义控制器模拟键鼠操作选手端。*/
typedef struct
{
	uint16_t key_value;
	uint16_t x_position:12;
	uint16_t mouse_left:4;
	uint16_t y_position:12;
	uint16_t mouse_right:4;
	uint16_t reserved;
}__attribute__((packed))custom_client_data_t;

/* ID: 0x0307 Byte: 105    哨兵机器人或选择半自动控制方式的机器人可通过常规链路向对应的操作手选手端发送路径坐标数据，该
路径会在小地图上显示。*/
typedef struct
{
	uint8_t intention;
	uint16_t start_position_x;
	uint16_t start_position_y;
	int8_t delta_x[49];
	int8_t delta_y[49];
	uint16_t sender_id;
}__attribute__((packed))map_data_t;

/* ID: 0x0308 Byte: 34    己方机器人可通过常规链路向己方任意选手端发送自定义的消息，
该消息会在己方选手端特定位置显示*/
typedef struct
{ 
	uint16_t sender_id;
	uint16_t receiver_id;
	uint8_t user_data[30];
}__attribute__((packed)) custom_info_t;

/* ID: 0X0309 Byte:30  自定义控制器接收机器人数据*/
typedef struct 
{ 
	uint8_t data[30];   
}__attribute__((packed)) robot_custom_data_t; 
/* ID: 0X0310 Byte:300  自定义控制器接收机器人数据*/
typedef struct 
{ 
	uint8_t data[300];   
}__attribute__((packed)) robot_custom_data_t2; 
/* ID: 0X0311 Byte:30  自定义控制器接收机器人数据*/
typedef struct 
{ 
	uint8_t data[30];  
}__attribute__((packed)) robot_custom_data_t3; 





/* 裁判系统数据结构汇总储存（用于robot接收需要）  除机器人交互数据单独列出*/
typedef struct   
{

	xFrameHeader  				frame_header;				  //帧头			
	uint16_t					cmdID;                        //命令码ID
	uint16_t 					frame_tail;                   //帧尾(CRC16校验)
	
	//数据结构体		
	game_status_t			    game_state;                   //比赛状态数据 
	game_result_t 				game_result;               	  //比赛结果数据         					
	game_robot_HP_t 			game_robot_HP;             	  //比赛机器人血量数据   					
	event_data_t   				event_data;                   //场地事件数据   								
	referee_warning_t			referee_warning;              //己方收到的裁判警告数据     							
	dart_info_t					dart_info;       			  //飞镖相关数据    					
	robot_status_t				robot_status;         	 	  //机器人状态数据        				
	power_heat_data_t			power_heat_data;           	  //实时功率热量数据   						
	robot_pos_t				    robot_pos;           	 	  //机器人位置数据           			
	buff_t						buff;                      	  //机器人增益数据           			 		
	hurt_data_t					hurt_data;                    //伤害状态数据           				
	shoot_data_t				shoot_data;                	  //实时射击数据           				
	projectile_allowance_t		projectile_allowance;         //允许发弹量相关数据，对地面机器人和空中机器人发送         			
	rfid_status_t				RFID_status;               	 //机器人 RFID 状态          		
	dart_client_cmd_t			dart_client_cmd;           	 //飞镖机器人客户端指令数据
	ground_robot_position_t     ground_robot_position;       //地面机器人位置数据
	
	radar_mark_data_t			radar_mark_data;				//雷达标记进度数据
	sentry_info_t				sentry_info;					//哨兵自主交互数据
	radar_info_t                radar_info;              		//雷达自主交互数据
	
	//图传链路数据
	custom_robot_data_t         custom_robot_data;              //自定义控制器与机器人交互数据
	remote_control_t            remote_contrl;					//键鼠遥控数据同步图传链路
	robot_custom_data_t			robot_custom_data;              //自定义控制器接收机器人数据
//	//非链路数据,目前不使用
//	custom_client_data_t                   custom_client_data;      //自定义控制器与选手端交互数据
	
	//小地图交互数据
	map_command_t			    map_command;                      //接收选手端下发数据                 
}__attribute__((packed))referee_s;



/****************************ROBOT发送数据打包结构体****************************/
/******************************************************************************/

/*雷达发送目标位置数据  雷达可通过常规链路向己方所有选手端发送对方机器人的坐标数据，
该位置会在己方选手端小地图显示。*/
typedef struct
{
	xFrameHeader    	FrameHeader;
	uint16_t          CmdID;
	map_robot_data_t	map_robot_data;//选手端小地图可接收雷达发送数据（雷达发送给选手端）
	uint16_t        	CRC16;         //数据CRC校验
}__attribute__((packed))radar2allplayer_target_position_s;  			

/*哨兵机器人或选择半自动控制方式的机器人可通过常规链路向对应的操作手选手端发送路径坐标数据，
该路径会在选手小地图上显示。*/
typedef struct
{
	xFrameHeader    	FrameHeader;
	uint16_t            CmdID;
	map_data_t			map_data;
	uint16_t        	CRC16;         //数据CRC校验
}__attribute__((packed))sentry2player_route_s;  	

/*己方机器人可通过常规链路向己方任意选手端发送自定义的消息，该消息会在己方选手端特定位置显示。*/
typedef struct
{
	xFrameHeader    	FrameHeader;
	uint16_t            CmdID;
	custom_info_t		custom_info;
	uint16_t        	CRC16;         //数据CRC校验
}__attribute__((packed))robot2player_selected_s; 


/******************************************************************************/
/******************************************************************************/









/*************************************************机器人间交互数据***********************************************/
/**************************************这里的机器人指的是所有被官方赋予ID的东西**********************************/

/*************机器人ID编号说明*************/
/*
1：红方英雄机器人
2：红方工程机器人
3/4/5：红方步兵机器人（与机器人 ID 3~5 对应）
6：红方空中机器人
7：红方哨兵机器人
8：红方飞镖
9：红方雷达
10：红方前哨站
11：红方基地
101：蓝方英雄机器人
102：蓝方工程机器人
103/104/105：蓝方步兵机器人（与机器人 ID 3~5 对应）
106：蓝方空中机器人
107：蓝方哨兵机器人
108：蓝方飞镖
109：蓝方雷达
110：蓝方前哨站
111：蓝方基地
选手端 ID 如下所示：
0x0101：红方英雄机器人选手端
0x0102：红方工程机器人选手端
0x0103/0x0104/0x0105：红方步兵机器人选手端（与机器人 ID3~5 对应）
0x0106：红方空中 机器人选手端
0x0165：蓝方英雄机器人选手端
0x0166：蓝方工程机器人选手端
0x0167/0x0168/0x0169：蓝方步兵机器人选手端（与机器人 ID3~5 对应）
0x016A：蓝方空中机器人选手端

0x8080：裁判系统服务器（用于哨兵和雷达自主决策指令）
*/


/* CMD_ID: 0x0301  Byte(最大）: 128    机器人间交互数据 */
/*一帧数据= frame-header+cmd_id+ 内容数据头结构+数据内容+frame_tail 
内容数据：内容数据头结构+数据内容*/

//内容数据头结构体 
typedef struct
{
 uint16_t data_cmd_id;
 uint16_t sender_id;
 uint16_t receiver_id;
	
}__attribute__((packed))robot_interaction_data_t;

/*内容数据头对应功能
由于存在多个内容 ID，但整个 cmd_id 上限频率最大为 10Hz（即0x0301这个id的发送上限频率为10HZ），请合理安排带宽。
 内容ID                  长度                                   功能说明
            （头结构长度+内容数据段长度）
0x0200~0x02FF            6+n                                己方机器人间通信
0x0100 									 6+2   															选手端删除图形
0x0101 									 6+15 															选手端绘制一个图形
0x0102      						     6+30 														  选手端绘制二个图形
0x0103 									 6+75 															选手端绘制五个图形
0x0104 									 6+105 															选手端绘制七个图形
0x0110 									 6+45 															选手端绘制字符图形
0x0120 									 6+4 																哨兵自主决策指令
0x0121 									 6+1 																雷达自主决策指令
*/

/*内容数据 

   字节偏移量          大小     				说明      				                备注
     0 									2 						数据的内容ID 				         	  需为开放的子内容ID																											
	 2                  2 						发送者的ID 											需与自身 ID 匹配
	 
	 4 									2 						接收者的ID											仅限己方通信
																																		需为规则允许的多机通讯接收者
																																		若接收者为选手端，则仅可发送至发送者对应的选手端
	 6 									n 						内容数据段     									n 需要小于 113
*/


/********************子内容ID对应的结构体数据************************/

/*   子内容ID:0x0200~0x02FF  己方机器人之间通信的可用ID范围，可根据需求分配
			内容数据长度小于113  */

//	TODO:





/*子内容id: 0x0100  Byte: 2   图层操作
byte1
 0：空操作
 1：删除图层
 2：删除所有
byte2
 图层数：0~9          ***/
typedef struct
{
uint8_t delete_type;
uint8_t layer;
}__attribute__((packed))interaction_layer_delete_t;


/*子内容id: 0x0101  Byte: 15   绘制一个图形
                                     
byte 1~3  图形名  在图形删除、修改等操作中，作为索引
byte 4~7  	图形配置1
		bit 0-2：图形操作
		bit 3-5：图形类型
		bit 6-9：图层数（0~9）
		bit 14-31根据绘制的图形不同，含义不同
byte 8~11 	图形配置 2
		bit 0-9：线宽，建议字体大小与线宽比例为 10：1
		bit 10-20：起点/圆心 x 坐标
		bit 21-31：起点/圆心 y 坐标
byte 12~15	图形配置 3
		根据绘制的图形不同，含义不同
*/

//图形操作
typedef enum
{
	NULL_OPERATION =0,  //空操作
	ADD  =1,   //增加
	MODIFY  =2,   //修改
	DELETE  =3,  //删除
}Operate_e;

//图形颜色
typedef enum
{
	RED_AND_BULE  =0,  //红蓝主色
	YELLOW =1,         //黄色
	GREEN  =2,         //绿色
	ORANGE =3,         //橙色
	PURPLISH_RED =4,   //紫红色
	PINK  =5,          //粉色
	CYAN  =6,          //青色
	BLACK =7,          //黑色
	WHITE =8,          //白色
}Color_e;

//图形类型
typedef enum
{
    STRAIGHT_LINE =0,   //直线
	RECTANGLE     =1,   //矩形
	FULL_CIRCLE   =2,   //整圆
	ELLIPSE       =3,   //椭圆
	ARC           =4,   //圆弧
	FLOATING_POINT=5,   //浮点数
    INTEGER       =6,   //整型数 
	CHARCTER      =7,   //字符
}Type_e;




//图形配置数据结构体
typedef struct
{ 
uint8_t figure_name[3]; 
uint32_t operate_tpye:3; 
uint32_t figure_tpye:3; 
uint32_t layer:4; 
uint32_t color:4; 
uint32_t details_a:9;
uint32_t details_b:9;
uint32_t width:10; 
uint32_t start_x:11; 
uint32_t start_y:11; 
uint32_t details_c:10; 
uint32_t details_d:11; 
uint32_t details_e:11; 
}__attribute__((packed))interaction_figure_t;


/*子内容id: 0x0102  Byte: 30   绘制二个图形
 */
typedef struct
{
 interaction_figure_t interaction_figure[2];
} __attribute__((packed))interaction_figure_2_t;
/*子内容id: 0x0103  Byte: 75   绘制五个图形
 */
typedef struct
{
 interaction_figure_t interaction_figure[5];
}__attribute__((packed)) interaction_figure_5_t;
/*子内容id: 0x0104  Byte: 105   绘制七个图形
 */
typedef struct
{
 interaction_figure_t interaction_figure[7];
}__attribute__((packed)) interaction_figure_7_t;

/**宏定义子内容ID**/
//图形
#define    GRAPHICS1_CMD_ID        	(0x0101)
#define    GRAPHICS2_CMD_ID         (0x0102)
#define    GRAPHICS5_CMD_ID         (0x0103)
#define    GRAPHICS7_CMD_ID         (0x0104)
//字符
#define    CHARACTER_CMD_ID         (0x0110)
//自主决策
#define    SENTRY_CMD_ID           	(0x0120)	
#define    RADAR_CMD_ID           	(0x0121)

#define    INTERACTION_ID1					(0x0200)

/*子内容id: 0x0110  Byte: 45   绘制字符
byte 1~15 	字符配置（图形配置）
byte 16-45 	字符数据
 */
typedef struct
{
interaction_figure_t interaction_figure;
uint8_t data[30];
}__attribute__((packed)) ext_client_custom_character_t;


/*子内容id: 0x0120  Byte: 4   哨兵自主决策指令
bit 0：哨兵机器人是否确认复活
bit 1：哨兵机器人是否确认兑换立即复活
bit 2-12：哨兵将要兑换的发弹量值，开局为 0，修改此值后，
哨兵在补血点即可兑换允许发弹量
bit 13-16：哨兵远程兑换发弹量的请求次数，开局为 0，修改
此值即可请求远程兑换发弹量。
bit 17-20：哨兵远程兑换血量的请求次数，开局为 0，修改此
值即可请求远程兑换血量。
bit 21-31：保留
*/
typedef struct
{
uint32_t sentry_cmd; 
}__attribute__((packed))sentry_cmd_t;


/*子内容id: 0x0121  Byte: 1   雷达自主决策指令
开局为 0，修改此值即可请求触发双倍易伤，若此时雷达拥有
触发双倍易伤的机会，则可触发。
此值的变化需要单调递增且每次仅能增加 1，否则视为不合
法
 */
typedef struct
{
uint8_t radar_cmd;
}__attribute__((packed))radar_cmd_t;

/*********************************************************/


/****************************发送机器人间数据打包结构体**********************************/
/***************************************************************************************/

/*注意：根据协议，一帧最多可以绘制7个图形，即定义为custom_data[7]，因此自定义
	图形数据内容的数量之后可以根据需求更改，（具体内容详见协议）比如一帧绘制2个图形，数据的内容ID为0x0102  
	图形数组中的图形名称不同，则可以同时出现很多图形
  由于官方说明机器交互数据上限频率为10hz,因此需合理规划图形设置*/


/*UI打包发送一个图形*/
typedef struct
{
	xFrameHeader    FrameHeader;
	uint16_t          CmdID;
	robot_interaction_data_t  		 robot_interaction_data;//内容数据头结构
	interaction_figure_t         	 interaction_figure;//内容数据：图形结构体
	uint16_t        CRC16;         //数据CRC16校验
}__attribute__((packed))sendplayer_figure1_s;   //上传客户端自定义数据结构体

/*UI打包发送二个图形*/
typedef struct
{
	xFrameHeader    FrameHeader;
	uint16_t          CmdID;
	robot_interaction_data_t  		 robot_interaction_data;//内容数据头结构
	interaction_figure_2_t         	 interaction_figure;//内容数据：图形结构体
	uint16_t        CRC16;         //数据CRC16校验
}__attribute__((packed))sendplayer_figure2_s;   //上传客户端自定义数据结构体

/*UI打包发送五个图形*/
typedef struct
{
	xFrameHeader    FrameHeader;
	uint16_t          CmdID;
	robot_interaction_data_t  		 robot_interaction_data;//内容数据头结构
	interaction_figure_5_t         	 interaction_figure;//内容数据：图形结构体
	uint16_t        CRC16;         //数据CRC16校验
}__attribute__((packed))sendplayer_figure5_s;   //上传客户端自定义数据结构体

/*UI打包发送七个图形*/
typedef struct
{
	xFrameHeader    FrameHeader;
	uint16_t          CmdID;
	robot_interaction_data_t  		 robot_interaction_data;//内容数据头结构
	interaction_figure_7_t         	 interaction_figure;//内容数据：图形结构体
	uint16_t        CRC16;         //数据CRC16校验
}__attribute__((packed))sendplayer_figure7_s;   //上传客户端自定义数据结构体


/*UI打包发送字符*/
typedef struct
{
	xFrameHeader   	  FrameHeader;
	uint16_t          CmdID;
	robot_interaction_data_t  		 robot_interaction_data;//内容数据头结构
  ext_client_custom_character_t        client_custom_character;
	uint16_t        CRC16;         //数据CRC校验
}__attribute__((packed))sendplayer_character_s;   //上传客户端自定义数据结体（字符）


/*打包发送哨兵自主决策信息*/
typedef struct
{
	xFrameHeader    	FrameHeader;
	uint16_t          CmdID;
	robot_interaction_data_t  		 robot_interaction_data;//内容数据头结构
	sentry_cmd_t			sentry_cmd_data;
	uint16_t        	CRC16;         //数据CRC校验
}__attribute__((packed))sentry2server_cmd_s;  						 //上传哨兵自主决策信息

/*打包发送哨兵自主决策信息*/
typedef struct
{
	xFrameHeader    	FrameHeader;
	uint16_t          CmdID;
	robot_interaction_data_t  		 robot_interaction_data;//内容数据头结构
	radar_cmd_t			radar_cmd_data;
	uint16_t        	CRC16;         //数据CRC校验
}__attribute__((packed))radar2server_cmd_s;  						 //上传雷达自主决策信息


/*打包机器人之间通信数据
只能够在允许多机通信的机器人间法发送*/
typedef struct
{
	xFrameHeader    FrameHeader;
	uint16_t          CmdID;         //在给定范围内自定义
	robot_interaction_data_t  		 robot_interaction_data;//内容数据头结构
	uint8_t  user_data[113]; 				//交互数据 <=113Byte		
	uint16_t        CRC16;     	//数据CRC校验
}__attribute__((packed))robot2robot_data_s;  			//机器人间交互数据结构体

 
/********************************************************************************/
/********************************************************************************/




/***********************************************************************************************************/
/***********************************************************************************************************/




/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/
extern referee_s  referee;
extern uint8_t Referee_Rx_Buf1[REFEREE_RX_BUFFER_SIZE];
extern uint8_t Referee_Rx_Buf2[REFEREE_RX_BUFFER_SIZE];
/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void RefereeDate_Receive_USART_Init(void);
void Referee_UART_IRQHandler(UART_HandleTypeDef *huart,DMA_HandleTypeDef *hdma_usart_rx);
void SBUS_To_Referee(uint8_t *buff, referee_s  *Referee,uint32_t rxdata_len);
void Referee_Data_Get(void);
void Referee_Data_Flag_Set(uint16_t size);

void DrawLine_Rectangle_Ellipse(uint32_t name,Operate_e operate_tpye,Type_e figure_tpye,uint32_t layer,Color_e color,uint32_t width ,uint32_t s_x,uint32_t s_y,uint32_t e_x,uint32_t e_y);
void DrawFullCircle(uint32_t name,Operate_e operate_tpye,Type_e figure_tpye,uint32_t layer,Color_e color,uint32_t width ,uint32_t s_x,uint32_t s_y,uint32_t radius);
void DrawARC(uint32_t name,Operate_e operate_tpye,Type_e figure_tpye,uint32_t layer,Color_e color,uint32_t width ,uint32_t s_angle,uint32_t e_angle,uint32_t s_x,uint32_t s_y,uint32_t e_x,uint32_t e_y);               
void DrawIntegral_Float(uint32_t name,Operate_e operate_tpye,Type_e figure_tpye,uint32_t layer,Color_e color,uint32_t width,uint32_t Font_size,uint32_t s_x,uint32_t s_y,int32_t count_type);
void DrawString(uint32_t name,Operate_e operate_tpye,Type_e figure_tpye,uint32_t layer,Color_e color,uint32_t width,uint32_t character_size,uint32_t character_len,uint32_t s_x,uint32_t s_y,char string[30]);
void Sendsentry_auto_cmd(bool_t reborn,bool_t exchange_reborn,uint16_t exchange_Bullet_volume,uint8_t remote_Bullet_volume_times,uint8_t remote_Blood_volume_times);
void Sendradar_auto_cmd(uint8_t trigger_choose);
void Sendrobotinteract_message(uint8_t *interaction_data);






uint8_t getTeamateID(void);
void Send_to_Teammate(uint8_t data1,uint8_t data2,uint8_t data3);
char* itoa(int value,char*string,int radix);//value: 要转换的整数，string: 转换后的字符串,radix: 转换进制数，如2,8,10,16 进制等。
void Send_to_Map(uint8_t id,float robot_x,float robot_y);
#endif


