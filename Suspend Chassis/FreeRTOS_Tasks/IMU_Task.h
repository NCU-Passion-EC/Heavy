#ifndef __IMU_TASK_H
#define __IMU_TASK_H
/* 包含头文件 ---------------------------------------------------------------*/
#include "main.h"

/* 本模块向外部提供的宏定义 -------------------------------------------------*/

/* 勿删，IMU安装位置(以笛卡尔坐标系为准，如IMU_X_POSITIVE表示绕X轴正方向旋转90°，IMU_X_OPPSITE表示绕X轴负方向旋转90°)*/
/* 比如绕哪个轴朝哪个方向转动了多少度，就保留该宏定义，另外两个的注释。若没绕某轴转动则该轴宏定义都注释，若安装位置与默认位置全部都一样则全部都注释*/
//#define IMU_X_POSITIVE_90_DEGREES 
//#define IMU_X_OPPSITE_90_DEGREES
//#define IMU_X_180_DEGREES

//#define IMU_Y_POSITIVE_90_DEGREES
//#define IMU_Y_OPPSITE_90_DEGREES
//#define IMU_Y_180_DEGREES

//#define IMU_Z_POSITIVE_90_DEGREES
//#define IMU_Z_OPPSITE_90_DEGREES
//#define IMU_Z_180_DEGREES


/* IMU温控（对应定时器的ARR值请设置为10000-1）*/
#define IMU_TEMP_TIM             htim10       //用于温控产生PWM的定时器
#define IMU_TEMP_TIM_CHANNEL     TIM_CHANNEL_1//用于温控产生PWM的定时器通道
#define IMU_TEMP_TARGET          40           //IMU目标设定温度                                  
#define IMU_TEMP_PID_KP          1000.0f      //比例
#define IMU_TEMP_PID_KI          250.0f       //积分
#define IMU_TEMP_PID_KD          100.0f       //微分
#define IMU_TEMP_PID_MAX_IOUT    1500         //积分输出限幅
#define IMU_TEMP_PID_MAX_OUT     5500         //输出限幅（不能定过高，否则计算或者通信出错时输出过高值可能会烧IMU）
#define IMU_TEMP_PID_FEEDFORWARD 1500         //前馈（该值应该基本等于略小于维持恒温时的PID输出值）

/* IMU校准 */
#define GX_OFFSET           0.00156300364          //绕X轴角速度零偏
#define GY_OFFSET			-0.000191250176			//绕Y轴角速度零偏
#define GZ_OFFSET			-0.00274011702 			//绕Z轴角速度零偏
#define G_REAL  			9.8f                    //当地真实的重力加速度
#define ACCEL_SCALE         1.00258958              //纠正加速度映射
#define YAW_CHEAT           0.0f                    //yaw轴角速度归零范围(不需要可以直接注释后者给0)


#define IMU_TASK_PERIOD 1//单位ms
/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/
typedef struct
{
	float gyro_offset[3];  //x,y,z角速度零偏
	float accel_scale;    //加速度偏差
	
	float gyro_raw[3];    //原始x,y,z角速度
	float accel_raw[3];   //原始x,y,z加速度
	float gyro_last[3];   //上一次低通滤波后x,y,z角速度
	float accel_last[3];  //上一次低通滤波后x,y,z加速度
	float gyro[3];        //低通滤波后绕x,y,z角速度
	float accel[3];       //低通滤波后x,y,z加速度（物体坐标系）
	float accel_n[3];     //低通滤波后x,y,z加速度（世界坐标系）
	float temperate;      //IMU温度
    float yaw;            //偏航角yaw（-PI~PI）
	float yaw_last;       //上一次的偏航角yaw
	float yaw_total;      //总的yaw轴转过的角度	
	float pitch;          //俯仰角pitch（-PI/2~PI/2）
	float roll;           //翻滚角roll（-PI~PI）
	int32_t cnt;          //用来记录Z轴旋转过的圈数,顺时针转半圈则+1，逆时针转半圈则-1，用于yaw的连续变化
}IMU_t;//解算得到的角都为弧度制

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/
extern IMU_t IMU;

/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/

#endif


