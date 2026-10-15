#ifndef __JOINT_CONTROL_H__
#define __JOINT_CONTROL_H__

#include "motor_def.h"
#include "can.h"

// 关节电机控制指令发送
#define Joint_Torque_Control(CANID, Torque) DM4340_MIT_Control(&hcan1, CANID, 0.0f, 0.0f, 0.0f, Torque*0.0f, Torque)

// 因为正对关节电机，返回编码角度逆时针转为正，顺时针为负
// 由于机械结构设计的缺陷，前后腿最好不要往中间转，容易卡到
// 对关节电机转动正负的纠正系数（左右的电机是对称安装，正负相反）
#define ROTATE_REV  -1.0f
#define ROTATE_SYN   1.0f

#define UP      (-1.0f) // 腿趋于直立时要乘的系数，因为关节电机将腿自然下垂时标为零位，给的限位是零位到腿往外伸90°，所以站立的时候就是减
#define DOWN    (1.0f)  // 与UP同理，DOWN就是加

#define GROWTH_FACTOR	0.008f      // 增量系数，这个值给大一点点扭腰模式就能扭起来，不然就当平衡模式用
#define Blance_Z_TH     3.0f        // 关节电机一侧倾斜Z分量阈值
#define JOINT_L_R_DISTANCE   390.0f // 左右关节电机距离
#define JOINT_F_B_DISTANCE   260.0f // 前后关节电机距离
#define JOINT_IMU_HIGHT      32.0f  // 关节电机与IMU距离的Z轴分量
#define LEG_LENGTH           130.0f // 腿长

#define Joint_Init_POS		 0.5f   // 关节电机初始化角度
#define Joint_Step_Init_Pos  0.0f   // 关节电机上台阶前初始化角度

void Joint_Motor_PID_Init(void);        // PID初始化

void Joint_Motor_Zero_Position(void);       // 关节电机设零点
void Joint_Motor_Enable(void);              // 关节电机使能
void Joint_Motor_Control(void);             // 关节电机控制
uint8_t Joint_Motor_Enable_Dectect(void);   // 关节电机使能检测

uint8_t Balance_Pos_Init(void);            // 平衡模式位置初始化
void Step_Pos_Init(void);               // 上台阶模式位置初始化
void TwistFB_Pos_Init(void);            // 前后摇模式位置初始化
void TwistLR_Pos_Init(void);            // 左右摇模式位置初始化

void Joint_Slant_Z_Calc(float pitch, float roll);   // 倾斜Z分量计算
void Balance_Control_Calc(void);                    // 平衡控制目标角度获取

void Remote_Data_Get(float ch);                     // 获取遥控器数据
void Hight_Adjust_Calc(void);                       // 高度调整目标角度获取

void Step_Climb_Calc(uint8_t Climbing_State, float pitch);       // 上台阶目标角度获取

void Twist_Control_Calc(uint8_t slant_state);       // 扭腰控制目标角度获取

#endif
