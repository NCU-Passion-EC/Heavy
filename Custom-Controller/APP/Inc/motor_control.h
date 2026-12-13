#ifndef __MOTOR_CONTROL_H
#define __MOTOR_CONTROL_H

#include "motor_config.h"
#include "bsp_can.h"

#define GM6020_Control(x)	GM6020_Torque_Control(&hcan2, GM6020_MOTOR_CANID, x, 0, 0, 0)
#define M2006_Control(x)	M2006_Torque_Control(&hcan2, M2006_MOTOR_CANID, x, 0, 0, 0)
#define M3508_Control(x1,x2,x3,x4)	M3508_Torque_Control(&hcan1, M3508_MOTOR_CANID, x1, x2, x3, x4)	

#define PITCH_COMP_NUM  3
#define PITCH1_LOADING	0.450f	// pitch1的负载(不包括pitch1电机)，算上pitch2电机质量，不包括pitch2和pitch3负载，kg
#define PITCH2_LOADING	0.320f	// pitch2的负载(不包括pitch2电机)，算上pitch3电机质量，不包括pitch3负载，kg
#define PITCH3_LOADING	0.140f	// pitch3的负载(不包括pitch3电机)，kg

#define PITCH1_2_LENGTH	0.146f	// 杆1的长度，m
#define PITCH2_3_LENGTH	0.084f	// 杆2的长度，m
#define PITCH1_Z1_DISTANCE	0.123f	// pitch1轴到负载质心的距离，m
#define PITCH2_Z2_DISTANCE	0.041f	// pitch2轴到负载质心的距离，m
#define PITCH3_Z3_DISTANCE	0.040f	// pitch3轴到负载质心的距离，m

#define PITCH1_INIT_ANGLE	0.161f	// pitch1杆自然放置时与水平面的夹角，rad
#define PITCH1_2_INIT_ANGLE	0.161f	// pitch1杆和pitch2杆自然放置时的夹角，rad
#define PITCH2_3_INIT_ANGLE	3.491f	// pitch2杆和pitch3杆自然放置时的夹角，rad

/* 偏转角：与 Manipulator/APP/Inc/motor_control.h 保持同源（同一版机械设计）。
   两文件参数必须一起评审变更，勿只改一边。 */
#define PITCH1_Z1_DEFLECTION	0.000f	// pitch1轴到负载质心连线与pitch1轴和pitch2轴连线的偏移角，rad
#define PITCH2_Z2_DEFLECTION	0.000f	// pitch2轴到负载质心连线与pitch2轴和pitch3轴连线的偏移角，rad

typedef struct
{
    float pitch1;
    float pitch2;
    float pitch3;
} tor_comp_t;

void Motor_PID_Init(void);
void FreeMode_Pos_Set(void);
void LockMode_Pos_Set(void);
void Lock_Pos_Get(void);
void Motor_Control(void);

#endif
