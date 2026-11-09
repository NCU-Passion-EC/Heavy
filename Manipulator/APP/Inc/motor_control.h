#ifndef __MOTOR_CONTROL_H
#define __MOTOR_CONTROL_H

#include "motor_config.h"
#include "mode_manager.h"
#include "fdcan.h"

#define Yaw_Torque_Control(x)      DM4340_Torque_Damp_Control(&hfdcan1,YAW_CANID,Motor_State.Yaw*x,Motor_State.Yaw*0.1f)
#define Pitch1_Torque_Control(x,y) DM8009_Torque_Damp_Control(&hfdcan1,PITCH1_CANID,Motor_State.Pitch1*x+y,Motor_State.Pitch1*0.1f) // y为补偿值
#define Pitch2_Torque_Control(x,y) DM4340_Torque_Damp_Control(&hfdcan1,PITCH2_CANID,Motor_State.Pitch2*x+y,Motor_State.Pitch2*0.1f)
#define Pitch3_Torque_Control(x,y) DM4310_Torque_Damp_Control(&hfdcan2,PITCH3_CANID,Motor_State.Pitch3*x+y,Motor_State.Pitch3*0.1f)
#define Roll1_Torque_Control(x)    DM4310_Torque_Damp_Control(&hfdcan2,ROLL1_CANID,Motor_State.Roll1*x,Motor_State.Roll1*0.1f)
#define Tail_Torque_Control(x,y)   M2006_Torque_Control(&hfdcan2,M2006_CANID,Motor_State.Roll2*x,Motor_State.Clamp*y,0,0)

#define PITCH_COMP_NUM  3
#define PITCH1_LOADING	0.450f	// pitch1的负载(不包括pitch1电机)，算上pitch2电机质量，不包括pitch2和pitch3负载，kg
#define PITCH2_LOADING	0.320f	// pitch2的负载(不包括pitch2电机)，算上pitch3电机质量，不包括pitch3负载，kg
#define PITCH3_LOADING	0.140f	// pitch3的负载(不包括pitch3电机)，kg

#define PITCH1_2_LENGTH	0.146f	// pitch1和pitch2的轴心距，m
#define PITCH2_3_LENGTH	0.084f	// pitch2和pitch3的轴心距，m

#define PITCH1_Z1_DISTANCE	0.123f	// pitch1轴到负载质心的距离，m
#define PITCH2_Z2_DISTANCE	0.041f	// pitch2轴到负载质心的距离，m
#define PITCH3_Z3_DISTANCE	0.040f	// pitch3轴到负载质心的距离，m

#define PITCH1_INIT_ANGLE	0.161f	// pitch1杆自然放置时与水平面的夹角，rad
#define PITCH1_2_INIT_ANGLE	0.161f	// pitch1杆和pitch2杆自然放置时的夹角，rad
#define PITCH2_3_INIT_ANGLE	3.491f	// pitch2杆和pitch3杆自然放置时的夹角，rad

#define PITCH1_Z1_DEFLECTION	0.000f	// pitch1轴到负载质心连线与pitch1轴和pitch2轴连线的偏移角，rad
#define PITCH2_Z2_DEFLECTION	0.000f	// pitch2轴到负载质心连线与pitch2轴和pitch3轴连线的偏移角, rad

extern void Motor_Control(void);

#endif
