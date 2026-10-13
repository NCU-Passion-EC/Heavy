#include "Wheel_Control.h"
#include "pid.h"

Chassis_Speed_t Chassis_Speed;
pid_t Wheel_Motor_PID[NUM_OF_Wheel];
pid_t Track_Motor_PID[NUM_OF_TRACK];
float Wheel_Motor_SPSET[NUM_OF_Wheel];
float Track_Motor_SPSET[NUM_OF_TRACK];


/**
  * @brief			麦轮解算：四个麦轮速度是通过三个参数计算出来的
  * @param[out]		wheel_speed: 四个麦轮速度
  * @param[in]		Vx_set: 横向速度
					Vy_set: 纵向速度
	                Wz_set: 旋转速度	                
  * @retval				none
*/
void Chassis_Vector_To_Mecanum_Wheel_Speed(Chassis_Speed_t *chassis_speed)
{
	//左手系，底盘正对的方向是y
	Wheel_Motor_SPSET[LF_Wheel_MOTOR] = -chassis_speed->Vx_set - chassis_speed->Vy_set - chassis_speed->Wz_set;
	Wheel_Motor_SPSET[RF_Wheel_MOTOR] = -chassis_speed->Vx_set + chassis_speed->Vy_set - chassis_speed->Wz_set;
	Wheel_Motor_SPSET[RR_Wheel_MOTOR] = chassis_speed->Vx_set + chassis_speed->Vy_set - chassis_speed->Wz_set;
	Wheel_Motor_SPSET[LR_Wheel_MOTOR] = chassis_speed->Vx_set - chassis_speed->Vy_set - chassis_speed->Wz_set;
}

void Wheel_Motor_PID_Init(void)
{
    for (int i = 0; i < NUM_OF_Wheel; i++)
    {
        PID_Param_Init(&Wheel_Motor_PID[i], POSITION_PID, 10000.0f, 500.0f, 5.0f, 0.01f, 0.2f);
    }
    for (int i = 0; i < NUM_OF_TRACK; i++)
    {
        PID_Param_Init(&Track_Motor_PID[i], POSITION_PID, 10000.0f, 500.0f, 5.0f, 0.01f, 0.2f);
    }
}

void Wheel_Motor_Control(void)
{
    Chassis_Vector_To_Mecanum_Wheel_Speed(&Chassis_Speed);
    Track_Motor_SPSET[L_TRACK_MOTOR] =  Chassis_Speed.Vy_set * 1.5 + Chassis_Speed.Wz_set * 1.5;
    Track_Motor_SPSET[R_TRACK_MOTOR] = -Chassis_Speed.Vy_set * 1.5 + Chassis_Speed.Wz_set * 1.5;
    for (int i = 0; i < NUM_OF_Wheel; i++)
    {
        PID_Calc(&Wheel_Motor_PID[i], Wheel_Motor[i].speed_rpm, Wheel_Motor_SPSET[i]);
    }
    for (int i = 0; i < NUM_OF_TRACK; i++)
    {
        PID_Calc(&Track_Motor_PID[i], Track_Motor[i].speed_rpm, Track_Motor_SPSET[i]);
    }

    M3508_Current_Control(&hcan2, WHEEL_CONTROL_ID, Wheel_Motor_PID[LF_Wheel_MOTOR].pos_out,    \
                                                    Wheel_Motor_PID[RF_Wheel_MOTOR].pos_out,    \
                                                    Wheel_Motor_PID[RR_Wheel_MOTOR].pos_out,    \
                                                    Wheel_Motor_PID[LR_Wheel_MOTOR].pos_out);
    M3508_Current_Control(&hcan2, TRACK_CONTROL_ID, Track_Motor_PID[L_TRACK_MOTOR].pos_out,    \
                                                    Track_Motor_PID[R_TRACK_MOTOR].pos_out,0,0);
}
