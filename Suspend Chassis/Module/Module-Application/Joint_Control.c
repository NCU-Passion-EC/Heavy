#include "Joint_Control.h"
#include "pid.h"
#include "arm_math.h"

// 关节电机位置限幅
#define Limit_Range(x, min, max) ((x) < (min) ? (min) : ((x) > (max) ? (max) : (x)))

pid_t Joint_Motor_PID[NUM_OF_JOINT];    // 关机电机PID结构体
float Joint_Motor_POSET[NUM_OF_JOINT];  // 关节电机目标角度数组
float Joint_Z_Dis[NUM_OF_JOINT];        // 关节倾斜Z轴分量数组
float Joint_Adjust_Angle[NUM_OF_JOINT]; // 关节电机目标角度调整量数组
float Joint_HAdjust_Rate;               // 高度调节模式下的高度调节速率

/********************************************************************************************************/
/******************************************* PID初始化部分 ***********************************************/
/**
* @brief:      	关节电机PID初始化
* @param[in]:   none
* @retval:     	none
* @details:    	四个关节电机采用同一套PID参数
**/
void Joint_Motor_PID_Init(void)
{
    for (int i = 0; i < NUM_OF_JOINT; i++)
    {
        PID_Improve_Param_Init(&Joint_Motor_PID[i], 12.0f, 1.0f, 20.0f, 40.0f, 0.0f, 1.0f);
    }
}
/******************************************* PID初始化部分 ***********************************************/
/********************************************************************************************************/


/*****************************************************************************************************/
/******************************************* 关节电机控制 *********************************************/
/**
* @brief:      	关节电机DM4340P标零点
* @param[in]:   none
* @retval:     	none
* @details:    	none
* @attention:   用完记得注释
**/
void Joint_Motor_Zero_Position(void)
{
    for (int i = 0; i < NUM_OF_JOINT; i++)
    {
        DM4340P_SetZeroPosition(&hcan1, LF_JOINT_MOTOR_CANID + i);
    }
}

/**
* @brief:      	关节电机DM4340P使能
* @param[in]:   none
* @retval:     	none
* @details:    	none
* @attention:   none
**/
void Joint_Motor_Enable(void)
{
    for (int i = 0; i < NUM_OF_JOINT; i++)
    {
		if(Joint_Motor[i].Error == 0)
			DM4340P_Enable(&hcan1, LF_JOINT_MOTOR_CANID + i);
    }
}

/**
* @brief:      	关节电机DM4340P扭矩控制
* @param[in]:   none
* @retval:     	none
* @details:    	none
* @attention:   none
**/
void Joint_Motor_Control(void)
{
    for (int i = 0; i < NUM_OF_JOINT; i++)
    {
        PID_Improve_Calc(&Joint_Motor_PID[i], Joint_Motor[i].Pos_Total, Joint_Motor[i].Vel, Joint_Motor_POSET[i]);
        Joint_Torque_Control(LF_JOINT_MOTOR_CANID + i, Joint_Motor_PID[i].pos_out);
//		Joint_Torque_Control(LF_JOINT_MOTOR_CANID + i, 0);
    }
}

/**
* @brief:      	关节电机DM4340P使能检测
* @param[in]:   none
* @retval:     	1：全都使能
                0：有电机未使能
* @details:    	none
* @attention:   none
**/
uint8_t Joint_Motor_Enable_Dectect(void)
{
	if (Joint_Motor[LF_JOINT_MOTOR].Error == 1 && Joint_Motor[RF_JOINT_MOTOR].Error == 1 && \
		Joint_Motor[RR_JOINT_MOTOR].Error == 1 && Joint_Motor[LR_JOINT_MOTOR].Error == 1)
		 return 1;
	else return 0;
}
/********************************************* 关节电机控制 *******************************************/
/*****************************************************************************************************/


/*****************************************************************************************************/
/********************************************* 模式角度初始化 *****************************************/
/**
* @brief:      	平衡模式位置初始化
* @param[in]:   none
* @retval:     	none
* @details:    	none
* @attention:   none
**/
uint8_t Balance_Pos_Init(void)
{
    for (int i = 0; i < NUM_OF_JOINT; i++)
    {
        // Joint_Motor_POSET[i] += (Joint_Motor_POSET[i] < (i%2==0 ? ROTATE_REV : ROTATE_SYN) * Joint_Init_POS ? GROWTH_FACTOR : -GROWTH_FACTOR);
        // Joint_Adjust_Angle[i] += (Joint_Adjust_Angle[i] < (i%2==0 ? ROTATE_REV : ROTATE_SYN) * Joint_Init_POS ? GROWTH_FACTOR : -GROWTH_FACTOR);
        Joint_Motor_POSET[i] = (i%2==0 ? ROTATE_REV : ROTATE_SYN) * Joint_Init_POS;
        Joint_Adjust_Angle[i] = Joint_Init_POS;
    }
    if (fabs(Joint_Motor[LF_JOINT_MOTOR].Pos + Joint_Init_POS) < 0.1f)
        return 1;
    else
        return 0;
}

/**
* @brief:      	上台阶模式位置初始化
* @param[in]:   none
* @retval:     	none
* @details:    	none
* @attention:   none
**/
void Step_Pos_Init(void)
{
    for (int i = 0; i < NUM_OF_JOINT; i++)
    {
        Joint_Motor_POSET[i] = (i%2==0 ? ROTATE_REV : ROTATE_SYN) * Joint_Step_Init_Pos;
    }
}

/**
* @brief:      	前后摇模式位置初始化
* @param[in]:   none
* @retval:     	none
* @details:    	none
* @attention:   none
**/
void TwistFB_Pos_Init(void)
{
    Joint_Motor_POSET[LF_JOINT_MOTOR] = -1.2;
    Joint_Motor_POSET[RF_JOINT_MOTOR] =  1.2;
    Joint_Motor_POSET[RR_JOINT_MOTOR] = -0.2;
    Joint_Motor_POSET[LR_JOINT_MOTOR] =  0.2;
}

/**
* @brief:      	左右扭模式位置初始化
* @param[in]:   none
* @retval:     	none
* @details:    	none
* @attention:   none
**/
void TwistLR_Pos_Init(void)
{
    Joint_Motor_POSET[LF_JOINT_MOTOR] = -1.2;
    Joint_Motor_POSET[RF_JOINT_MOTOR] =  0.2;
    Joint_Motor_POSET[RR_JOINT_MOTOR] = -0.2;
    Joint_Motor_POSET[LR_JOINT_MOTOR] =  1.2;
}
/*****************************************************************************************************/
/********************************************* 模式角度初始化 *****************************************/


/*****************************************************************************************************/
/********************************************* 目标角度处理 *******************************************/

/********************************************* 限幅 **********************************************/
/**
* @brief:      	常用关节电机限幅
* @param[in]:   none
* @retval:     	none
* @details:    	none
* @attention:   none
**/
void Joint_Motor_POSET_Limit(void)
{
    Joint_Motor_POSET[LF_JOINT_MOTOR] = Limit_Range(Joint_Motor_POSET[LF_JOINT_MOTOR], -1.7f, 0.0f);
    Joint_Motor_POSET[RF_JOINT_MOTOR] = Limit_Range(Joint_Motor_POSET[RF_JOINT_MOTOR], -0.0f, 1.7f);
    Joint_Motor_POSET[RR_JOINT_MOTOR] = Limit_Range(Joint_Motor_POSET[RR_JOINT_MOTOR], -1.7f, 0.0f);
    Joint_Motor_POSET[LR_JOINT_MOTOR] = Limit_Range(Joint_Motor_POSET[LR_JOINT_MOTOR], -0.0f, 1.7f);
}

/**
* @brief:      	上台阶模式下关节电机限幅
* @param[in]:   none
* @retval:     	none
* @details:    	none
* @attention:   none
**/
void Joint_Climb_POS_Limit(void)
{
    Joint_Motor_POSET[LF_JOINT_MOTOR] = Limit_Range(Joint_Motor_POSET[LF_JOINT_MOTOR], -1.70f, 1.70f);
    Joint_Motor_POSET[RF_JOINT_MOTOR] = Limit_Range(Joint_Motor_POSET[RF_JOINT_MOTOR], -1.70f, 1.70f);
    Joint_Motor_POSET[RR_JOINT_MOTOR] = Limit_Range(Joint_Motor_POSET[RR_JOINT_MOTOR], -1.70f, 1.70f);
    Joint_Motor_POSET[LR_JOINT_MOTOR] = Limit_Range(Joint_Motor_POSET[LR_JOINT_MOTOR], -1.70f, 1.70f);
}
/********************************************* 限幅 **********************************************/

/******************************************* 平衡模式 ********************************************/
/**
* @brief:      	倾斜Z轴分量计算
* @param[in]:   float pitch: IMU返回的Pitch值
                float roll:  IMU返回的roll值
* @retval:     	none
* @details:    	none
* @attention:   none
**/
void Joint_Slant_Z_Calc(float pitch, float roll)
{
	static float pitch_filt = 0, roll_filt = 0;
	pitch_filt += 0.3f * (pitch - pitch_filt);
	roll_filt  += 0.3f * (roll  - roll_filt);
	
	float z_raw[NUM_OF_JOINT];
	z_raw[LF_JOINT_MOTOR] = (JOINT_F_B_DISTANCE/2)*arm_sin_f32(pitch_filt) -   			  \
                (JOINT_L_R_DISTANCE/2)*arm_sin_f32(roll_filt)*arm_cos_f32(pitch_filt) +   \
                JOINT_IMU_HIGHT*(arm_cos_f32(roll_filt)*arm_cos_f32(pitch_filt) - 1);
	
    z_raw[RF_JOINT_MOTOR] = (JOINT_F_B_DISTANCE/2)*arm_sin_f32(pitch_filt) -   			  \
                (-JOINT_L_R_DISTANCE/2)*arm_sin_f32(roll_filt)*arm_cos_f32(pitch_filt) +  \
                JOINT_IMU_HIGHT*(arm_cos_f32(roll_filt)*arm_cos_f32(pitch_filt) - 1);
	
    z_raw[RR_JOINT_MOTOR] = (-JOINT_F_B_DISTANCE/2)*arm_sin_f32(pitch_filt) -  			  \
                (-JOINT_L_R_DISTANCE/2)*arm_sin_f32(roll_filt)*arm_cos_f32(pitch_filt) +  \
                JOINT_IMU_HIGHT*(arm_cos_f32(roll_filt)*arm_cos_f32(pitch_filt) - 1);
	
    z_raw[LR_JOINT_MOTOR] = (-JOINT_F_B_DISTANCE/2)*arm_sin_f32(pitch_filt) -   		  \
				(JOINT_L_R_DISTANCE/2)*arm_sin_f32(roll_filt)*arm_cos_f32(pitch_filt) +   \
                JOINT_IMU_HIGHT*(arm_cos_f32(roll_filt)*arm_cos_f32(pitch_filt) - 1);
	
	for (int i = 0; i < NUM_OF_JOINT; i++)
	{
        Joint_Z_Dis[i] += 0.4f * (z_raw[i] - Joint_Z_Dis[i]);
    }
}

/**
* @brief:      	平衡控制时的关节电机目标位置获取
* @param[in]:   none
* @retval:     	none
* @details:    	none
* @attention:   none
**/
void Balance_Control_Calc(void)
{
    if(fabs(Joint_Z_Dis[LF_JOINT_MOTOR]) < Blance_Z_TH && fabs(Joint_Z_Dis[RF_JOINT_MOTOR]) < Blance_Z_TH &&
       fabs(Joint_Z_Dis[RR_JOINT_MOTOR]) < Blance_Z_TH && fabs(Joint_Z_Dis[LR_JOINT_MOTOR]) < Blance_Z_TH)
    {
		for(int i = 0; i < NUM_OF_JOINT; i++)
		{
//            Joint_Adjust_Angle[i] = acosf(Limit_Range(arm_cos_f32(Joint_Init_POS) - Joint_Z_Dis[i]/LEG_LENGTH, -1.0f, 1.0f));
			Joint_Adjust_Angle[i] = Joint_Adjust_Angle[i];
		}
    }
    else
    {
        for(int i = 0; i < NUM_OF_JOINT; i++)
        {
            Joint_Adjust_Angle[i] = acosf(Limit_Range(arm_cos_f32(fabs(Joint_Motor[i].Pos)) - Joint_Z_Dis[i]/LEG_LENGTH, -1.0f, 1.0f));
        }
    }

    for (int i = 0; i < NUM_OF_JOINT; i++)
    {
        Joint_Motor_POSET[i] = (i%2==0 ? ROTATE_REV : ROTATE_SYN) * Joint_Adjust_Angle[i];
    }
    Joint_Motor_POSET_Limit();
}
/********************************************* 平衡模式 **********************************************/

/********************************************* 高度调节模式 **********************************************/
/**
* @brief:      	获取遥控器通道值
* @param[in]:   none
* @retval:     	none
* @details:    	none
* @attention:   其实可以直接用遥控器传回的值，但是我不想耦合，这里就用一个函数读值
**/
void Remote_Data_Get(float ch)
{
    Joint_HAdjust_Rate = ch;
}

/**
* @brief:      	机身高度调节时的关节电机目标位置获取
* @param[in]:   none
* @retval:     	none
* @details:    	none
* @attention:   none
**/
void Hight_Adjust_Calc(void)
{
    for (int i = 0; i < NUM_OF_JOINT; i++)
    {
        Joint_Motor_POSET[i] += (i%2==0 ? ROTATE_SYN : ROTATE_REV) * Joint_HAdjust_Rate / 250;
    }
    Joint_Motor_POSET_Limit();
}
/********************************************* 高度调节模式 **********************************************/

/********************************************* 上台阶模式 **********************************************/
/**
* @brief:      	上台阶时的关节电机目标位置获取
* @param[in]:   uint8_t Climbing_State： 上台阶的阶段状态
* @retval:     	none
* @details:    	none
* @attention:   none
**/
void Step_Climb_Calc(uint8_t Climbing_State, float pitch)
{
    switch (Climbing_State)
    {
        case 0x00: 
            for (int i = 0; i < NUM_OF_JOINT; i++)
            {
                Joint_Motor_POSET[i] += (Joint_Motor_POSET[i] < (i%2==0 ? ROTATE_REV : ROTATE_SYN) * 0.0f ? GROWTH_FACTOR : -GROWTH_FACTOR);
            }
            break;
        
        case 0x01:
            Joint_Motor_POSET[LF_JOINT_MOTOR] += ROTATE_SYN * GROWTH_FACTOR;
            Joint_Motor_POSET[RF_JOINT_MOTOR] += ROTATE_REV * GROWTH_FACTOR;
            if (Joint_Motor[LF_JOINT_MOTOR].Pos > 1.0f && Joint_Motor[RF_JOINT_MOTOR].Pos < -1.0f)
            {
                // 腿向后伸
                Joint_Motor_POSET[RR_JOINT_MOTOR] += ROTATE_REV * GROWTH_FACTOR;
                Joint_Motor_POSET[LR_JOINT_MOTOR] += ROTATE_SYN * GROWTH_FACTOR;
            }
            break;

        case 0x02:
            if (pitch > 0.65)
            {
                // 腿向前伸
                Joint_Motor_POSET[RR_JOINT_MOTOR] += ROTATE_SYN * GROWTH_FACTOR;
                Joint_Motor_POSET[LR_JOINT_MOTOR] += ROTATE_REV * GROWTH_FACTOR;
            }
            else if (pitch < 0.6)
            {
                // 腿向后伸
                Joint_Motor_POSET[RR_JOINT_MOTOR] += ROTATE_REV * GROWTH_FACTOR;
                Joint_Motor_POSET[LR_JOINT_MOTOR] += ROTATE_SYN * GROWTH_FACTOR;
            }
            break;

        case 0x03:
                Joint_Motor_POSET[LF_JOINT_MOTOR] += (Joint_Motor_POSET[LF_JOINT_MOTOR] < 0.0f ? GROWTH_FACTOR : -GROWTH_FACTOR);
                Joint_Motor_POSET[RF_JOINT_MOTOR] += (Joint_Motor_POSET[RF_JOINT_MOTOR] < 0.0f ? GROWTH_FACTOR : -GROWTH_FACTOR);

        default:
            break;
    }
    Joint_Climb_POS_Limit();
}
/********************************************* 上台阶模式 **********************************************/

/********************************************* 扭腰模式 **********************************************/
/**
* @brief:      	扭腰模式下的关节电机目标角度获取
* @param[in]:   uint8_t slant_state 倾斜的状态
* @retval:     	none
* @details:    	none
* @attention:   none
**/
void Twist_Control_Calc(uint8_t slant_state)
{
    switch (slant_state)
    {
        case 0x01: // 向roll的正向倾斜
            Joint_Motor_POSET[LF_JOINT_MOTOR] += ROTATE_REV * GROWTH_FACTOR * UP;
            Joint_Motor_POSET[RF_JOINT_MOTOR] += ROTATE_SYN * GROWTH_FACTOR * DOWN;
            Joint_Motor_POSET[RR_JOINT_MOTOR] += ROTATE_REV * GROWTH_FACTOR * DOWN;
            Joint_Motor_POSET[LR_JOINT_MOTOR] += ROTATE_SYN * GROWTH_FACTOR * UP;
            break;

        case 0x02: // 向roll的负向倾斜
            Joint_Motor_POSET[LF_JOINT_MOTOR] += ROTATE_REV * GROWTH_FACTOR * DOWN;
            Joint_Motor_POSET[RF_JOINT_MOTOR] += ROTATE_SYN * GROWTH_FACTOR * UP;
            Joint_Motor_POSET[RR_JOINT_MOTOR] += ROTATE_REV * GROWTH_FACTOR * UP;
            Joint_Motor_POSET[LR_JOINT_MOTOR] += ROTATE_SYN * GROWTH_FACTOR * DOWN;
            break;

        case 0x03: // 向pitch的正向倾斜
            Joint_Motor_POSET[LF_JOINT_MOTOR] += ROTATE_REV * GROWTH_FACTOR * DOWN;
            Joint_Motor_POSET[RF_JOINT_MOTOR] += ROTATE_SYN * GROWTH_FACTOR * DOWN;
            Joint_Motor_POSET[RR_JOINT_MOTOR] += ROTATE_REV * GROWTH_FACTOR * UP;
            Joint_Motor_POSET[LR_JOINT_MOTOR] += ROTATE_SYN * GROWTH_FACTOR * UP;
            break;

        case 0x04: // 向pitch的负向倾斜
            Joint_Motor_POSET[LF_JOINT_MOTOR] += ROTATE_REV * GROWTH_FACTOR * UP;
            Joint_Motor_POSET[RF_JOINT_MOTOR] += ROTATE_SYN * GROWTH_FACTOR * UP;
            Joint_Motor_POSET[RR_JOINT_MOTOR] += ROTATE_REV * GROWTH_FACTOR * DOWN;
            Joint_Motor_POSET[LR_JOINT_MOTOR] += ROTATE_SYN * GROWTH_FACTOR * DOWN;
            break;

        case 0x13: // 向roll正、pitch正倾斜，相当于右前方突起
            Joint_Motor_POSET[LF_JOINT_MOTOR] += ROTATE_REV * GROWTH_FACTOR * UP;
            Joint_Motor_POSET[RF_JOINT_MOTOR] += ROTATE_SYN * GROWTH_FACTOR * DOWN;
            Joint_Motor_POSET[RR_JOINT_MOTOR] += ROTATE_REV * GROWTH_FACTOR * UP;
            Joint_Motor_POSET[LR_JOINT_MOTOR] += ROTATE_SYN * GROWTH_FACTOR * UP;
            break;
        
        case 0x14: // 向roll正、pitch负倾斜，相当于右后方突起
            Joint_Motor_POSET[LF_JOINT_MOTOR] += ROTATE_REV * GROWTH_FACTOR * UP;
            Joint_Motor_POSET[RF_JOINT_MOTOR] += ROTATE_SYN * GROWTH_FACTOR * UP;
            Joint_Motor_POSET[RR_JOINT_MOTOR] += ROTATE_REV * GROWTH_FACTOR * DOWN;
            Joint_Motor_POSET[LR_JOINT_MOTOR] += ROTATE_SYN * GROWTH_FACTOR * UP;
            break;

        case 0x23: // 向roll负、pitch正倾斜，相当于左前方突起
            Joint_Motor_POSET[LF_JOINT_MOTOR] += ROTATE_REV * GROWTH_FACTOR * DOWN;
            Joint_Motor_POSET[RF_JOINT_MOTOR] += ROTATE_SYN * GROWTH_FACTOR * UP;
            Joint_Motor_POSET[RR_JOINT_MOTOR] += ROTATE_REV * GROWTH_FACTOR * UP;
            Joint_Motor_POSET[LR_JOINT_MOTOR] += ROTATE_SYN * GROWTH_FACTOR * UP;
            break;
        
        case 0x24: // 向roll负、pitch负倾斜，相当于左后方突起
            Joint_Motor_POSET[LF_JOINT_MOTOR] += ROTATE_REV * GROWTH_FACTOR * UP;
            Joint_Motor_POSET[RF_JOINT_MOTOR] += ROTATE_SYN * GROWTH_FACTOR * UP;
            Joint_Motor_POSET[RR_JOINT_MOTOR] += ROTATE_REV * GROWTH_FACTOR * UP;
            Joint_Motor_POSET[LR_JOINT_MOTOR] += ROTATE_SYN * GROWTH_FACTOR * DOWN;
            break;

        default:
            // for (int i = 0; i < NUM_OF_JOINT; i++)
            // {
            //     Joint_Motor_POSET[i] += (Joint_Motor_POSET[i] < (i%2==0 ? ROTATE_REV : ROTATE_SYN) * 0.5f ? GROWTH_FACTOR : -GROWTH_FACTOR);
            // }
            break;
    }
    Joint_Motor_POSET_Limit();
}
/********************************************* 扭腰模式 **********************************************/

/********************************************* 目标角度处理 *******************************************/
/*****************************************************************************************************/
