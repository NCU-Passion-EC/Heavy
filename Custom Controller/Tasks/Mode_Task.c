#include "Mode_Task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "gpio.h"
#include "bsp_usart.h"
#include "Motor_Control.h"
#include "Arm_Comm.h"
#include "tim.h"

#define ENCODER_RANGE  160	// 编码器计数上限

Control_Mode_enum Control_Mode = FREE_MODE;

static uint8_t key_last = 1;
static uint8_t key_stable = 1;
static uint32_t key_change_ms = 0;
static uint8_t tx_seq = 0;

static int32_t g_encoder_total = 0;    // 32位累计计数（正转加，反转减）
static uint16_t g_encoder_last = 0;    // 上次16位原始值

void Mode_Change(void);
void Clamp_Control_Set(void);
void Measure_SendTo_Arm(void);

void Mode_Task(void *argument)
{
	BSP_USART_Init();
	g_encoder_last = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
	TickType_t previousWakeTime = xTaskGetTickCount();
	
	for(;;)
	{	
		Clamp_Control_Set();
		Measure_SendTo_Arm();
		Mode_Change();
		switch(Control_Mode)
		{
			case FREE_MODE:
				FreeMode_Pos_Set();
				break;
			
			case LOCK_MODE:
				LockMode_Pos_Set();
				break;
			
			default:
				break;
		}
		
		vTaskDelayUntil(&previousWakeTime, MODE_TASK_PERIOR);
	}
}

void Mode_Change(void)
{
	uint8_t key_level = HAL_GPIO_ReadPin(GPIOI, GPIO_PIN_0);
	uint32_t now = HAL_GetTick();
	
	if(key_level != key_last)
	{
		key_last = key_level;
		key_change_ms = now;
		return;
	}
	if((now - key_change_ms) >= 20 && key_level != key_stable)
	{
		key_stable = key_level;
		if(key_level == GPIO_PIN_RESET)
		{
			Lock_Pos_Get();
			Control_Mode = !Control_Mode;
		}
	}
}

void Clamp_Control_Set(void)
{
	uint16_t current = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    int16_t delta = (int16_t)(current - g_encoder_last);

    if (delta != 0)
    {
		g_encoder_total += delta;
		if (g_encoder_total >  ENCODER_RANGE) g_encoder_total =  ENCODER_RANGE;
		if (g_encoder_total < -ENCODER_RANGE) g_encoder_total = -ENCODER_RANGE;
    }
	g_encoder_last = current;
	Clamp_TPos_Get(g_encoder_total, ENCODER_RANGE);
}

void Measure_SendTo_Arm(void)
{
//	uint8_t parity=0;
//	int16_t yaw_angle = (int16_t)(((Yaw_Motor.total_angle_rad - Yaw_Init_Angle)/coder2radian));
//	
//	Arm_Tx_Buffer[0] = 0xAA;
//	Arm_Tx_Buffer[1] = (uint8_t)( yaw_angle>> 8);
//	Arm_Tx_Buffer[2] = (uint8_t)(yaw_angle);
//	for(int i=0; i<ARM_TX_LEN-2; i++)
//	{
//		parity += Arm_Tx_Buffer[i];
//	}
//	Arm_Tx_Buffer[3] = parity;
//	Arm_Tx_Buffer[4] = 0xBB;
	static uint16_t cnt = 0;
	if(++cnt >= 50)
	{
		cnt = 0;
		Custom_Paking(Arm_Tx_Buffer, tx_seq++);
		DMA_USART_Tx_Data(&ARM_HUART, Arm_Tx_Buffer, ARM_TX_LEN);
	}
}
