#ifndef __MODE_MANAGER_H__
#define __MODE_MANAGER_H__

typedef enum
{
	FREE_MODE,	// 手动调整位置
	LOCK_MODE,	// 锁定当前位置	
} ControlMode_e;

void Mode_Update(void);
ControlMode_e Mode_GetCurrentMode(void);

#endif
