#ifndef __MODE_TASK_H
#define __MODE_TASK_H

#define MODE_TASK_PERIOR 4

typedef enum
{
	DISABLE_MODE,
	CUSTOM_MODE,
	REMOTE_MODE,
} Control_Mode_Enum;

extern Control_Mode_Enum Control_Mode;

#endif
