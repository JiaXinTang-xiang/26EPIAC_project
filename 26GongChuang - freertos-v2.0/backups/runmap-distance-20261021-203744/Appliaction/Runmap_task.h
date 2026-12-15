#ifndef _RUNMAP_TASK_H
#define _RUNMAP_TASK_H

#include "bsp.h"
extern volatile uint32_t runmap_overrun_count;

extern uint8_t flag;
void Runmap_task(void *pvParameters);
	
#endif  // _RUNMAP_TASK_H
