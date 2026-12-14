#ifndef _STEER_CONTROL_H_
#define _STEER_CONTROL_H_

#include "steer_config.h"
#include "stm32h7xx_hal.h"
#include "tim.h"

void Steer_Init(void);
void Steer_Claw_Open(void);
void Steer_Claw_Work_Open(void);
void Steer_Claw_Close(void);
void Steer_Turntable_One(void);
void Steer_Turntable_Two(void);
void Steer_Turntable_Three(void);
void Light_On(void);
void Light_Close(void);

#endif
