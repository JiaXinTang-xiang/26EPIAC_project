#ifndef _START_TASK_H_
#define _START_TASK_H_

#include "stm32h7xx_it.h"

#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>

#include "Command_control.h"
#include "fdcan.h"
#include "Radar_reveice.h"
#include "imu_attitude.h"
#include "hwt101.h"
#include "localization.h"
#include "field_navigation.h"
#include "mission_route_runtime.h"

void freertos_start(void);

extern volatile uint8_t g_key_pressed;

#endif
