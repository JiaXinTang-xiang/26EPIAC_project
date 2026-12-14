#ifndef RUNMAP_HOST_BSP_H
#define RUNMAP_HOST_BSP_H
/* 电脑硬件替身，不加入Keil；控制器/跑图/协议解析均编译工程真实源码。 */
#include "main.h"
#include "can_driver.h"
#include "jy62_feedback.h"
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef float fp32;
typedef uint8_t bool_t;
typedef uint32_t TickType_t;
#ifndef JY62_REAL_FEEDBACK_TEST
typedef struct { float Pitch, Roll, Yaw; } HostAngle;
extern HostAngle Xreadangle;
extern uint8_t JY62_AngleValid;
extern uint32_t JY62_LastAngleTick;
#endif // 实际IMU解析回归使用IMU_task.h中的真实结构，非板上配置开关
extern CAN_HandleTypeDef hcan1;
#ifndef ROSE_DEBUG_OLED
#define ROSE_DEBUG_OLED 1
#endif
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#define taskSCHEDULER_RUNNING 2
int xTaskGetSchedulerState(void);
void vTaskDelay(TickType_t period);
TickType_t xTaskGetTickCount(void);
void vTaskDelayUntil(TickType_t *last, TickType_t period);
void OLED_show_line(uint8_t row, const char *text);
#include "PID_control.h"
#include "stepmotor.h"
#endif
