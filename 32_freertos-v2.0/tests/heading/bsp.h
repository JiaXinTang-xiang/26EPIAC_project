#ifndef HEADING_HOST_BSP_H
#define HEADING_HOST_BSP_H
#include "main.h"
#include "can_driver.h"
typedef uint8_t u8;
typedef uint32_t TickType_t;
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct { float Pitch, Roll, Yaw; } HostAngle;
extern HostAngle Xreadangle;
extern uint8_t JY62_AngleValid;
extern uint32_t JY62_LastAngleTick;
#define ROSE_DEBUG_OLED 1
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
TickType_t xTaskGetTickCount(void);
uint32_t HAL_GetTick(void);
void vTaskDelayUntil(TickType_t *last, TickType_t period);
HAL_StatusTypeDef StepMotor_GetPosition(u8 id, int32_t *value);
HAL_StatusTypeDef StepMotor_GetSpeed(u8 id, int16_t *value);
HAL_StatusTypeDef StepMotor_SpeedMode_Run(u8 id, u8 dir, u8 acc, float speed);
HAL_StatusTypeDef StepMotor_ReadPosition_Request(u8 id);
HAL_StatusTypeDef StepMotor_ReadSpeed_Request(u8 id);
void StepMotor_ParseReply(const CAN_Message_t *msg);
void OLED_show_line(uint8_t row, const char *text);
#include "PID_control.h"
#endif
