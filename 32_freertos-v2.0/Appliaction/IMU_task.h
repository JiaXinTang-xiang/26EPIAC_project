#ifndef IMU_TASK_H
#define IMU_TASK_H

#include "bsp.h"
#include "jy62_feedback.h"

/* ============ JY62 (维特智能 IMU) 任务与解析 ============ */

/* JY62 数据解算 */
void JY62_Get_Angle(void);
void JY62_Get_Angacc(void);
void JY62_Get_Lineacc(void);
void JY62_Get_All(void);

/* JY62 接收解析 (UART6 回调入口) 与读取任务 */
void JY62_Callback(uint8_t *Buffer, uint16_t Length);
void JY62_Read_Task(void *pvParameters);

int data_test(uint8_t data[]);

/* JY62 角度数据结构 */
typedef struct {
 fp32 Roll;
 fp32 Roll_2;
 fp32 Pitch;
 fp32 Pitch_2;
 fp32 Yaw;
 fp32 Yaw_2;
}angle;

/* JY62 角速度数据结构 */
typedef struct {
 fp32 Wx;
 fp32 Wx_2;
 fp32 Wy;
 fp32 Wy_2;
 fp32 Wz;
 fp32 Wz_2;
}angacc;

/* JY62 线加速度数据结构 */
typedef struct {
 fp32 Ax;
 fp32 Ax_2;
 fp32 Ay;
 fp32 Ay_2;
 fp32 Az;
 fp32 Az_2;
}lineacc;

extern angle Xreadangle;
extern angacc Xreadangacc;
extern lineacc Xreadlineacc;

/* 最近一次校验通过的0x53角度帧时刻；航向控制据此拒绝过期IMU数据。 */
extern volatile uint8_t JY62_AngleValid;
extern volatile uint32_t JY62_LastAngleTick;
extern volatile uint32_t jy62_overrun_count;

/* JY62 数据包缓冲区 */
extern uint8_t Serial_RxPacket[];
extern uint8_t Serial_RxPacket2[];
extern uint8_t Serial_RxPacket3[];

extern uint8_t RCRSerial_RxPacket[];
extern uint8_t RCRSerial_RxPacket2[];
extern uint8_t RCRSerial_RxPacket3[];

/* 接收完成标志 (定义于 Hardware/JY62.c, 供 Serial_GetRxFlag 使用) */
extern uint8_t Serial_RxFlag;

#endif
