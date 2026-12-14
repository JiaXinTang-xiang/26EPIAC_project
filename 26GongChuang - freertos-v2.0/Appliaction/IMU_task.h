#ifndef IMU_TASK_H
#define IMU_TASK_H

#include "bsp.h"
#include "jy62_feedback.h"

/* HWT101接USART6，当前115200/8N1；模块频率需单独配置并实测确认。
 * 初始化：UART_Init(&huart6, IMU_Callback, 512);
 * 创建一个IMU_Read_Task；控制任务调用IMU_GetFeedback取得度/度每秒快照。
 * 修改模块输出率不等于修改控制周期；上电后只建立一次路线角度基准。
 */
void IMU_Callback(uint8_t *buffer, uint16_t length);
void IMU_Read_Task(void *pvParameters);
void IMU_Get_Angle(void);
void IMU_Get_Angacc(void);
void IMU_Get_All(void);
void IMU_Get_Lineacc(void);

/* 旧调用方可继续编译；实际只有上面这一套实现。 */
#define JY62_Callback IMU_Callback
#define JY62_Read_Task IMU_Read_Task
#define JY62_Get_Angle IMU_Get_Angle
#define JY62_Get_Angacc IMU_Get_Angacc
#define JY62_Get_All IMU_Get_All
#define JY62_Get_Lineacc IMU_Get_Lineacc

/* 保留控制层的既有结构；HWT101只有Yaw有效，其余角度字段为0。 */
typedef struct {
 fp32 Roll;
 fp32 Roll_2;
 fp32 Pitch;
 fp32 Pitch_2;
 fp32 Yaw;
 fp32 Yaw_2;
}angle;

/* HWT101只有Wz有效，不把原始Z角速度误标成Wy。 */
typedef struct {
 fp32 Wx;
 fp32 Wx_2;
 fp32 Wy;
 fp32 Wy_2;
 fp32 Wz;
 fp32 Wz_2;
}angacc;

/* 旧接口兼容结构；HWT101不提供线加速度，不参与里程计。 */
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

/* 仅有效角度帧刷新接收时间；控制器仍通过已解码快照读取数据。 */
extern volatile uint8_t IMU_AngleValid;
extern volatile uint32_t IMU_LastAngleTick;
extern volatile uint32_t imu_overrun_count;
extern volatile uint32_t imu_rx_bytes; // Watch观察收到字节数，不增加OLED字段或运动限制

#endif
