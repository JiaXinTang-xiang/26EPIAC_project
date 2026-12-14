#ifndef _COMMAND_CONTROL_H_
#define _COMMAND_CONTROL_H_

#include "communication_config.h"
#include "field_navigation.h"
#include "tjc_usart_hmi.h"
#include "Camera_revice.h"
#include "Chassis_control.h"
#include "Arm_control.h"
#include "Steer_control.h"
#include "Command_Pro.h"
#include "dm_motor.h"
#include "usart.h"

#include <string.h>
#include <stdint.h>
#include <math.h>

/* 串口接收、发送和反馈轮询参数见 User/Config/communication_config.h。 */
void Command_Control_Init(void);                        // 初始化软件队列和路线协议；由 App_Init 调用
void Command_Control_Start(void);                       // 开启 USART1 DMA 接收；须先完成软件和电机初始化
void Command_Control_RequestRxRecovery(void);           // 仅控制任务请求，沿用限频恢复入口
bool Command_Control_ReceiveProcess(uint16_t budget);   // 仅 RxTask 解帧；不执行命令
void Command_Control_Process(void);                     // 恢复 USART1 接收并应用/分发完整命令；机械后台推进见 MotorService_Process
void Command_Control_RxEventCallback(uint16_t size);    // USART1 DMA 数据搬运入口，由统一 HAL 分发调用
void Command_Control_ErrorCallback(void);               // USART1 错误只保存并请求恢复，实际重启在 Process 中完成
/* 自动流程初始化时补发一帧达妙位置-速度模式启动帧。 */
void Command_Control_Send_Dm_Start_Frame(void);
/* 兼容接口：设置达妙目标，实际由 MotorService_Process() 推进后台斜坡。 */
bool Command_Control_Set_Dm_Target_Position(float target_position);
/* 冻结达妙软件斜坡；下一次显式设置目标位置时重新启用。 */
void Command_Control_Stop_Dm_Ramp(void);
/* true 仅表示完整帧已复制入队；失败会统计，不代表 UART 完成或对端确认。 */
bool Command_Control_Send_Route_Frame(uint8_t message_type,
                                      const uint8_t *payload,
                                      uint16_t payload_length);

#endif
