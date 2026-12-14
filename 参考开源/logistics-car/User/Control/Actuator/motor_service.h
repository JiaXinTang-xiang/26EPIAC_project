#ifndef CAR_MOTOR_SERVICE_H
#define CAR_MOTOR_SERVICE_H

#include <stdbool.h>

/* 启动 EMM 接收后初始化执行机构，并配置位置反馈轮询。 */
void MotorService_Init(void);
/* 每个控制周期推进高级动作，空闲时继续达妙后台斜坡。 */
void MotorService_Process(void);
/* 目标单位 rad；设置成功只代表接受目标，不代表机械反馈到位。 */
bool MotorService_SetDmTarget(float target_position);
/* 冻结后台斜坡，下一次有效目标会重新启用；不发送硬件急停帧。 */
void MotorService_StopDmRamp(void);
void MotorService_SendDmStartFrame(void);

#endif
