#include "motor_service.h"
#include "communication_config.h"
#include "motor_config.h"
#include "Emm_Transport.h"
#include "Chassis_control.h"
#include "Arm_control.h"
#include "Steer_control.h"
#include "Command_Pro.h"
#include "dm_motor.h"

#include <math.h>
#include <stdio.h>

static float motor_service_dm_target_position;
static bool motor_service_dm_ramp_enabled;

void MotorService_SendDmStartFrame(void)
{
    DM_Start(&hfdcan3, DM_Mode_Pos_Speed, COMMAND_CONTROL_DM_MOTOR_ID);
}

bool MotorService_SetDmTarget(float target_position)
{
    if ((isfinite(target_position) == 0) ||
        (target_position < COMMAND_CONTROL_DM_POSITION_MIN) ||
        (target_position > COMMAND_CONTROL_DM_POSITION_MAX))
    {
        return false;
    }
    motor_service_dm_target_position = target_position;
    motor_service_dm_ramp_enabled = true;
    return true;
}

void MotorService_StopDmRamp(void)
{
    motor_service_dm_ramp_enabled = false;
}

void MotorService_Init(void)
{
    bool motor_transport_ready;

    motor_service_dm_target_position = 0.0f;
    motor_service_dm_ramp_enabled = true;

    /* 必须先启动接收 DMA，再发送可能立即产生应答的使能命令。 */
    motor_transport_ready = Emm_Transport_Init();
    (void)Chassis_Init();
    (void)Arm_Control_Init();
    (void)Steer_Init();
    MotorService_SendDmStartFrame();

    /* 启动失败仍保留轮询配置，待传输层恢复 RX 后再查询。 */
    if (!motor_transport_ready)
    {
        printf("[EMM RX] initial DMA start failed, recovery scheduled\r\n");
    }
    (void)Emm_Transport_Start_Position_Polling(
        COMMAND_CONTROL_MOTOR_POLL_INTERVAL_MS,
        COMMAND_CONTROL_MOTOR_POLL_TIMEOUT_MS);
}

void MotorService_Process(void)
{
    /* 动作状态机优先；本周期刚结束动作时，允许立即接续后台斜坡。 */
    Command_Pro_Process();
    if (!Command_Pro_Is_Busy() && motor_service_dm_ramp_enabled)
    {
        (void)DM_Position_Ramp(motor_service_dm_target_position);
    }
}
