/**
 * @file    servo_control.c
 * @brief   夹爪 Servo4（PD15）和物料盘 Servo1（PD12）的 180° 位置舵机控制。
 */
#include "servo_control.h"
#include "Servo.h"  /* 通过底层舵机模块设置 PWM。 */

/* 状态只记录本次上电后成功设置的目标，不代表舵机实测位置。 */
static volatile ClawState_t claw_state = CLAW_STATE_UNKNOWN;

/**
 * @brief  设置 Servo4 张开目标。
 * @retval HAL_OK 指令已设置；HAL_ERROR 表示指令无效或 PWM 启动失败。
 */
HAL_StatusTypeDef Claw_Open(void)
{
    HAL_StatusTypeDef status = Servo_SetAngleAndStart(CLAW_SERVO_CHANNEL, CLAW_OPEN_ANGLE_DEG);

    if (status == HAL_OK) {
        claw_state = CLAW_STATE_OPEN;
    }
    return status;
}

/**
 * @brief  设置 Servo4 闭合目标，成功时才更新软件状态。
 * @retval 返回底层设置结果；HAL_OK 不代表夹爪已实际到位。
 */
HAL_StatusTypeDef Claw_Close(void)
{
    HAL_StatusTypeDef status = Servo_SetAngleAndStart(CLAW_SERVO_CHANNEL, CLAW_CLOSED_ANGLE_DEG);

    if (status == HAL_OK) {
        claw_state = CLAW_STATE_CLOSED;
    }
    return status;
}

/**
 * @brief  按上次成功的指令切换夹爪目标。
 * @note   当前目标为张开时选择闭合；闭合或未知时选择张开。
 *         指令失败时状态不变。
 */
HAL_StatusTypeDef Claw_Toggle(void)
{
    return (claw_state == CLAW_STATE_OPEN) ? Claw_Close() : Claw_Open();
}

/* 读取软件保存的最近一次成功目标；不读取舵机的真实位置。 */
ClawState_t Claw_GetState(void)
{
    return claw_state;
}

/* 初始位置对应舵机 0° 端点。舵机指令角增加时预期转盘逆时针转动，需实测。 */

static int16_t tray_target_deg;
static uint8_t tray_target_valid;
static int16_t tray_step_deg = -90;

HAL_StatusTypeDef Tray_MoveTo(int16_t relative_deg)
{
    HAL_StatusTypeDef status;

    if (relative_deg < -180 || relative_deg > 0) {
        return HAL_ERROR;
    }

    status = Servo_SetAngleAndStart(
        TRAY_SERVO_CHANNEL, (uint8_t)(TRAY_HOME_SERVO_ANGLE_DEG - relative_deg));
    if (status == HAL_OK) {
        tray_target_deg = relative_deg;
        tray_target_valid = 1U;
    }
    return status;
}

HAL_StatusTypeDef Tray_SelectSlot(uint8_t slot)
{
    static const int16_t angles[] = {-180, 0, -90};
    if (slot < 1U || slot > 3U) return HAL_ERROR;
    return Tray_MoveTo(angles[slot - 1U]);
}

HAL_StatusTypeDef Tray_Step90(void)
{
    if (!tray_target_valid) return HAL_ERROR;

    int16_t step_deg = tray_step_deg;
    int16_t target = tray_target_deg + step_deg;
    if (target < -180 || target > 0)
    {
        step_deg = -step_deg;
        target = tray_target_deg + step_deg;
    }

    HAL_StatusTypeDef result = Tray_MoveTo(target);
    if (result == HAL_OK) tray_step_deg = step_deg;
    return result;
}

HAL_StatusTypeDef Tray_AdvanceAfterPick(void)
{
    if (!tray_target_valid) {
        return HAL_ERROR;
    }

    switch (tray_target_deg) {
    case 0:
        return Tray_MoveTo(-90);
    case -90:
        return Tray_MoveTo(-180);
    case -180:
        return Tray_MoveTo(0);
    default:
        return HAL_ERROR; /* 调试后先回到已知工位，再继续夹取流程。 */
    }
}
