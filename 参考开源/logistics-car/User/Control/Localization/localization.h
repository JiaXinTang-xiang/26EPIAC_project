#ifndef LOCALIZATION_H
#define LOCALIZATION_H

#include "Chassis_control.h"
#include "Emm_Transport.h"
#include "hwt101.h"
#include "localization_math.h"
#include "stm32h7xx_hal.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    float x_mm;
    float y_mm;
    float yaw_deg;
    float dx_mm;
    float dy_mm;
    float yaw_delta_deg;
    /* HWT101 Z angular velocity, deg/s; positive follows increasing yaw. */
    float yaw_rate_deg_s;
    uint32_t update_tick;
    uint8_t valid;
    uint8_t hwt101_valid;
    uint8_t motor_feedback_valid;
} field_pose_t;

/* Read-only feedback health. Bit 0..3 and array indices refer to motor IDs
 * 1..4 (not the FL/FR/BL/BR ordering used by odometry). */
typedef struct
{
    uint8_t pose_valid;
    uint8_t hwt101_valid;
    uint8_t wheel_valid_mask;
    uint8_t wheel_stale_mask;
    uint32_t wheel_age_ms[4]; /* UINT32_MAX means no valid feedback received. */
} LocalizationDiagnostics_t;

bool Localization_Init(void);
void Localization_Update(void);
bool Localization_Get_Pose(field_pose_t *pose);
/* Returns a diagnostic snapshot even when the pose is invalid. No I/O. */
bool Localization_Get_Diagnostics(LocalizationDiagnostics_t *diagnostics);
/* 获取最近一次 HWT101 原始 yaw、累计地图 yaw 和本次 yaw 增量，单位 deg。 */
bool Localization_Get_Yaw_Diagnostics(float *raw_yaw_deg,
                                      float *accumulated_yaw_deg,
                                      float *delta_yaw_deg);
bool Localization_Get_Wheel_Positions(float wheel_position_mm[4]);
void Localization_Set_Pose(float x_mm, float y_mm, float yaw_deg);
/* 在当前位置重新建立地图坐标基准；成功后下一帧定位从新基准继续积分。 */
bool Localization_Rebase_Pose(float x_mm, float y_mm, float yaw_deg);
bool Localization_Is_Valid(void);

#endif
