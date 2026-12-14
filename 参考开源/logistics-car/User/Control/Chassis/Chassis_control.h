#ifndef _CHASSIS_CONTROL_H_
#define _CHASSIS_CONTROL_H_

#include "chassis_config.h"
#include "Emm_V5.h"
#include "Emm_Transport.h"
#include "stdbool.h"
#include "stdint.h"

/* 视觉位置控制调试快照：用于查看摄像头误差经过下位机处理后的实际步长。 */
typedef struct
{
  bool valid;
  bool command_sent;
  bool command_result;
  float x_error_mm;
  float y_error_mm;
  float forward_step_mm;
  float left_step_mm;
  uint32_t update_tick;
} Chassis_Visual_Debug_t;

bool Chassis_Pos_Move(float forward_mm, float left_mm, float ccw_deg);

bool Chassis_Visual_Pos_Move(float x_error_mm, float y_error_mm);

bool Chassis_Visual_Pos_Move_Keep_Yaw(float x_error_mm,
                                      float y_error_mm,
                                      float ccw_deg);
/* 在实际步长和航向修正下发前检查；false 拒绝本次运动，由调用者停车。 */
typedef bool (*Chassis_Visual_Guard_t)(void *context, float forward_mm,
                                      float left_mm, float ccw_deg);
bool Chassis_Visual_Pos_Move_Guarded(float x_error_mm, float y_error_mm,
                                    float ccw_deg, Chassis_Visual_Guard_t guard,
                                    void *context);
bool Chassis_Visual_Get_Debug(Chassis_Visual_Debug_t *debug);
bool Chassis_Vel_Move(float vx_mm_s, float vy_mm_s, float vw_mrad_s);

bool Chassis_Init(void);
bool Chassis_Enable(void);
bool Chassis_Disable(void);

bool Chassis_Forward(float distance_mm);
bool Chassis_Backward(float distance_mm);
bool Chassis_Move_Left(float distance_mm);
bool Chassis_Move_Right(float distance_mm);
bool Chassis_Move_Slope(float distance_x_mm,float distance_y_mm);
bool Chassis_Rotate_CW(float angle_deg);
bool Chassis_Rotate_CCW(float angle_deg);

#endif
