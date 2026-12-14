#include "debug_config.h"
#include "Chassis_control.h"
#include <stdio.h>

/* 临时诊断开关：记录位置命令及其前一个底盘输出模式。 */

static uint16_t chassis_speed_rpm = CHASSIS_DEFAULT_SPEED_RPM;        //底盘初始速度
static uint8_t chassis_acceleration = CHASSIS_DEFAULT_ACCELERATION;   //底盘初始加速度
static volatile Chassis_Visual_Debug_t chassis_visual_debug;
static bool chassis_last_output_was_velocity;
static bool chassis_last_output_was_stop;
static bool visual_x_active, visual_y_active;
static uint32_t visual_next_command_tick;
static float visual_last_yaw_step;
static uint32_t chassis_position_call_count;
static uint32_t chassis_velocity_call_count;
static uint32_t chassis_velocity_log_tick;

typedef struct
{
  uint32_t pulses;         //脉冲
  bool reverse;            //方向，true反向，false不需要反向
} Chassis_Wheel_Command_t;


/*==============================================================================================================*/
/**
 * @brief 等待电机命令发送完成，再保留协议要求的命令间隔。
 */
static bool Chassis_Command_Delay(void)
{
  uint32_t start_tick = HAL_GetTick();

  while (!Emm_Transport_AllReady())
  {
    if ((uint32_t)(HAL_GetTick() - start_tick) >= CHASSIS_UART_READY_TIMEOUT_MS)
    {
      return false;
    }
  }

  HAL_Delay(CHASSIS_UART_COMMAND_GAP_MS);
  return true;
}

/**
 * @brief 广播同步触发命令，使已缓存位置命令的电机同时开始运动。
 */
static bool Chassis_Trigger_Synchronous_Motion(void)
{
  return Emm_V5_Synchronous_motion(CHASSIS_BROADCAST_ID) && Chassis_Command_Delay();
}

/*===================================================位置控制===================================================*/
/**
 * @brief 将电机方向在顺时针和逆时针之间切换。
 * @param direction 当前方向。
 * @return 反向后的方向。
 */
static uint8_t Chassis_Reverse_Direction(uint8_t direction)
{
  return (direction == CHASSIS_DIR_CW) ? CHASSIS_DIR_CCW : CHASSIS_DIR_CW;
}

/**
 * @brief 将带符号轮距转换为电机脉冲命令。
 * @param distance_mm 轮子需要移动的距离，负数表示反向运动。
 * @param wheel_calibration 当前车轮的独立脉冲修正系数。
 * @param command 输出的脉冲数和方向反转标志。
 * @return 换算结果有效返回 true，超出脉冲范围返回 false。
 */
static bool Chassis_Create_Wheel_Command(float distance_mm,float wheel_calibration,Chassis_Wheel_Command_t *command)
{
  double pulse_value;
  command->pulses = 0U;
  command->reverse = false;

  command->reverse = (distance_mm < 0.0f);
  if (command->reverse)
  {
    distance_mm = -distance_mm;
  }
  distance_mm *= wheel_calibration;
  pulse_value = ((double)distance_mm * (double)CHASSIS_PULSES_PER_REVOLUTION) /((double)CHASSIS_PI * (double)CHASSIS_WHEEL_DIAMETER_MM);
  if ((pulse_value != pulse_value) || (pulse_value > 4294967295.0))
  {
    return false;//超出最大值
  }
  command->pulses = (uint32_t)(pulse_value + 0.5);
  return true;
}

/**
 * @brief 向指定车轮发送相对位置命令。
 * @param motor_id 电机地址。
 * @param forward_direction 该车轮向前运动时的电机方向。
 * @param command 轮子的脉冲命令。
 */
static bool Chassis_Send_Wheel_Position(uint8_t motor_id,uint8_t forward_direction,
                                        uint16_t speed_rpm,
                                        uint8_t acceleration,
                                        const Chassis_Wheel_Command_t *command)
{
  uint8_t direction;
  if (command->pulses == 0U)
  {
    return true;
  }
  direction = command->reverse ? Chassis_Reverse_Direction(forward_direction): forward_direction;
  /* Keep the transport result: a position turn must not be reported as
   * accepted when the UART rejected one wheel command. */
  if (!Emm_V5_Pos_Control(motor_id,direction,speed_rpm,acceleration,
                          command->pulses,CHASSIS_POSITION_MODE_RELATIVE,
                          true))
  {
    return false;
  }
  return Chassis_Command_Delay();
}

/**
 * @brief 按底盘坐标系执行相对平移和旋转
 * @param forward_mm 前后距离，正数向前
 * @param left_mm 左右距离，正数向左
 * @param ccw_deg 旋转角度，正数逆时针
 */
static bool Chassis_Pos_Move_Internal(float forward_mm,float left_mm,float ccw_deg,
                                      uint16_t speed_override_rpm,
                                      uint8_t acceleration_override)
{
  float rotation_distance_mm;
  float fl_distance_mm;
  float fr_distance_mm;
  float bl_distance_mm;
  float br_distance_mm;
  uint16_t fl_speed_rpm;
  uint16_t fr_speed_rpm;
  uint16_t bl_speed_rpm;
  uint16_t br_speed_rpm;
  uint16_t position_speed_rpm;
  uint8_t position_acceleration;
  uint32_t max_pulses;

  Chassis_Wheel_Command_t fl_command;
  Chassis_Wheel_Command_t fr_command;
  Chassis_Wheel_Command_t bl_command;
  Chassis_Wheel_Command_t br_command;

  /* 进入普通位置动作时退出上一次斜向航向保持。 */
  /* 先进行底盘整体标定，再进入麦克纳姆轮运动学解算。 */
  forward_mm *= CHASSIS_FORWARD_CALIBRATION;
  left_mm *= CHASSIS_LATERAL_CALIBRATION;
  ccw_deg *= CHASSIS_ROTATION_CALIBRATION;

  /* 将底盘旋转角度换算为每个轮子需要补偿的切向距离。 */
  rotation_distance_mm = ccw_deg * (CHASSIS_PI / 180.0f) *((CHASSIS_TRACK_WIDTH_MM + CHASSIS_WHEEL_BASE_MM) / 2.0f);
  /* X型麦克纳姆轮逆运动学：底盘运动量转换为四轮运动距离。 */
  fl_distance_mm = forward_mm - left_mm - rotation_distance_mm;
  fr_distance_mm = forward_mm + left_mm + rotation_distance_mm;
  bl_distance_mm = forward_mm + left_mm - rotation_distance_mm;
  br_distance_mm = forward_mm - left_mm + rotation_distance_mm;

  if (!Chassis_Create_Wheel_Command(fl_distance_mm, CHASSIS_FL_CALIBRATION, &fl_command) ||
      !Chassis_Create_Wheel_Command(fr_distance_mm, CHASSIS_FR_CALIBRATION, &fr_command) ||
      !Chassis_Create_Wheel_Command(bl_distance_mm, CHASSIS_BL_CALIBRATION, &bl_command) ||
      !Chassis_Create_Wheel_Command(br_distance_mm, CHASSIS_BR_CALIBRATION, &br_command))
  {
    return false;
  }

  if ((fl_command.pulses == 0U) &&(fr_command.pulses == 0U) &&(bl_command.pulses == 0U) &&(br_command.pulses == 0U))
  {
    return true;
  }
  
  max_pulses = fl_command.pulses;
  if (fr_command.pulses > max_pulses) max_pulses = fr_command.pulses;
  if (bl_command.pulses > max_pulses) max_pulses = bl_command.pulses;
  if (br_command.pulses > max_pulses) max_pulses = br_command.pulses;

  position_speed_rpm = speed_override_rpm != 0U ? speed_override_rpm : chassis_speed_rpm;
  position_acceleration = acceleration_override != 0U ? acceleration_override : chassis_acceleration;
  fl_speed_rpm = (uint16_t)((float)position_speed_rpm *(float)fl_command.pulses /(float)max_pulses + 0.5f);
  fr_speed_rpm = (uint16_t)((float)position_speed_rpm *(float)fr_command.pulses /(float)max_pulses + 0.5f);
  bl_speed_rpm = (uint16_t)((float)position_speed_rpm *(float)bl_command.pulses /(float)max_pulses + 0.5f);
  br_speed_rpm = (uint16_t)((float)position_speed_rpm *(float)br_command.pulses /(float)max_pulses + 0.5f);

  if ((fl_command.pulses > 0U) && (fl_speed_rpm == 0U)) fl_speed_rpm = 1U;
  if ((fr_command.pulses > 0U) && (fr_speed_rpm == 0U)) fr_speed_rpm = 1U;
  if ((bl_command.pulses > 0U) && (bl_speed_rpm == 0U)) bl_speed_rpm = 1U;
  if ((br_command.pulses > 0U) && (br_speed_rpm == 0U)) br_speed_rpm = 1U;

  if (!Chassis_Send_Wheel_Position(CHASSIS_MOTOR_FL_ID,CHASSIS_FL_FORWARD_DIR,fl_speed_rpm,position_acceleration,&fl_command) ||
      !Chassis_Send_Wheel_Position(CHASSIS_MOTOR_FR_ID,CHASSIS_FR_FORWARD_DIR,fr_speed_rpm,position_acceleration,&fr_command) ||
      !Chassis_Send_Wheel_Position(CHASSIS_MOTOR_BL_ID,CHASSIS_BL_FORWARD_DIR,bl_speed_rpm,position_acceleration,&bl_command) ||
      !Chassis_Send_Wheel_Position(CHASSIS_MOTOR_BR_ID,CHASSIS_BR_FORWARD_DIR,br_speed_rpm,position_acceleration,&br_command))
  {
    return false;
  }

  return Chassis_Trigger_Synchronous_Motion();
}

bool Chassis_Pos_Move(float forward_mm, float left_mm, float ccw_deg)
{
#if CHASSIS_DIAGNOSTIC_LOG
  chassis_position_call_count++;
  printf("[CHASSIS POS] n=%lu tick=%lu prev=%s f=%.1f l=%.1f ccw=%.2f\r\n",
         (unsigned long)chassis_position_call_count,
         (unsigned long)HAL_GetTick(),
         chassis_last_output_was_velocity ? "VEL" : "POS/NONE",
         (double)forward_mm, (double)left_mm, (double)ccw_deg);
#endif
  chassis_last_output_was_velocity = false;
  chassis_last_output_was_stop = false;
  return Chassis_Pos_Move_Internal(forward_mm, left_mm, ccw_deg, 0U, 0U);
}

/**
*  @return     		 本次底盘相对位置步进值，单位 mm
*  @param					 error_mm     摄像头反馈的位置误差
*  @param					 active       当前方向是否已经开始逼近
*  @Sample usage:   视觉逼近函数内部调用
*/
static float Chassis_Visual_Step(float error_mm, bool *active)
{
  float magnitude;

  if (active == NULL)
  {
    return 0.0f;
  }

  magnitude = fabsf(error_mm);
  if (magnitude <= CHASSIS_VISUAL_STOP_DEADBAND_MM)
  {
    *active = false;
    return 0.0f;
  }

  if (!*active && magnitude < CHASSIS_VISUAL_RESTART_DEADBAND_MM)
  {
    return 0.0f;
  }

  *active = true;
  /*
   * 视觉逼近采用梯度步进：远距离使用大步长快速接近，中距离降低步长，
   * 进入近距离后使用小步长收敛。底盘电机速度仍统一使用80 RPM，
   * 通过不同位置步长和发送节拍形成分段逼近速度，避免固定比例步进滞后。
   */
  if (magnitude <= CHASSIS_VISUAL_GRADIENT_NEAR_MM)
  {
    magnitude = CHASSIS_VISUAL_GRADIENT_NEAR_STEP_MM;
  }
  else if (magnitude <= CHASSIS_VISUAL_GRADIENT_MID_MM)
  {
    magnitude = CHASSIS_VISUAL_GRADIENT_MID_STEP_MM;
  }
  else
  {
    magnitude = CHASSIS_VISUAL_GRADIENT_FAR_STEP_MM;
  }

  return error_mm < 0.0f ? -magnitude : magnitude;
}

/**
*  @brief      		 底盘视觉逼近位置控制
*  @return     		 true:位置命令发送成功或当前已在停止区，false:位置命令发送失败
*  @param					 x_error_mm   摄像头反馈的前后方向位置误差
*  @param					 y_error_mm   摄像头反馈的左右方向位置误差
*  @Sample usage:   视觉识别逼近阶段调用
*/
bool Chassis_Visual_Pos_Move_Guarded(float x_error_mm, float y_error_mm,
                                    float ccw_deg, Chassis_Visual_Guard_t guard,
                                    void *context)
{
  float forward_step_mm;
  float left_step_mm;
  float max_step_mm;
  uint32_t now;
  uint32_t interval_ms;
  uint16_t saved_speed_rpm;

  chassis_visual_debug.valid = true;
  chassis_visual_debug.x_error_mm = x_error_mm;
  chassis_visual_debug.y_error_mm = y_error_mm;
  chassis_visual_debug.update_tick = HAL_GetTick();

  chassis_visual_debug.command_sent = false;
  chassis_visual_debug.command_result = true;
  now = HAL_GetTick();
  /* A target crossing must be able to brake immediately, even while the
   * normal command-rate limiter is still holding off the next position
   * step. */
  if ((visual_last_yaw_step != 0.0f) &&
      ((ccw_deg == 0.0f) ||
       ((ccw_deg > 0.0f) != (visual_last_yaw_step > 0.0f))))
  {
    bool stopped = Chassis_Vel_Move(0.0f, 0.0f, 0.0f);
    visual_last_yaw_step = 0.0f;
    visual_next_command_tick = now + CHASSIS_VISUAL_YAW_REVERSAL_SETTLE_MS;
    chassis_visual_debug.command_sent = true;
    chassis_visual_debug.command_result = stopped;
    chassis_visual_debug.forward_step_mm = 0.0f;
    chassis_visual_debug.left_step_mm = 0.0f;
    return stopped;
  }
  if ((int32_t)(now - visual_next_command_tick) < 0)
  {
    return true;
  }

  forward_step_mm = Chassis_Visual_Step(x_error_mm, &visual_x_active);
  left_step_mm = Chassis_Visual_Step(y_error_mm, &visual_y_active);
  chassis_visual_debug.command_sent = false;
  chassis_visual_debug.command_result = true;
  chassis_visual_debug.forward_step_mm = forward_step_mm;
  chassis_visual_debug.left_step_mm = left_step_mm;

  if ((forward_step_mm == 0.0f) && (left_step_mm == 0.0f) &&
      (ccw_deg == 0.0f))
  {
    /* 零误差也必须取消上一条尚未结束的位置步进。 */
    return chassis_last_output_was_stop || Chassis_Vel_Move(0.0f, 0.0f, 0.0f);
  }

  if (guard != NULL && !guard(context, forward_step_mm, left_step_mm, ccw_deg))
  {
    return false;
  }

  max_step_mm = fabsf(forward_step_mm) > fabsf(left_step_mm) ?
                fabsf(forward_step_mm) : fabsf(left_step_mm);
  if ((max_step_mm == 0.0f) && (ccw_deg != 0.0f))
  {
    max_step_mm = fabsf(ccw_deg);
  }
  interval_ms = CHASSIS_VISUAL_STEP_BASE_MS + (uint32_t)(max_step_mm * 1.0f);
  if ((ccw_deg != 0.0f) &&
      (interval_ms < CHASSIS_VISUAL_YAW_MIN_INTERVAL_MS))
  {
    interval_ms = CHASSIS_VISUAL_YAW_MIN_INTERVAL_MS;
  }

  saved_speed_rpm = chassis_speed_rpm;
  chassis_speed_rpm = CHASSIS_VISUAL_SPEED_RPM;
  chassis_visual_debug.command_sent = true;
  if (!Chassis_Pos_Move(forward_step_mm, left_step_mm, ccw_deg))
  {
    chassis_speed_rpm = saved_speed_rpm;
    chassis_visual_debug.command_result = false;
    return false;
  }
  chassis_speed_rpm = saved_speed_rpm;
  chassis_visual_debug.command_result = true;
  visual_last_yaw_step = ccw_deg;

  visual_next_command_tick = now + interval_ms;
  return true;
}

bool Chassis_Visual_Pos_Move_Keep_Yaw(float x_error_mm, float y_error_mm, float ccw_deg)
{
  return Chassis_Visual_Pos_Move_Guarded(x_error_mm, y_error_mm, ccw_deg, NULL, NULL);
}

bool Chassis_Visual_Pos_Move(float x_error_mm, float y_error_mm)
{
  return Chassis_Visual_Pos_Move_Keep_Yaw(x_error_mm, y_error_mm, 0.0f);
}

/*===================================================速度控制===================================================*/
bool Chassis_Visual_Get_Debug(Chassis_Visual_Debug_t *debug)
{
  if (debug == NULL)
  {
    return false;
  }

  *debug = chassis_visual_debug;
  return true;
}

static uint16_t Chassis_Speed_To_Rpm(float speed_mm_s)
{
  float rpm = (speed_mm_s < 0.0f ? -speed_mm_s : speed_mm_s) *60.0f / (CHASSIS_PI * CHASSIS_WHEEL_DIAMETER_MM);
  if (rpm <= 0.0f) return 0U;
  if (rpm >= (float)CHASSIS_MAX_SPEED_RPM) return CHASSIS_MAX_SPEED_RPM;
  return (uint16_t)(rpm + 0.5f);
}

static uint8_t Chassis_Direction_For_Speed(float speed_mm_s, uint8_t forward_direction)
{
  return (speed_mm_s < 0.0f) ? Chassis_Reverse_Direction(forward_direction): forward_direction;
}

/**
 * @brief 按底盘坐标系执行相对平移和旋转
 * @param vx_mm_s 前后移动速度，正数向前
 * @param vy_mm_s 左右移动速度，正数向左
 * @param vw_mrad_s 旋转速度，正数逆时针
 */
static bool Chassis_Vel_Move_Internal(float vx_mm_s,float vy_mm_s,float vw_mrad_s)
{
  float omega_rad_s;
  float rotation_mm_s;
  float wheel[4];
  float max_abs = 0.0f;
  uint16_t rpm[4];
  uint8_t dir[4];
  uint8_t i;

  /* 速度模式与位置模式共用同一组底盘整体标定系数。 */
  vx_mm_s *= CHASSIS_FORWARD_CALIBRATION;
  vy_mm_s *= CHASSIS_LATERAL_CALIBRATION;
  vw_mrad_s *= CHASSIS_ROTATION_CALIBRATION;
  omega_rad_s = vw_mrad_s / 1000.0f;
  rotation_mm_s = omega_rad_s *
      ((CHASSIS_TRACK_WIDTH_MM + CHASSIS_WHEEL_BASE_MM) / 2.0f);

  wheel[0] = vx_mm_s - vy_mm_s - rotation_mm_s;
  wheel[1] = vx_mm_s + vy_mm_s + rotation_mm_s;
  wheel[2] = vx_mm_s + vy_mm_s - rotation_mm_s;
  wheel[3] = vx_mm_s - vy_mm_s + rotation_mm_s;

  /* 四轮独立系数在限速前生效，保持修正后的四轮速度比例。 */
  wheel[0] *= CHASSIS_FL_CALIBRATION;
  wheel[1] *= CHASSIS_FR_CALIBRATION;
  wheel[2] *= CHASSIS_BL_CALIBRATION;
  wheel[3] *= CHASSIS_BR_CALIBRATION;

  //死区
  for (i = 0U; i < 4U; i++)
  {
    float magnitude = (wheel[i] < 0.0f) ? -wheel[i] : wheel[i];
    if (magnitude > max_abs) max_abs = magnitude;
  }
  if (max_abs < CHASSIS_VELOCITY_EPSILON_MM_S)
  {
    wheel[0] = 0.0f;
    wheel[1] = 0.0f;
    wheel[2] = 0.0f;
    wheel[3] = 0.0f;
  }

  //限速
  if (max_abs > (float)CHASSIS_MAX_SPEED_RPM *(CHASSIS_PI * CHASSIS_WHEEL_DIAMETER_MM) / 60.0f)
  {
    float scale = ((float)CHASSIS_MAX_SPEED_RPM *(CHASSIS_PI * CHASSIS_WHEEL_DIAMETER_MM) / 60.0f) / max_abs;
    for (i = 0U; i < 4U; i++) wheel[i] *= scale;
  }

  rpm[0] = Chassis_Speed_To_Rpm(wheel[0]);
  rpm[1] = Chassis_Speed_To_Rpm(wheel[1]);
  rpm[2] = Chassis_Speed_To_Rpm(wheel[2]);
  rpm[3] = Chassis_Speed_To_Rpm(wheel[3]);
  dir[0] = Chassis_Direction_For_Speed(wheel[0], CHASSIS_FL_FORWARD_DIR);
  dir[1] = Chassis_Direction_For_Speed(wheel[1], CHASSIS_FR_FORWARD_DIR);
  dir[2] = Chassis_Direction_For_Speed(wheel[2], CHASSIS_BL_FORWARD_DIR);
  dir[3] = Chassis_Direction_For_Speed(wheel[3], CHASSIS_BR_FORWARD_DIR);

  if (!Emm_V5_Vel_Control(CHASSIS_MOTOR_FL_ID, dir[0], rpm[0], chassis_acceleration, true)) return false;
  if (!Chassis_Command_Delay()) return false;
  if (!Emm_V5_Vel_Control(CHASSIS_MOTOR_FR_ID, dir[1], rpm[1], chassis_acceleration, true)) return false;
  if (!Chassis_Command_Delay()) return false;
  if (!Emm_V5_Vel_Control(CHASSIS_MOTOR_BL_ID, dir[2], rpm[2], chassis_acceleration, true)) return false;
  if (!Chassis_Command_Delay()) return false;
  if (!Emm_V5_Vel_Control(CHASSIS_MOTOR_BR_ID, dir[3], rpm[3], chassis_acceleration, true)) return false;
  if (!Chassis_Command_Delay()) return false;

  return Emm_V5_Synchronous_motion(CHASSIS_BROADCAST_ID) && Chassis_Command_Delay();
}

/**
 * @brief 执行普通底盘速度运动，不启用 IMU 航向保持。
 * @param vx_mm_s 前后移动速度，正数向前，单位 mm/s。
 * @param vy_mm_s 左右移动速度，正数向左，单位 mm/s。
 * @param vw_mrad_s 旋转速度，正数逆时针，单位 mrad/s。
 * @return 电机命令发送成功时返回 true。
 */
bool Chassis_Vel_Move(float vx_mm_s, float vy_mm_s, float vw_mrad_s)
{
#if CHASSIS_DIAGNOSTIC_LOG
  chassis_velocity_call_count++;
  if ((uint32_t)(HAL_GetTick() - chassis_velocity_log_tick) >=
      CHASSIS_VELOCITY_LOG_INTERVAL_MS)
  {
    chassis_velocity_log_tick = HAL_GetTick();
    printf("[CHASSIS VEL] n=%lu tick=%lu vx=%.1f vy=%.1f vw=%.1f acc=%u\r\n",
           (unsigned long)chassis_velocity_call_count,
           (unsigned long)HAL_GetTick(),
           (double)vx_mm_s, (double)vy_mm_s, (double)vw_mrad_s,
           (unsigned)chassis_acceleration);
  }
#endif
  chassis_last_output_was_velocity = true;
  visual_x_active = visual_y_active = false;
  visual_last_yaw_step = 0.0f;
  visual_next_command_tick = HAL_GetTick();
  bool sent = Chassis_Vel_Move_Internal(vx_mm_s, vy_mm_s, vw_mrad_s);
  chassis_last_output_was_stop = sent && vx_mm_s == 0.0f && vy_mm_s == 0.0f && vw_mrad_s == 0.0f;
  return sent;
}

/*======================================================底盘初始化=============================================================*/
/**
 * @brief 恢复默认运动参数并使能全部底盘电机。
 * @return 始终返回 true，表示命令已发送完成。
 */
bool Chassis_Init(void)
{
  chassis_speed_rpm = CHASSIS_DEFAULT_SPEED_RPM;
  chassis_acceleration = CHASSIS_DEFAULT_ACCELERATION;
  return Chassis_Enable();
}

/**
 * @brief 广播使能全部底盘电机。
 * @return 始终返回 true，表示命令已发送完成。
 */
bool Chassis_Enable(void)
{
  Emm_V5_En_Control(CHASSIS_BROADCAST_ID, true, false);
  return Chassis_Command_Delay();
}

/**
 * @brief 广播失能全部底盘电机。
 * @return 始终返回 true，表示命令已发送完成。
 */
bool Chassis_Disable(void)
{
  Emm_V5_En_Control(CHASSIS_BROADCAST_ID, false, false);
  return Chassis_Command_Delay();
}

/*======================================================底盘相对位置控制=========================================================*/
/**
 * @brief 控制底盘向前移动指定距离。
 * @param distance_mm 移动距离，必须大于或等于 0。
 */
bool Chassis_Forward(float distance_mm)
{
  if (distance_mm < 0.0f)
  {
    return false;
  }
  return Chassis_Pos_Move(distance_mm, 0.0f, 0.0f);
}

/**
 * @brief 控制底盘向后移动指定距离。
 * @param distance_mm 移动距离，必须大于或等于 0。
 */
bool Chassis_Backward(float distance_mm)
{
  if (distance_mm < 0.0f)
  {
    return false;
  }
  return Chassis_Pos_Move(-distance_mm, 0.0f, 0.0f);
}

/**
 * @brief 控制底盘向左平移指定距离。
 * @param distance_mm 移动距离，必须大于或等于 0。
 */
bool Chassis_Move_Left(float distance_mm)
{
  if (distance_mm < 0.0f)
  {
    return false;
  }
  return Chassis_Pos_Move(0.0f, distance_mm, 0.0f);
}

/**
 * @brief 控制底盘向右平移指定距离。
 * @param distance_mm 移动距离，必须大于或等于 0。
 */
bool Chassis_Move_Right(float distance_mm)
{
  if (distance_mm < 0.0f)
  {
    return false;
  }
  return Chassis_Pos_Move(0.0f, -distance_mm, 0.0f);
}
/**
 * @brief 控制底盘斜向平移指定距离。
 * @param distance_x_mm 前后移动距离，正数向前。
 * @param distance_y_mm 左右移动距离，正数向左。
 */
bool Chassis_Move_Slope(float distance_x_mm,float distance_y_mm)
{
    return Chassis_Pos_Move(distance_x_mm,distance_y_mm,0.0f);
}

/**
 * @brief 控制底盘顺时针旋转指定角度。
 * @param angle_deg 旋转角度，必须大于或等于 0。
 */
bool Chassis_Rotate_CW(float angle_deg)
{
  if (angle_deg < 0.0f)
  {
    return false;
  }
#if CHASSIS_DIAGNOSTIC_LOG
  printf("[CHASSIS CW] tick=%lu angle=%.2f\r\n",
         (unsigned long)HAL_GetTick(), (double)angle_deg);
#endif
  return Chassis_Pos_Move_Internal(0.0f, 0.0f, -angle_deg,
                                   CHASSIS_ROTATION_SPEED_RPM,
                                   CHASSIS_ROTATION_ACCELERATION);
}

/**
 * @brief 控制底盘逆时针旋转指定角度。
 * @param angle_deg 旋转角度，必须大于或等于 0。
 */
bool Chassis_Rotate_CCW(float angle_deg)
{
  if (angle_deg < 0.0f)
  {
    return false;
  }
#if CHASSIS_DIAGNOSTIC_LOG
  printf("[CHASSIS CCW] tick=%lu angle=%.2f\r\n",
         (unsigned long)HAL_GetTick(), (double)angle_deg);
#endif
  return Chassis_Pos_Move_Internal(0.0f, 0.0f, angle_deg,
                                   CHASSIS_ROTATION_SPEED_RPM,
                                   CHASSIS_ROTATION_ACCELERATION);
}
