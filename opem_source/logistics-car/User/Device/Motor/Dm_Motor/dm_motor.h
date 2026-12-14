#ifndef _DM_MOTOR_H
#define _DM_MOTOR_H

#include "motor_config.h"
#include "stdint.h"
#include "stdbool.h"
#include "string.h"
#include "fdcan.h"
#include <math.h>

#define DM_Mode_MIT               1   //MIT模式，位置速度电流环
#define DM_Mode_Pos_Speed         2   //位置速度模式
#define DM_Mode_Speed             3   //速度模式
#define DM_Mode_Pos_Speed_Current 4   //位置速度电流模式

/* 达妙电机位置-速度控制参数 */

typedef struct{
  int16_t position;
  int16_t speed;
  uint16_t torque;
  uint8_t T_Mos;
  uint8_t T_Rotor;
  uint8_t ID;
  uint8_t ERR;
}DM_Motor_msg;

typedef struct{

  DM_Motor_msg DM4310_ID1;
}DM_Motor;

extern DM_Motor dm_motor;

uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits);
void CAN_Motor_DM_MIT(FDCAN_HandleTypeDef *hfdcan, uint32_t ID, float p_des, float v_des, float kp, float kd, float t_ff, float P_MIN, float P_MAX, float V_MIN, float V_MAX, float T_MIN, float T_MAX);
void CAN_Motor_DM_Pos_Speed(FDCAN_HandleTypeDef *hfdcan, uint32_t ID, float p_des, float v_des);
bool DM_Position_Ramp(float target_position);
bool DM_Position_Ramp_Is_At_Target(float target_position);
void CAN_Motor_DM_Write_Reg(FDCAN_HandleTypeDef *hfdcan, uint32_t motor_id, uint8_t rid, uint32_t value);
void CAN_Motor_DM_Write_Reg_Float(FDCAN_HandleTypeDef *hfdcan, uint32_t motor_id, uint8_t rid, float value);
void CAN_Motor_DM_Write_Reg_Uint32(FDCAN_HandleTypeDef *hfdcan, uint32_t motor_id, uint8_t rid, uint32_t value);
void CAN_Motor_DM_Feedback_Update(FDCAN_HandleTypeDef *hfdcan, DM_Motor* dm_motor, uint8_t *rx_data);
void DM_Set_Mode(FDCAN_HandleTypeDef *hfdcan, uint32_t id, uint8_t mode);
void DM_Set_AccDec(FDCAN_HandleTypeDef *hfdcan,uint32_t id, float acc, float dec);
void DM_Set_MaxSpeed(FDCAN_HandleTypeDef *hfdcan, uint32_t id, float max_speed);
void DM_Set_Timeout(FDCAN_HandleTypeDef *hfdcan, uint32_t id, uint32_t timeout);
void DM_Set_CurrentLimit(FDCAN_HandleTypeDef *hfdcan, uint32_t id, float oc_value);
void DM_Set_TempLimit(FDCAN_HandleTypeDef *hfdcan, uint32_t id, float temp_limit);
void DM_Save_Params(FDCAN_HandleTypeDef *hfdcan, uint32_t id);
void CAN_Motor_DM_Commom_Cmd(FDCAN_HandleTypeDef *hfdcan, uint32_t ID,uint8_t* cmd);
void DM_Start(FDCAN_HandleTypeDef *hfdcan, uint8_t mode,uint32_t ID);
void DM_Stop(FDCAN_HandleTypeDef *hfdcan, uint8_t mode, uint32_t ID);
void DM_Save_Zone(FDCAN_HandleTypeDef *hfdcan, uint8_t mode, uint32_t ID);
void DM_Clear_Error(FDCAN_HandleTypeDef *hfdcan, uint8_t mode, uint32_t ID);

#endif
