#include "dm_motor.h"

#define DMReturn_ID 0x00              //DM电机返回标识符，通过识别反馈帧中的电机ID来判断是哪个电机的反馈帧
#define DM4310_ID   0x01

#define DM_REG_OT_VALUE     2         //过温保护值
#define DM_REG_OC_VALUE     3         //过流保护值
#define DM_REG_ACC          4         //加速度
#define DM_REG_DEC          5         //减速度
#define DM_REG_MAX_SPD      6         //最大速度
#define DM_REG_TIMEOUT      9         //超时时间
#define DM_REG_CTRL_MODE    10        //控制模式

uint8_t DM_Start_Cmd[8]={0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFC};       //起始帧
uint8_t DM_Stop_Cmd[8]={0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFD};        //停止帧
uint8_t DM_Save_Zone_Cmd[8]={0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFE};   //保存参数帧
uint8_t DM_Clear_Error_Cmd[8]={0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFB}; //清除错误帧

DM_Motor dm_motor;

static float dm_position_ramp_current_position;
static uint32_t dm_position_ramp_last_tick;
static float dm_position_ramp_target;
static bool dm_position_ramp_target_valid;

uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
  float span = x_max - x_min;
  float offset = x_min;

  if (x > x_max)
  {
    x = x_max;
  }
  else if (x < x_min)
  {
    x = x_min;
  }

  return (uint16_t)((x - offset) * ((float)((1 << bits) - 1)) / span);
}
/*-----------------------------------------------------------达妙电机的不同控制模式---------------------------------------------------------*/
void CAN_Motor_DM_MIT(FDCAN_HandleTypeDef *hfdcan, uint32_t ID, float p_des, float v_des, float kp, float kd, float t_ff, float P_MIN, float P_MAX, float V_MIN, float V_MAX, float T_MIN, float T_MAX)
{
  FDCAN_TxHeaderTypeDef motor_tx_message = {0};

  uint8_t send_data_DM[8];

  uint16_t p_uint;
  uint16_t v_uint;
  uint16_t kp_uint;
  uint16_t kd_uint;
  uint16_t t_uint;

  p_uint = float_to_uint(p_des, P_MIN, P_MAX, 16);
  v_uint = float_to_uint(v_des, V_MIN, V_MAX, 12);
  kp_uint = float_to_uint(kp, 0.0f, 500.0f, 12);
  kd_uint = float_to_uint(kd, 0.0f, 5.0f, 12);
  t_uint = float_to_uint(t_ff, T_MIN, T_MAX, 12);

  motor_tx_message.Identifier = ID;
  motor_tx_message.IdType = FDCAN_STANDARD_ID;
  motor_tx_message.TxFrameType = FDCAN_DATA_FRAME;
  motor_tx_message.DataLength = FDCAN_DLC_BYTES_8;
  motor_tx_message.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  motor_tx_message.BitRateSwitch = FDCAN_BRS_OFF;
  motor_tx_message.FDFormat = FDCAN_CLASSIC_CAN;
  motor_tx_message.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  motor_tx_message.MessageMarker = 0;

  send_data_DM[0] = (uint8_t)(p_uint >> 8);
  send_data_DM[1] = (uint8_t)(p_uint);
  send_data_DM[2] = (uint8_t)(v_uint >> 4);
  send_data_DM[3] = (uint8_t)(((v_uint & 0x0F) << 4) | (kp_uint >> 8));
  send_data_DM[4] = (uint8_t)(kp_uint);
  send_data_DM[5] = (uint8_t)(kd_uint >> 4);
  send_data_DM[6] = (uint8_t)(((kd_uint & 0x0F) << 4) | (t_uint >> 8));
  send_data_DM[7] = (uint8_t)(t_uint);

  if (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0U)
  {
    return;
  }

  if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &motor_tx_message, send_data_DM) != HAL_OK)
  {
    return;
  }
}

static bool CAN_Motor_DM_Pos_Speed_Send(FDCAN_HandleTypeDef *hfdcan,
                                        uint32_t ID,
                                        float p_des,
                                        float v_des)
{
  FDCAN_TxHeaderTypeDef motor_tx_message = {0};

  uint8_t* p_des_bytes = (uint8_t*)&p_des;
  uint8_t* v_des_bytes = (uint8_t*)&v_des;
  uint8_t send_data_DM[8];

  motor_tx_message.Identifier = 0x100 + ID;
  motor_tx_message.IdType = FDCAN_STANDARD_ID;
  motor_tx_message.TxFrameType = FDCAN_DATA_FRAME;
  motor_tx_message.DataLength = FDCAN_DLC_BYTES_8;
  motor_tx_message.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  motor_tx_message.BitRateSwitch = FDCAN_BRS_OFF;
  motor_tx_message.FDFormat = FDCAN_CLASSIC_CAN;
  motor_tx_message.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  motor_tx_message.MessageMarker = 0;

  send_data_DM[0] = p_des_bytes[0];
  send_data_DM[1] = p_des_bytes[1];
  send_data_DM[2] = p_des_bytes[2];
  send_data_DM[3] = p_des_bytes[3];
  send_data_DM[4] = v_des_bytes[0];
  send_data_DM[5] = v_des_bytes[1];
  send_data_DM[6] = v_des_bytes[2];
  send_data_DM[7] = v_des_bytes[3];

  if (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0U)
  {
    return false;
  }

  if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &motor_tx_message, send_data_DM) != HAL_OK)
  {
    return false;
  }

  return true;
}

void CAN_Motor_DM_Pos_Speed(FDCAN_HandleTypeDef *hfdcan, uint32_t ID, float p_des, float v_des)
{
  (void)CAN_Motor_DM_Pos_Speed_Send(hfdcan,ID,p_des,v_des);
}

bool DM_Position_Ramp(float target_position)
{
  uint32_t now;
  float next_position;

  if ((isfinite(target_position) == 0) ||
      (target_position < COMMAND_CONTROL_DM_POSITION_MIN) ||
      (target_position > COMMAND_CONTROL_DM_POSITION_MAX))
  {
    return false;
  }

  now = HAL_GetTick();
  if (!dm_position_ramp_target_valid || dm_position_ramp_target != target_position)
  {
    /* 新目标不能继承空闲时间；首次只允许原来的一步。 */
    if (!dm_position_ramp_target_valid ||
        (uint32_t)(now - dm_position_ramp_last_tick) > COMMAND_CONTROL_DM_RAMP_INTERVAL_MS)
    {
      dm_position_ramp_last_tick = now - COMMAND_CONTROL_DM_RAMP_INTERVAL_MS;
    }
    dm_position_ramp_target = target_position;
    dm_position_ramp_target_valid = true;
  }
  if (dm_position_ramp_current_position == target_position)
  {
    dm_position_ramp_last_tick = now;
    return true;
  }
  uint32_t elapsed = now - dm_position_ramp_last_tick;
  if (elapsed < COMMAND_CONTROL_DM_RAMP_INTERVAL_MS)
  {
    return true;
  }
  if (elapsed > COMMAND_CONTROL_DM_RAMP_MAX_ELAPSED_MS)
  {
    elapsed = COMMAND_CONTROL_DM_RAMP_MAX_ELAPSED_MS;
  }
  /* 按实际时间维持原设定斜坡速率；长时间失调度也不能跳过整段位置。 */
  float step = COMMAND_CONTROL_DM_POSITION_STEP_RAD * (float)elapsed /
      COMMAND_CONTROL_DM_RAMP_INTERVAL_MS;
  next_position = dm_position_ramp_current_position;

  if (next_position < target_position)
  {
    next_position += step;
    if (next_position > target_position)
    {
      next_position = target_position;
    }
  }
  else
  {
    next_position -= step;
    if (next_position < target_position)
    {
      next_position = target_position;
    }
  }

  if (!CAN_Motor_DM_Pos_Speed_Send(&hfdcan3,
                                   COMMAND_CONTROL_DM_MOTOR_ID,
                                   next_position,
                                   COMMAND_CONTROL_DM_SPEED))
  {
    return false;
  }

  dm_position_ramp_last_tick = now;
  dm_position_ramp_current_position = next_position;
  return true;
}

/* 判断达妙位置斜坡的内部当前位置是否已经到达指定目标。 */
bool DM_Position_Ramp_Is_At_Target(float target_position)
{
  if ((isfinite(target_position) == 0) ||
      (target_position < COMMAND_CONTROL_DM_POSITION_MIN) ||
      (target_position > COMMAND_CONTROL_DM_POSITION_MAX))
  {
    return false;
  }

  return dm_position_ramp_current_position == target_position;
}

void CAN_Motor_DM_Pos_Speed_Current(FDCAN_HandleTypeDef *hfdcan, uint32_t ID, float p_des, float v_des, float i_des)
{
  FDCAN_TxHeaderTypeDef motor_tx_message = {0};

  uint8_t* p_des_bytes = (uint8_t*)&p_des;
  uint8_t send_data_DM[8];
  uint16_t v_uint;
  uint16_t i_uint;

  if (v_des < 0.0f) v_des = 0.0f;
  else if (v_des > 100.0f) v_des = 100.0f;
  if (i_des < 0.0f) i_des = 0.0f;
  else if (i_des > 1.0f) i_des = 1.0f;

  v_uint = (uint16_t)(v_des * 100.0f);
  i_uint = (uint16_t)(i_des * 10000.0f);

  motor_tx_message.Identifier = 0x300 + ID;
  motor_tx_message.IdType = FDCAN_STANDARD_ID;
  motor_tx_message.TxFrameType = FDCAN_DATA_FRAME;
  motor_tx_message.DataLength = FDCAN_DLC_BYTES_8;
  motor_tx_message.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  motor_tx_message.BitRateSwitch = FDCAN_BRS_OFF;
  motor_tx_message.FDFormat = FDCAN_CLASSIC_CAN;
  motor_tx_message.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  motor_tx_message.MessageMarker = 0;

  send_data_DM[0] = p_des_bytes[0];
  send_data_DM[1] = p_des_bytes[1];
  send_data_DM[2] = p_des_bytes[2];
  send_data_DM[3] = p_des_bytes[3];
  send_data_DM[4] = v_uint;
  send_data_DM[5] = v_uint >> 8;
  send_data_DM[6] = i_uint;
  send_data_DM[7] = i_uint >> 8;

  if (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0U)
  {
    return;
  }

  if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &motor_tx_message, send_data_DM) != HAL_OK)
  {
    return;
  }
}
/*----------------------------------------------------------操作达妙电机寄存器-------------------------------------------------------------*/
void CAN_Motor_DM_Write_Reg(FDCAN_HandleTypeDef *hfdcan, uint32_t motor_id, uint8_t rid, uint32_t value)
{
  FDCAN_TxHeaderTypeDef motor_tx_message = {0};
  uint8_t send_data[8];

  motor_tx_message.Identifier = 0x7FF;
  motor_tx_message.IdType = FDCAN_STANDARD_ID;
  motor_tx_message.TxFrameType = FDCAN_DATA_FRAME;
  motor_tx_message.DataLength = FDCAN_DLC_BYTES_8;
  motor_tx_message.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  motor_tx_message.BitRateSwitch = FDCAN_BRS_OFF;
  motor_tx_message.FDFormat = FDCAN_CLASSIC_CAN;
  motor_tx_message.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  motor_tx_message.MessageMarker = 0;

  send_data[0] = motor_id & 0xFF;
  send_data[1] = (motor_id >> 8) & 0xFF;
  send_data[2] = 0x55;
  send_data[3] = rid;

  send_data[4] = value & 0xFF;
  send_data[5] = (value >> 8) & 0xFF;
  send_data[6] = (value >> 16) & 0xFF;
  send_data[7] = (value >> 24) & 0xFF;

  if (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0U)
  {
    return;
  }

  if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &motor_tx_message, send_data) != HAL_OK)
  {
    return;
  }
}

void CAN_Motor_DM_Save_Reg(FDCAN_HandleTypeDef *hfdcan, uint32_t motor_id)
{
  FDCAN_TxHeaderTypeDef motor_tx_message = {0};
  uint8_t send_data[8] = {0};

  motor_tx_message.Identifier = 0x7FF;
  motor_tx_message.IdType = FDCAN_STANDARD_ID;
  motor_tx_message.TxFrameType = FDCAN_DATA_FRAME;
  motor_tx_message.DataLength = FDCAN_DLC_BYTES_8;
  motor_tx_message.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  motor_tx_message.BitRateSwitch = FDCAN_BRS_OFF;
  motor_tx_message.FDFormat = FDCAN_CLASSIC_CAN;
  motor_tx_message.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  motor_tx_message.MessageMarker = 0;

  send_data[0] = motor_id & 0xFF;
  send_data[1] = (motor_id >> 8) & 0xFF;
  send_data[2] = 0xAA;

  if (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0U)
  {
    return;
  }

  if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &motor_tx_message, send_data) != HAL_OK)
  {
    return;
  }
}

void CAN_Motor_DM_Write_Reg_Float(FDCAN_HandleTypeDef *hfdcan, uint32_t motor_id, uint8_t rid, float value)
{
  uint32_t value_u32;
  memcpy(&value_u32, &value, sizeof(float));

  CAN_Motor_DM_Write_Reg(hfdcan, motor_id, rid, value_u32);
}

void CAN_Motor_DM_Write_Reg_Uint32(FDCAN_HandleTypeDef *hfdcan, uint32_t motor_id, uint8_t rid, uint32_t value)
{
  CAN_Motor_DM_Write_Reg(hfdcan, motor_id, rid, value);
}
/*-----------------------------------------------------达妙电机反馈帧解析-----------------------------------------------------*/
void CAN_Motor_DM_Feedback_Update(FDCAN_HandleTypeDef *hfdcan, DM_Motor* dm_motor, uint8_t *rx_data)
{
    DM_Motor_msg* msg;
    uint8_t id;

    if(dm_motor == NULL || rx_data == NULL)
    {
        return;
    }

    id = rx_data[0] & 0x0F;

    if (id == DM4310_ID) msg = &dm_motor->DM4310_ID1;
    else return;

    msg->ID = id;
    msg->ERR = (rx_data[0] >> 4) & 0x0F;
    msg->position = ((uint16_t)rx_data[1] << 8) | rx_data[2];
    msg->speed = ((uint16_t)rx_data[3] << 4) | (rx_data[4] >> 4);
    msg->torque = ((uint16_t)(rx_data[4] & 0x0F) << 8) | rx_data[5];
    msg->T_Mos = rx_data[6];
    msg->T_Rotor = rx_data[7];
}
/*----------------------------------------------------------设置达妙电机各种参数-----------------------------------------------------------*/
void DM_Set_Mode(FDCAN_HandleTypeDef *hfdcan, uint32_t id, uint8_t mode)//设置控制模式
{
  if (mode < 1 || mode > 4)
  {
    return;
  }

  CAN_Motor_DM_Write_Reg_Uint32(hfdcan, id, DM_REG_CTRL_MODE, mode);
}

void DM_Set_AccDec(FDCAN_HandleTypeDef *hfdcan,uint32_t id, float acc, float dec)//设置加速度和减速度
{
  if (acc <= 0.0f || dec <= 0.0f)
  {
    return;
  }

  CAN_Motor_DM_Write_Reg_Float(hfdcan, id, DM_REG_ACC, acc);
  HAL_Delay(5);
  CAN_Motor_DM_Write_Reg_Float(hfdcan, id, DM_REG_DEC, -dec);
}

void DM_Set_MaxSpeed(FDCAN_HandleTypeDef *hfdcan, uint32_t id, float max_speed)//设置最大速度
{
  if (max_speed <= 0.0f)
  {
    return;
  }

  CAN_Motor_DM_Write_Reg_Float(hfdcan, id, DM_REG_MAX_SPD, max_speed);
}

void DM_Set_Timeout(FDCAN_HandleTypeDef *hfdcan, uint32_t id, uint32_t timeout)//设置超时报警时间
{
  CAN_Motor_DM_Write_Reg_Uint32(hfdcan, id, DM_REG_TIMEOUT, timeout);
}

void DM_Set_CurrentLimit(FDCAN_HandleTypeDef *hfdcan, uint32_t id, float oc_value)//设置过流保护值
{
  if (oc_value <= 0.0f || oc_value >= 1.0f)
  {
    return;
  }

  CAN_Motor_DM_Write_Reg_Float(hfdcan, id, DM_REG_OC_VALUE, oc_value);
}

void DM_Set_TempLimit(FDCAN_HandleTypeDef *hfdcan, uint32_t id, float temp_limit)//设置过热保护值
{
  if (temp_limit < 80.0f || temp_limit >= 200.0f)
  {
    return;
  }

  CAN_Motor_DM_Write_Reg_Float(hfdcan, id, DM_REG_OT_VALUE, temp_limit);
}

void DM_Save_Params(FDCAN_HandleTypeDef *hfdcan, uint32_t id)//保存参数到电机非易失性存储器
{
  CAN_Motor_DM_Save_Reg(hfdcan, id);
}
/*-------------------------------------------------------------达妙电机发送命令帧------------------------------------------------------------*/
void CAN_Motor_DM_Commom_Cmd(FDCAN_HandleTypeDef *hfdcan, uint32_t ID,uint8_t* cmd)//发送命令的对应的ID与当前的控制模式的控制ID有关
{
    FDCAN_TxHeaderTypeDef motor_tx_message = {0};
    
    motor_tx_message.Identifier = ID;
    motor_tx_message.IdType = FDCAN_STANDARD_ID;
    motor_tx_message.TxFrameType = FDCAN_DATA_FRAME;
    motor_tx_message.DataLength = FDCAN_DLC_BYTES_8;
    motor_tx_message.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    motor_tx_message.BitRateSwitch = FDCAN_BRS_OFF;
    motor_tx_message.FDFormat = FDCAN_CLASSIC_CAN;
    motor_tx_message.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    motor_tx_message.MessageMarker = 0;
    
    if (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0U)
    {
        return;
    }

    if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &motor_tx_message, cmd) != HAL_OK)
    {
        return;
    }
}

void DM_Start(FDCAN_HandleTypeDef *hfdcan, uint8_t mode,uint32_t ID)
{
    switch (mode)
    {
    case 1:
        CAN_Motor_DM_Commom_Cmd(hfdcan, ID, DM_Start_Cmd);
        break;
    case 2:
        CAN_Motor_DM_Commom_Cmd(hfdcan, ID+0x100, DM_Start_Cmd);
        break;
    case 3:
        CAN_Motor_DM_Commom_Cmd(hfdcan, ID+0x200, DM_Start_Cmd);
        break;
    case 4:
        CAN_Motor_DM_Commom_Cmd(hfdcan, ID+0x300, DM_Start_Cmd);
        break;
    default:
        break;
    }
    
}

void DM_Stop(FDCAN_HandleTypeDef *hfdcan, uint8_t mode, uint32_t ID)
{
    switch (mode)
    {
    case 1:
        CAN_Motor_DM_Commom_Cmd(hfdcan, ID, DM_Stop_Cmd);
        break;
    case 2:
        CAN_Motor_DM_Commom_Cmd(hfdcan, ID+0x100, DM_Stop_Cmd);
        break;
    case 3:
        CAN_Motor_DM_Commom_Cmd(hfdcan, ID+0x200, DM_Stop_Cmd);
        break;
    case 4:
        CAN_Motor_DM_Commom_Cmd(hfdcan, ID+0x300, DM_Stop_Cmd);
        break;
    default:
        break;
    }
}

void DM_Save_Zone(FDCAN_HandleTypeDef *hfdcan, uint8_t mode, uint32_t ID)
{
    switch (mode)
    {
    case 1:
        CAN_Motor_DM_Commom_Cmd(hfdcan, ID, DM_Save_Zone_Cmd);
        break;
    case 2:
        CAN_Motor_DM_Commom_Cmd(hfdcan, ID+0x100, DM_Save_Zone_Cmd);
        break;
    case 3:
        CAN_Motor_DM_Commom_Cmd(hfdcan, ID+0x200, DM_Save_Zone_Cmd);
        break;
    case 4:
        CAN_Motor_DM_Commom_Cmd(hfdcan, ID+0x300, DM_Save_Zone_Cmd);
        break;
    default:
        break;
    }
}

void DM_Clear_Error(FDCAN_HandleTypeDef *hfdcan, uint8_t mode, uint32_t ID)
{
    switch (mode)
    {
    case 1:
        CAN_Motor_DM_Commom_Cmd(hfdcan, ID, DM_Clear_Error_Cmd);
        break;
    case 2:
        CAN_Motor_DM_Commom_Cmd(hfdcan, ID+0x100, DM_Clear_Error_Cmd);
        break;
    case 3:
        CAN_Motor_DM_Commom_Cmd(hfdcan, ID+0x200, DM_Clear_Error_Cmd);
        break;
    case 4:
        CAN_Motor_DM_Commom_Cmd(hfdcan, ID+0x300, DM_Clear_Error_Cmd);
        break;
    default:
        break;
    }
}
