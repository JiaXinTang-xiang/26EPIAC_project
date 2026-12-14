#include "Radar_reveice.h"

/* 雷达默认 SensorID 为 0，对应目标列表帧 0x60A 和目标数据帧 0x60B。 */
#define RADAR_REVICE_TARGET_HEAD_ID 0x60AU
#define RADAR_REVICE_TARGET_DATA_ID 0x60BU
#define RADAR_REVICE_STATUS_ID      0x201U
#define RADAR_REVICE_HEARTBEAT_ID   0x700U

static Radar_Target_t radar_revice_targets[RADAR_REVICE_MAX_TARGETS];
static uint8_t radar_revice_target_raw_data[RADAR_REVICE_MAX_TARGETS][8];
static volatile uint8_t radar_revice_target_count;
static volatile uint8_t radar_revice_reported_target_count;
static volatile uint8_t radar_revice_interface_version;
static volatile uint16_t radar_revice_measurement_count;
static volatile uint32_t radar_revice_last_tick;
static volatile uint32_t radar_revice_callback_count;
static volatile uint32_t radar_revice_frame_count;
static volatile uint32_t radar_revice_standard_frame_count;
static volatile uint32_t radar_revice_invalid_length_count;
static volatile uint32_t radar_revice_ignored_id_count;
static Radar_Raw_Frame_t radar_revice_last_status;
static Radar_Raw_Frame_t radar_revice_last_heartbeat;

static void Radar_Receive_Record_Raw_Frame(Radar_Raw_Frame_t *frame,
                                           uint32_t identifier,
                                           const uint8_t data[8])
{
  if ((frame == NULL) || (data == NULL))
  {
    return;
  }

  frame->identifier = identifier;
  frame->count++;
  memcpy(frame->data, data, sizeof(frame->data));
}

/**
 * @brief 清空雷达目标列表。
 */
void Radar_Receive_Init(void)
{
  memset(radar_revice_targets, 0, sizeof(radar_revice_targets));
  memset(radar_revice_target_raw_data, 0, sizeof(radar_revice_target_raw_data));
  radar_revice_target_count = 0U;
  radar_revice_reported_target_count = 0U;
  radar_revice_interface_version = 0U;
  radar_revice_measurement_count = 0U;
  radar_revice_last_tick = 0U;
  radar_revice_callback_count = 0U;
  radar_revice_frame_count = 0U;
  radar_revice_standard_frame_count = 0U;
  radar_revice_invalid_length_count = 0U;
  radar_revice_ignored_id_count = 0U;
  memset(&radar_revice_last_status, 0, sizeof(radar_revice_last_status));
  memset(&radar_revice_last_heartbeat, 0, sizeof(radar_revice_last_heartbeat));
}

uint8_t Radar_Receive_Get_Target_Count(void)
{
  return radar_revice_target_count;
}

uint16_t Radar_Receive_Get_Measurement_Count(void)
{
  return radar_revice_measurement_count;
}

/**
 * @brief 获取目标列表中的一个目标。
 * @param index 目标序号，范围为 0 到目标数量减 1。
 * @param target 目标数据输出地址。
 */
bool Radar_Receive_Get_Target(uint8_t index, Radar_Target_t *target)
{
  if ((target == NULL) || (index >= radar_revice_target_count))
  {
    return false;
  }

  *target = radar_revice_targets[index];
  return true;
}

bool Radar_Receive_Get_Target_Raw(uint8_t index, Radar_Target_Raw_t *target)
{
  if ((target == NULL) || (index >= radar_revice_target_count))
  {
    return false;
  }

  target->decoded = radar_revice_targets[index];
  memcpy(target->raw_data, radar_revice_target_raw_data[index], sizeof(target->raw_data));
  return true;
}

uint8_t Radar_Receive_Get_Reported_Target_Count(void)
{
  return radar_revice_reported_target_count;
}

uint8_t Radar_Receive_Get_Interface_Version(void)
{
  return radar_revice_interface_version;
}

/**
 * @brief 判断最近 500 ms 内是否收到雷达目标列表数据。
 */
bool Radar_Receive_Is_Online(void)
{
  if (radar_revice_last_tick == 0U)
  {
    return false;
  }

  return (HAL_GetTick() - radar_revice_last_tick) <= RADAR_REVICE_ONLINE_TIMEOUT_MS;
}

void Radar_Receive_Get_Diagnostics(Radar_Receive_Diagnostics_t *diagnostics)
{
  if (diagnostics == NULL)
  {
    return;
  }

  diagnostics->callback_count = radar_revice_callback_count;
  diagnostics->frame_count = radar_revice_frame_count;
  diagnostics->standard_frame_count = radar_revice_standard_frame_count;
  diagnostics->invalid_length_count = radar_revice_invalid_length_count;
  diagnostics->ignored_id_count = radar_revice_ignored_id_count;
  diagnostics->last_status = radar_revice_last_status;
  diagnostics->last_heartbeat = radar_revice_last_heartbeat;
}

/**
 * @brief 解析雷达单个目标数据。
 * @param data 0x60B 帧的 8 字节数据。
 * @param target 解析后的目标信息。
 * @return 参数有效时返回 true。
 *
 * 距离单位为 m，速度单位为 m/s。纵向为雷达正前方，横向正负方向
 * 由雷达安装方向决定；侧装时上层需要再转换到底盘坐标系。
 */
bool Radar_Receive_Decode_Target(const uint8_t data[8], Radar_Target_t *target)
{
  uint16_t distance_long_raw;
  uint16_t distance_lat_raw;
  uint16_t speed_long_raw;
  uint16_t speed_lat_raw;

  if ((data == NULL) || (target == NULL))
  {
    return false;
  }

  /* 跨字节字段按通信协议第 9.4 节的公式拼接。 */
  distance_long_raw = (uint16_t)(((uint16_t)data[1] << 5U) | ((uint16_t)data[2] >> 3U));
  distance_lat_raw = (uint16_t)(((uint16_t)(data[2] & 0x07U) << 8U) | data[3]);
  speed_long_raw = (uint16_t)(((uint16_t)data[4] << 2U) | ((uint16_t)data[5] >> 6U));
  speed_lat_raw = (uint16_t)(((uint16_t)(data[5] & 0x3FU) << 3U) | ((uint16_t)data[6] >> 5U));

  target->id = data[0];
  target->longitudinal_distance_m = (float)distance_long_raw * 0.1f - 500.0f;
  target->lateral_distance_m = (float)distance_lat_raw * 0.1f - 102.3f;
  target->longitudinal_speed_mps = (float)speed_long_raw * 0.25f - 128.0f;
  target->lateral_speed_mps = (float)speed_lat_raw * 0.25f - 64.0f;
  target->dynamic_property = data[6] & 0x07U;
  target->rcs_db = (float)data[7] * 0.5f - 64.0f;
  return true;
}

/**
 * @brief 保存一帧雷达数据。
 * @param can_id 标准 CAN 帧 ID。
 * @param data CAN 帧的 8 字节数据。
 *
 * 收到 0x60A 表示一次新扫描开始，先清空上一轮目标；随后收到的
 * 0x60B 按顺序存入目标数组。超过数组容量的目标直接忽略。
 */
void Radar_Receive_Input_Frame(uint32_t can_id, const uint8_t data[8])
{
  if (data == NULL)
  {
    return;
  }

  if (can_id == RADAR_REVICE_TARGET_HEAD_ID)
  {
    radar_revice_target_count = 0U;
    radar_revice_reported_target_count = data[0];
    radar_revice_interface_version = (uint8_t)((data[3] >> 4U) & 0x0FU);
    radar_revice_measurement_count =
        ((uint16_t)data[1] << 8U) | (uint16_t)data[2];
    radar_revice_last_tick = HAL_GetTick();
  }
  else if ((can_id == RADAR_REVICE_TARGET_DATA_ID) && (radar_revice_target_count < RADAR_REVICE_MAX_TARGETS))
  {
    if (Radar_Receive_Decode_Target(data, &radar_revice_targets[radar_revice_target_count]))
    {
      memcpy(radar_revice_target_raw_data[radar_revice_target_count], data, 8U);
      radar_revice_target_count++;
      radar_revice_last_tick = HAL_GetTick();
    }
  }
}

/**
 * @brief FDCAN FIFO0 接收完成回调。
 *
 * CAN1 专门连接雷达。回调只读取并解析 0x60A、0x60B，不执行底盘动作。
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  FDCAN_RxHeaderTypeDef rx_header;
  uint8_t rx_data[8];

  (void)RxFifo0ITs;
  if (hfdcan != &hfdcan1)
  {
    return;
  }

  radar_revice_callback_count++;

  while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
  {
    radar_revice_frame_count++;
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)
    {
      return;
    }
    if (rx_header.IdType != FDCAN_STANDARD_ID)
    {
      radar_revice_ignored_id_count++;
      continue;
    }

    if (rx_header.DataLength != FDCAN_DLC_BYTES_8)
    {
      radar_revice_invalid_length_count++;
      continue;
    }

    radar_revice_standard_frame_count++;
    if (rx_header.Identifier == RADAR_REVICE_STATUS_ID)
    {
      Radar_Receive_Record_Raw_Frame(&radar_revice_last_status,
                                     rx_header.Identifier,
                                     rx_data);
      radar_revice_ignored_id_count++;
      continue;
    }

    if (rx_header.Identifier == RADAR_REVICE_HEARTBEAT_ID)
    {
      Radar_Receive_Record_Raw_Frame(&radar_revice_last_heartbeat,
                                     rx_header.Identifier,
                                     rx_data);
      radar_revice_ignored_id_count++;
      continue;
    }

    if ((rx_header.Identifier != RADAR_REVICE_TARGET_HEAD_ID) &&
        (rx_header.Identifier != RADAR_REVICE_TARGET_DATA_ID))
    {
      radar_revice_ignored_id_count++;
      continue;
    }

    Radar_Receive_Input_Frame(rx_header.Identifier, rx_data);
  }
}
