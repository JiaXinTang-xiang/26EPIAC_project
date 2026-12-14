#ifndef _RADAR_REVEICE_H_
#define _RADAR_REVEICE_H_

#include "fdcan.h"

#include <string.h>
#include <stdbool.h>
#include <stdint.h>

#define RADAR_REVICE_MAX_TARGETS       32U
#define RADAR_REVICE_ONLINE_TIMEOUT_MS 500U

typedef struct
{
  uint8_t id;
  float longitudinal_distance_m;
  float lateral_distance_m;
  float longitudinal_speed_mps;
  float lateral_speed_mps;
  uint8_t dynamic_property;
  float rcs_db;
} Radar_Target_t;

typedef struct
{
  Radar_Target_t decoded;
  uint8_t raw_data[8];
} Radar_Target_Raw_t;

typedef struct
{
  uint32_t identifier;
  uint32_t count;
  uint8_t data[8];
} Radar_Raw_Frame_t;

typedef struct
{
  uint32_t callback_count;
  uint32_t frame_count;
  uint32_t standard_frame_count;
  uint32_t invalid_length_count;
  uint32_t ignored_id_count;
  Radar_Raw_Frame_t last_status;
  Radar_Raw_Frame_t last_heartbeat;
} Radar_Receive_Diagnostics_t;

/* 初始化雷达数据。 */
void Radar_Receive_Init(void);

/* 输入一帧雷达 CAN 数据，由 CAN1 接收回调调用。 */
void Radar_Receive_Input_Frame(uint32_t can_id, const uint8_t data[8]);

/* 获取本次扫描的目标数量、测量计数和指定目标。 */
uint8_t Radar_Receive_Get_Target_Count(void);
uint16_t Radar_Receive_Get_Measurement_Count(void);
bool Radar_Receive_Get_Target(uint8_t index, Radar_Target_t *target);
bool Radar_Receive_Get_Target_Raw(uint8_t index, Radar_Target_Raw_t *target);
uint8_t Radar_Receive_Get_Reported_Target_Count(void);
uint8_t Radar_Receive_Get_Interface_Version(void);
bool Radar_Receive_Is_Online(void);
void Radar_Receive_Get_Diagnostics(Radar_Receive_Diagnostics_t *diagnostics);

/* 解析一帧 0x60B 目标数据。 */
bool Radar_Receive_Decode_Target(const uint8_t data[8], Radar_Target_t *target);

#endif
