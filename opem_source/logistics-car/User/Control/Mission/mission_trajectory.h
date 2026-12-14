#ifndef MISSION_TRAJECTORY_H
#define MISSION_TRAJECTORY_H

#include <stdbool.h>
#include <stdint.h>

#define MISSION_TRAJECTORY_SAMPLE_WIRE_SIZE 28U

typedef enum
{
    MISSION_TRAJECTORY_STATE_IDLE = 0U,
    MISSION_TRAJECTORY_STATE_RECEIVING,
    MISSION_TRAJECTORY_STATE_COMMITTED,
    MISSION_TRAJECTORY_STATE_ACTIVE,
    MISSION_TRAJECTORY_STATE_DONE,
    MISSION_TRAJECTORY_STATE_FAULT
} MissionTrajectory_State_t;

typedef enum
{
    MISSION_TRAJECTORY_CONSUME_WAIT = 0U,
    MISSION_TRAJECTORY_CONSUME_READY,
    MISSION_TRAJECTORY_CONSUME_COMPLETE,
    MISSION_TRAJECTORY_CONSUME_FAULT
} MissionTrajectory_ConsumeResult_t;

/* 轨迹点使用明确的小端线协议单位，不能直接把该结构体内存发送到串口。 */
typedef struct
{
    uint32_t t_ms;
    int32_t x_mm;
    int32_t y_mm;
    int32_t yaw_cdeg;
    int32_t vx_mm_s;
    int32_t vy_mm_s;
    int32_t vw_mrad_s;
} MissionTrajectory_Sample_t;

typedef struct
{
    MissionTrajectory_State_t state;
    uint16_t session_id;
    uint16_t sample_count;
    uint16_t received_count;
    uint16_t consume_index;
    uint16_t buffered_count;
    uint32_t duration_ms;
    uint32_t start_tick;
    uint32_t last_consume_tick;
    uint8_t fault;
} MissionTrajectory_Status_t;

void MissionTrajectory_Init(void);
bool MissionTrajectory_Begin(uint16_t session_id,
                             uint16_t sample_count,
                             uint32_t duration_ms,
                             uint16_t trajectory_crc);
bool MissionTrajectory_PushChunk(uint16_t session_id,
                                 uint16_t start_index,
                                 const uint8_t *payload,
                                 uint8_t sample_count,
                                 uint16_t payload_length);
bool MissionTrajectory_Commit(uint16_t session_id, uint16_t trajectory_crc);
bool MissionTrajectory_Start(uint16_t session_id, uint32_t now_tick);
bool MissionTrajectory_Cancel(uint16_t session_id);
MissionTrajectory_ConsumeResult_t MissionTrajectory_Consume(
    uint32_t now_tick,
    MissionTrajectory_Sample_t *sample);
bool MissionTrajectory_GetStatus(MissionTrajectory_Status_t *status);

#endif
