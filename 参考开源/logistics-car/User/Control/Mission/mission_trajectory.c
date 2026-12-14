#include "mission_trajectory.h"

#include "navigation_config.h"

#include <string.h>

static MissionTrajectory_State_t trajectory_state;
static MissionTrajectory_Sample_t trajectory_samples[FIELD_NAV_TEB_BUFFER_CAPACITY];
static uint16_t trajectory_session_id;
static uint16_t trajectory_sample_count;
static uint16_t trajectory_received_count;
static uint16_t trajectory_consume_index;
static uint32_t trajectory_duration_ms;
static uint32_t trajectory_start_tick;
static uint32_t trajectory_last_consume_tick;
static uint16_t trajectory_expected_crc;
static uint16_t trajectory_running_crc;
static uint8_t trajectory_fault;

static uint32_t MissionTrajectory_ReadU32(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8U) |
           ((uint32_t)data[2] << 16U) |
           ((uint32_t)data[3] << 24U);
}

static int32_t MissionTrajectory_ReadI32(const uint8_t *data)
{
    return (int32_t)MissionTrajectory_ReadU32(data);
}

static uint16_t MissionTrajectory_Crc16Update(uint16_t crc,
                                              const uint8_t *data,
                                              uint16_t length)
{
    uint16_t index;

    for (index = 0U; index < length; index++)
    {
        uint8_t bit;
        crc ^= data[index];
        for (bit = 0U; bit < 8U; bit++)
        {
            crc = (crc & 1U) != 0U
                ? (uint16_t)((crc >> 1U) ^ 0xA001U)
                : (uint16_t)(crc >> 1U);
        }
    }
    return crc;
}

static bool MissionTrajectory_SampleValid(
    const MissionTrajectory_Sample_t *sample)
{
    if (sample == NULL)
    {
        return false;
    }
    if ((sample->vx_mm_s > (int32_t)FIELD_NAV_TEB_MAX_LINEAR_MM_S) ||
        (sample->vx_mm_s < -(int32_t)FIELD_NAV_TEB_MAX_LINEAR_MM_S) ||
        (sample->vy_mm_s > (int32_t)FIELD_NAV_TEB_MAX_LINEAR_MM_S) ||
        (sample->vy_mm_s < -(int32_t)FIELD_NAV_TEB_MAX_LINEAR_MM_S) ||
        (sample->vw_mrad_s > (int32_t)FIELD_NAV_TEB_MAX_YAW_MRAD_S) ||
        (sample->vw_mrad_s < -(int32_t)FIELD_NAV_TEB_MAX_YAW_MRAD_S))
    {
        return false;
    }
    return true;
}

void MissionTrajectory_Init(void)
{
    memset(trajectory_samples, 0, sizeof(trajectory_samples));
    trajectory_state = MISSION_TRAJECTORY_STATE_IDLE;
    trajectory_session_id = 0U;
    trajectory_sample_count = 0U;
    trajectory_received_count = 0U;
    trajectory_consume_index = 0U;
    trajectory_duration_ms = 0U;
    trajectory_start_tick = 0U;
    trajectory_last_consume_tick = 0U;
    trajectory_expected_crc = 0U;
    trajectory_running_crc = 0U;
    trajectory_fault = 0U;
}

bool MissionTrajectory_Begin(uint16_t session_id,
                             uint16_t sample_count,
                             uint32_t duration_ms,
                             uint16_t trajectory_crc)
{
    if ((FIELD_NAV_TEB_STREAM_ENABLE == 0U) ||
        (session_id == 0U) ||
        (sample_count == 0U) ||
        (sample_count > FIELD_NAV_TEB_BUFFER_CAPACITY) ||
        (duration_ms == 0U) ||
        (trajectory_state == MISSION_TRAJECTORY_STATE_ACTIVE))
    {
        return false;
    }

    trajectory_state = MISSION_TRAJECTORY_STATE_RECEIVING;
    trajectory_session_id = session_id;
    trajectory_sample_count = sample_count;
    trajectory_received_count = 0U;
    trajectory_consume_index = 0U;
    trajectory_duration_ms = duration_ms;
    trajectory_expected_crc = trajectory_crc;
    trajectory_running_crc = 0xFFFFU;
    trajectory_fault = 0U;
    return true;
}

bool MissionTrajectory_PushChunk(uint16_t session_id,
                                 uint16_t start_index,
                                 const uint8_t *payload,
                                 uint8_t sample_count,
                                 uint16_t payload_length)
{
    uint8_t index;

    if ((trajectory_state != MISSION_TRAJECTORY_STATE_RECEIVING) ||
        (payload == NULL) ||
        (session_id != trajectory_session_id) ||
        (start_index != trajectory_received_count) ||
        (sample_count == 0U) ||
        ((uint32_t)sample_count * MISSION_TRAJECTORY_SAMPLE_WIRE_SIZE !=
         payload_length) ||
        ((uint32_t)trajectory_received_count + sample_count >
         trajectory_sample_count))
    {
        return false;
    }

    for (index = 0U; index < sample_count; index++)
    {
        const uint8_t *wire = payload +
            ((uint16_t)index * MISSION_TRAJECTORY_SAMPLE_WIRE_SIZE);
        MissionTrajectory_Sample_t *sample =
            &trajectory_samples[trajectory_received_count + index];

        sample->t_ms = MissionTrajectory_ReadU32(wire);
        sample->x_mm = MissionTrajectory_ReadI32(wire + 4U);
        sample->y_mm = MissionTrajectory_ReadI32(wire + 8U);
        sample->yaw_cdeg = MissionTrajectory_ReadI32(wire + 12U);
        sample->vx_mm_s = MissionTrajectory_ReadI32(wire + 16U);
        sample->vy_mm_s = MissionTrajectory_ReadI32(wire + 20U);
        sample->vw_mrad_s = MissionTrajectory_ReadI32(wire + 24U);
        if (!MissionTrajectory_SampleValid(sample) ||
            ((trajectory_received_count + index > 0U) &&
             (sample->t_ms <= trajectory_samples[
                trajectory_received_count + index - 1U].t_ms)))
        {
            trajectory_fault = 1U;
            trajectory_state = MISSION_TRAJECTORY_STATE_FAULT;
            return false;
        }
    }

    trajectory_running_crc = MissionTrajectory_Crc16Update(
        trajectory_running_crc, payload, payload_length);
    trajectory_received_count = (uint16_t)(trajectory_received_count + sample_count);
    return true;
}

bool MissionTrajectory_Commit(uint16_t session_id, uint16_t trajectory_crc)
{
    if ((trajectory_state != MISSION_TRAJECTORY_STATE_RECEIVING) ||
        (session_id != trajectory_session_id) ||
        (trajectory_crc != trajectory_expected_crc) ||
        (trajectory_received_count != trajectory_sample_count) ||
        (trajectory_sample_count == 0U) ||
        (trajectory_samples[trajectory_sample_count - 1U].t_ms !=
         trajectory_duration_ms) ||
        (trajectory_running_crc != trajectory_expected_crc))
    {
        trajectory_fault = 1U;
        trajectory_state = MISSION_TRAJECTORY_STATE_FAULT;
        return false;
    }
    trajectory_state = MISSION_TRAJECTORY_STATE_COMMITTED;
    return true;
}

bool MissionTrajectory_Start(uint16_t session_id, uint32_t now_tick)
{
    if ((FIELD_NAV_TEB_STREAM_ENABLE == 0U) ||
        (trajectory_state != MISSION_TRAJECTORY_STATE_COMMITTED) ||
        (session_id != trajectory_session_id))
    {
        return false;
    }
    trajectory_state = MISSION_TRAJECTORY_STATE_ACTIVE;
    trajectory_consume_index = 0U;
    trajectory_start_tick = now_tick;
    trajectory_last_consume_tick = now_tick;
    return true;
}

bool MissionTrajectory_Cancel(uint16_t session_id)
{
    if ((trajectory_state == MISSION_TRAJECTORY_STATE_IDLE) ||
        (session_id != trajectory_session_id))
    {
        return false;
    }
    trajectory_state = MISSION_TRAJECTORY_STATE_IDLE;
    trajectory_fault = 0U;
    trajectory_sample_count = 0U;
    trajectory_received_count = 0U;
    trajectory_consume_index = 0U;
    return true;
}

MissionTrajectory_ConsumeResult_t MissionTrajectory_Consume(
    uint32_t now_tick,
    MissionTrajectory_Sample_t *sample)
{
    uint32_t elapsed_ms;
    uint32_t sample_age_ms;

    if ((trajectory_state == MISSION_TRAJECTORY_STATE_FAULT) ||
        (sample == NULL))
    {
        return MISSION_TRAJECTORY_CONSUME_FAULT;
    }
    if (trajectory_state != MISSION_TRAJECTORY_STATE_ACTIVE)
    {
        return trajectory_state == MISSION_TRAJECTORY_STATE_DONE
            ? MISSION_TRAJECTORY_CONSUME_COMPLETE
            : MISSION_TRAJECTORY_CONSUME_WAIT;
    }
    if (trajectory_consume_index >= trajectory_sample_count)
    {
        trajectory_state = MISSION_TRAJECTORY_STATE_DONE;
        return MISSION_TRAJECTORY_CONSUME_COMPLETE;
    }

    elapsed_ms = (uint32_t)(now_tick - trajectory_start_tick);
    if ((uint32_t)(now_tick - trajectory_last_consume_tick) >
        FIELD_NAV_TEB_WATCHDOG_MS)
    {
        trajectory_fault = 1U;
        trajectory_state = MISSION_TRAJECTORY_STATE_FAULT;
        return MISSION_TRAJECTORY_CONSUME_FAULT;
    }
    if (elapsed_ms < trajectory_samples[trajectory_consume_index].t_ms)
    {
        return MISSION_TRAJECTORY_CONSUME_WAIT;
    }
    sample_age_ms = elapsed_ms - trajectory_samples[
        trajectory_consume_index].t_ms;
    if (sample_age_ms > FIELD_NAV_TEB_WATCHDOG_MS)
    {
        trajectory_fault = 1U;
        trajectory_state = MISSION_TRAJECTORY_STATE_FAULT;
        return MISSION_TRAJECTORY_CONSUME_FAULT;
    }

    *sample = trajectory_samples[trajectory_consume_index];
    trajectory_consume_index++;
    trajectory_last_consume_tick = now_tick;
    return MISSION_TRAJECTORY_CONSUME_READY;
}

bool MissionTrajectory_GetStatus(MissionTrajectory_Status_t *status)
{
    if (status == NULL)
    {
        return false;
    }
    status->state = trajectory_state;
    status->session_id = trajectory_session_id;
    status->sample_count = trajectory_sample_count;
    status->received_count = trajectory_received_count;
    status->consume_index = trajectory_consume_index;
    status->buffered_count = trajectory_state == MISSION_TRAJECTORY_STATE_ACTIVE
        ? (uint16_t)(trajectory_sample_count - trajectory_consume_index)
        : trajectory_received_count;
    status->duration_ms = trajectory_duration_ms;
    status->start_tick = trajectory_start_tick;
    status->last_consume_tick = trajectory_last_consume_tick;
    status->fault = trajectory_fault;
    return true;
}
