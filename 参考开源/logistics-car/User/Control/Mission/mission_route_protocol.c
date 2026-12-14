#include "mission_route_protocol.h"
#include "rx_service.h"
#include "health_monitor.h"

#include "mission_route_runtime.h"
#include "mission_area_action_runner.h"
#include "localization.h"
#include "field_navigation.h"

#include <string.h>

#define ROUTE_SYNC_0 0xAAU
#define ROUTE_SYNC_1 0x55U
#define ROUTE_STAGE_CAPACITY MISSION_ROUTE_MAX_WAYPOINTS

typedef enum
{
    ROUTE_RX_SYNC_0 = 0U,
    ROUTE_RX_SYNC_1,
    ROUTE_RX_TYPE,
    ROUTE_RX_LENGTH_LO,
    ROUTE_RX_LENGTH_HI,
    ROUTE_RX_PAYLOAD,
    ROUTE_RX_CRC_LO,
    ROUTE_RX_CRC_HI
} RouteRxState_t;

static RouteRxState_t route_rx_state;
static uint8_t route_rx_type;
static uint16_t route_rx_length;
static uint16_t route_rx_index;
static uint16_t route_rx_crc;
static uint8_t route_rx_payload[MISSION_ROUTE_PROTOCOL_MAX_PAYLOAD];
static MissionRouteProtocol_SendFrameFn route_send_frame;
static MissionRoute_Waypoint_t route_staging[ROUTE_STAGE_CAPACITY];
static uint16_t route_id;
static uint16_t route_expected_count;
static uint16_t route_expected_chunks;
static uint16_t route_received_count;
static uint16_t route_received_chunks;
static uint16_t route_expected_crc;
static uint16_t route_running_crc;
static bool route_transaction_active;
static bool route_committed;
static uint8_t route_upload_version;  // BEGIN版本：普通v1、切线圆角v4、入口移动旋转v5；旧v2/v3拒绝

static uint16_t RouteProtocol_Crc16_Update(uint16_t crc, uint8_t byte)
{
    uint8_t bit;

    crc ^= byte;
    for (bit = 0U; bit < 8U; bit++)
    {
        crc = (crc & 1U) ? (uint16_t)((crc >> 1U) ^ 0xA001U)
                         : (uint16_t)(crc >> 1U);
    }
    return crc;
}

static uint16_t RouteProtocol_Crc16(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    uint16_t index;

    for (index = 0U; index < length; index++)
    {
        crc = RouteProtocol_Crc16_Update(crc, data[index]);
    }
    return crc;
}

static uint16_t RouteProtocol_ReadLe16(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8U);
}

static uint32_t RouteProtocol_ReadLe32(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8U) |
           ((uint32_t)data[2] << 16U) |
           ((uint32_t)data[3] << 24U);
}

static void RouteProtocol_WriteLe16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8U);
}

static void RouteProtocol_SendResult(uint8_t message_type, uint8_t status)
{
    uint8_t payload[4U];

    if (route_send_frame == NULL)
    {
        return;
    }
    payload[0] = message_type;
    payload[1] = status;
    RouteProtocol_WriteLe16(&payload[2], route_id);
    (void)route_send_frame(MISSION_ROUTE_PROTOCOL_MSG_ACK, payload, 4U);
}

static void RouteProtocol_WriteLe32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8U);
    data[2] = (uint8_t)(value >> 16U);
    data[3] = (uint8_t)(value >> 24U);
}

static void RouteProtocol_SendTrajectoryResult(uint8_t message_type,
                                               uint8_t status,
                                               uint16_t session_id)
{
    uint8_t payload[4U];

    if (route_send_frame == NULL)
    {
        return;
    }
    payload[0] = message_type;
    payload[1] = status;
    RouteProtocol_WriteLe16(&payload[2], session_id);
    (void)route_send_frame(MISSION_TRAJECTORY_PROTOCOL_MSG_ACK,
                            payload, sizeof(payload));
}

static void RouteProtocol_SendTrajectoryStatus(uint16_t session_id)
{
    MissionTrajectory_Status_t status = {0};
    uint8_t payload[24U] = {0};

    if ((route_send_frame == NULL) || !MissionTrajectory_GetStatus(&status))
    {
        return;
    }
    payload[0] = (uint8_t)status.state;
    payload[1] = status.fault;
    RouteProtocol_WriteLe16(&payload[2], status.session_id);
    RouteProtocol_WriteLe16(&payload[4], status.sample_count);
    RouteProtocol_WriteLe16(&payload[6], status.received_count);
    RouteProtocol_WriteLe16(&payload[8], status.consume_index);
    RouteProtocol_WriteLe16(&payload[10], status.buffered_count);
    RouteProtocol_WriteLe32(&payload[12], status.duration_ms);
    RouteProtocol_WriteLe32(&payload[16], status.start_tick);
    RouteProtocol_WriteLe32(&payload[20], status.last_consume_tick);
    (void)route_send_frame(MISSION_TRAJECTORY_PROTOCOL_MSG_STATUS,
                            payload, sizeof(payload));
    (void)session_id;
}

static void RouteProtocol_HandleTrajectoryBegin(const uint8_t *payload,
                                                uint16_t length)
{
    uint16_t session_id;
    uint16_t sample_count;
    uint32_t duration_ms;
    uint16_t trajectory_crc;
    bool accepted;

    if ((payload == NULL) || (length != 11U) ||
        (payload[0] != MISSION_TRAJECTORY_PROTOCOL_VERSION))
    {
        RouteProtocol_SendTrajectoryResult(
            MISSION_TRAJECTORY_PROTOCOL_MSG_BEGIN, 1U, 0U);
        return;
    }
    session_id = RouteProtocol_ReadLe16(&payload[1]);
    sample_count = RouteProtocol_ReadLe16(&payload[3]);
    duration_ms = RouteProtocol_ReadLe32(&payload[5]);
    trajectory_crc = RouteProtocol_ReadLe16(&payload[9]);
    accepted = MissionTrajectory_Begin(session_id, sample_count,
                                       duration_ms, trajectory_crc);
    RouteProtocol_SendTrajectoryResult(
        MISSION_TRAJECTORY_PROTOCOL_MSG_BEGIN, accepted ? 0U : 1U,
        session_id);
}

static void RouteProtocol_HandleTrajectoryChunk(const uint8_t *payload,
                                                uint16_t length)
{
    uint16_t session_id;
    uint16_t start_index;
    uint8_t sample_count;
    bool accepted;

    if ((payload == NULL) || (length < 5U))
    {
        RouteProtocol_SendTrajectoryResult(
            MISSION_TRAJECTORY_PROTOCOL_MSG_CHUNK, 1U, 0U);
        return;
    }
    session_id = RouteProtocol_ReadLe16(&payload[0]);
    start_index = RouteProtocol_ReadLe16(&payload[2]);
    sample_count = payload[4];
    accepted = MissionTrajectory_PushChunk(
        session_id, start_index, &payload[5], sample_count,
        (uint16_t)(length - 5U));
    RouteProtocol_SendTrajectoryResult(
        MISSION_TRAJECTORY_PROTOCOL_MSG_CHUNK, accepted ? 0U : 1U,
        session_id);
}

static void RouteProtocol_HandleTrajectoryCommit(const uint8_t *payload,
                                                 uint16_t length)
{
    uint16_t session_id;
    bool accepted;

    if ((payload == NULL) || (length != 4U))
    {
        RouteProtocol_SendTrajectoryResult(
            MISSION_TRAJECTORY_PROTOCOL_MSG_COMMIT, 1U, 0U);
        return;
    }
    session_id = RouteProtocol_ReadLe16(&payload[0]);
    accepted = MissionTrajectory_Commit(session_id,
                                        RouteProtocol_ReadLe16(&payload[2]));
    RouteProtocol_SendTrajectoryResult(
        MISSION_TRAJECTORY_PROTOCOL_MSG_COMMIT, accepted ? 0U : 1U,
        session_id);
}

static void RouteProtocol_HandleTrajectoryControl(uint8_t message_type,
                                                  const uint8_t *payload,
                                                  uint16_t length)
{
    uint16_t session_id;
    bool accepted = false;

    if ((payload == NULL) || (length != 2U))
    {
        RouteProtocol_SendTrajectoryResult(message_type, 1U, 0U);
        return;
    }
    session_id = RouteProtocol_ReadLe16(payload);
    if (message_type == MISSION_TRAJECTORY_PROTOCOL_MSG_START)
    {
        /* 轨迹流不能夺取正在执行的路线或机械动作的底盘控制权。 */
        accepted = (MissionRoute_GetState(MissionRoute_Runtime_Get()) !=
                    MISSION_ROUTE_STATE_ACTIVE) &&
                   (MissionAreaAction_GetStatus() !=
                    MISSION_AREA_ACTION_STATUS_ACTIVE) &&
                   (MissionAreaAction_GetStatus() !=
                    MISSION_AREA_ACTION_STATUS_HANDOFF_READY) &&
                   MissionTrajectory_Start(session_id, HAL_GetTick());
    }
    else if (message_type == MISSION_TRAJECTORY_PROTOCOL_MSG_CANCEL)
    {
        accepted = MissionTrajectory_Cancel(session_id);
    }
    else
    {
        RouteProtocol_SendTrajectoryStatus(session_id);
        return;
    }
    RouteProtocol_SendTrajectoryResult(message_type, accepted ? 0U : 1U,
                                       session_id);
}

static void RouteProtocol_WriteLocalizationDiagnostics(
    uint8_t *data, const LocalizationDiagnostics_t *diagnostics)
{
    uint8_t index;

    data[0] = diagnostics->pose_valid;
    data[1] = diagnostics->hwt101_valid;
    data[2] = diagnostics->wheel_valid_mask;
    data[3] = diagnostics->wheel_stale_mask;
    for (index = 0U; index < 4U; ++index)
    {
        RouteProtocol_WriteLe32(&data[4U + 4U * index],
                                diagnostics->wheel_age_ms[index]);
    }
}

/*============================== 区域诊断显式线序编码 ==============================*/
static void RouteProtocol_WriteAreaDiagnostics(
    uint8_t *data, const MissionAreaActionDiagnostics_t *diagnostics)
{
    data[0] = diagnostics->action;
    data[1] = diagnostics->action_arg;
    data[2] = diagnostics->status;
    data[3] = diagnostics->phase;
    data[4] = diagnostics->wait_reason;
    data[5] = diagnostics->target_index;
    data[6] = diagnostics->target_color;
    data[7] = diagnostics->target_ring;
    RouteProtocol_WriteLe16(&data[8], diagnostics->session);
    data[10] = diagnostics->mechanical_result;
    data[11] = diagnostics->mechanical_busy;
    data[12] = diagnostics->camera_error;
    data[13] = diagnostics->flags;
    data[14] = diagnostics->retry_count;
    data[15] = diagnostics->fault_kind;
    RouteProtocol_WriteLe32(&data[16], diagnostics->action_elapsed_ms);
    RouteProtocol_WriteLe32(&data[20], diagnostics->phase_elapsed_ms);
    RouteProtocol_WriteLe32(&data[24], diagnostics->wait_elapsed_ms);
    RouteProtocol_WriteLe32(&data[28], diagnostics->tick);
}

static void RouteProtocol_SendStatus(void)
{
    MissionRoute_t *route = MissionRoute_Runtime_Get();
    field_pose_t pose = {0};
    uint8_t payload[MISSION_ROUTE_STATUS_PAYLOAD_SIZE] = {0};
    FieldNavigationDiagnostics_t diagnostics = {0};
    MissionRouteFaultSnapshot_t first_fault = {0};
    LocalizationDiagnostics_t localization = {0};
    MissionAreaActionDiagnostics_t area = {0};
    MissionAreaActionDiagnostics_t area_first = {0};
    int32_t x_mm;
    int32_t y_mm;
    int16_t yaw_cdeg;

    if (route_send_frame == NULL)
    {
        return;
    }
    payload[0] = (uint8_t)MissionRoute_GetState(route);
    payload[1] = MissionRoute_GetCurrentIndex(route);
    payload[2] = route->waypoint_count;
    payload[3] = route_transaction_active ? 1U : 0U;
    payload[4] = route_committed ? 1U : 0U;
    payload[5] = MissionRoute_Runtime_GetStartPointId();
    if (Localization_Get_Pose(&pose))
    {
        x_mm = (int32_t)pose.x_mm;
        y_mm = (int32_t)pose.y_mm;
        yaw_cdeg = (int16_t)(pose.yaw_deg * 100.0f);
        payload[6] = (uint8_t)x_mm;
        payload[7] = (uint8_t)(x_mm >> 8);
        payload[8] = (uint8_t)(x_mm >> 16);
        payload[9] = (uint8_t)(x_mm >> 24);
        payload[10] = (uint8_t)y_mm;
        payload[11] = (uint8_t)(y_mm >> 8);
        payload[12] = (uint8_t)(y_mm >> 16);
        payload[13] = (uint8_t)(y_mm >> 24);
        payload[14] = (uint8_t)yaw_cdeg;
        payload[15] = (uint8_t)(yaw_cdeg >> 8);
        payload[16] = pose.valid;
    }
    (void)FieldNavigation_Get_Diagnostics(&diagnostics);
    payload[17] = (uint8_t)diagnostics.state;
    payload[18] = (uint8_t)diagnostics.fault;
    payload[19] = diagnostics.last_pose_valid;
    /* Keep live navigation state (including normal IDLE after cleanup) and
     * the original pre-cleanup failure separate. New readers get both;
     * legacy readers continue decoding the unchanged 20-byte prefix. */
    (void)MissionRoute_Runtime_GetFaultSnapshot(&first_fault);
    (void)Localization_Get_Diagnostics(&localization);
    payload[20] = MISSION_ROUTE_STATUS_DIAGNOSTIC_VERSION;
    payload[21] = first_fault.valid;
    payload[22] = (uint8_t)first_fault.reason;
    payload[23] = first_fault.waypoint_index;
    payload[24] = first_fault.navigation_state;
    payload[25] = first_fault.navigation_fault;
    payload[26] = first_fault.action_status;
    RouteProtocol_WriteLocalizationDiagnostics(&payload[27], &first_fault.localization);
    RouteProtocol_WriteLe32(&payload[47], first_fault.tick);
    RouteProtocol_WriteLocalizationDiagnostics(&payload[51], &localization);
    payload[71] = MISSION_ROUTE_STATUS_AREA_VERSION;
    MissionAreaAction_GetDiagnostics(&area);
    RouteProtocol_WriteAreaDiagnostics(&payload[73], &area);
    if (MissionAreaAction_GetFirstFault(&area_first))
    {
        payload[72] = 1U;
        RouteProtocol_WriteAreaDiagnostics(&payload[105], &area_first);
    }
    (void)route_send_frame(MISSION_ROUTE_PROTOCOL_MSG_STATUS, payload, sizeof(payload));
}

static bool RouteProtocol_DecodeWaypoint(const uint8_t *data,
                                         MissionRoute_Waypoint_t *waypoint)
{
    int16_t yaw_cdeg;

    if ((data == NULL) || (waypoint == NULL))
    {
        return false;
    }
    waypoint->x_mm = (float)(int32_t)RouteProtocol_ReadLe32(&data[0]);
    waypoint->y_mm = (float)(int32_t)RouteProtocol_ReadLe32(&data[4]);
    yaw_cdeg = (int16_t)RouteProtocol_ReadLe16(&data[8]);
    waypoint->yaw_deg = (float)yaw_cdeg / 100.0f;
    waypoint->timeout_ms = RouteProtocol_ReadLe32(&data[10]);
    waypoint->acceptance_mm = RouteProtocol_ReadLe16(&data[14]);
    waypoint->flags = data[16];
    /* v1/v4的0x40原为保留位，继续忽略；只能由v5显式授权移动旋转。 */
    if (route_upload_version != MISSION_ROUTE_PROTOCOL_ENTRY_VERSION)
        waypoint->flags &= (uint8_t)~MISSION_ROUTE_FLAG_ENTRY_ROTATE;
    if ((waypoint->flags & MISSION_ROUTE_FLAG_PIVOT_BR_CW) != 0U &&
        route_upload_version != MISSION_ROUTE_PROTOCOL_PIVOT_VERSION &&
        route_upload_version != MISSION_ROUTE_PROTOCOL_ENTRY_VERSION) return false;
    waypoint->action = data[17];
    waypoint->action_arg = data[18];
    waypoint->stage_id = data[19];
    waypoint->corner_radius_mm = 0.0f;
    waypoint->corner_sweep_deg = 0.0f;
    waypoint->entry_length_mm = 0.0f;
    if (route_upload_version >= MISSION_ROUTE_PROTOCOL_PIVOT_VERSION)
    {
        waypoint->corner_radius_mm=(float)RouteProtocol_ReadLe16(&data[20]);
        waypoint->corner_sweep_deg=(float)(int16_t)RouteProtocol_ReadLe16(&data[22])/100.0f;
    }
    if (route_upload_version == MISSION_ROUTE_PROTOCOL_ENTRY_VERSION)
    {
        waypoint->entry_length_mm=(float)RouteProtocol_ReadLe16(&data[24]);
        if (RouteProtocol_ReadLe16(&data[26])!=0U ||
            (((waypoint->flags & MISSION_ROUTE_FLAG_ENTRY_ROTATE)!=0U)!=(waypoint->entry_length_mm>0.0f))) return false;
    }
    return true;
}

static void RouteProtocol_HandleBegin(const uint8_t *payload, uint16_t length)
{
    if ((length != 9U) || ((payload[0] != MISSION_ROUTE_PROTOCOL_VERSION) &&
                         (payload[0] != MISSION_ROUTE_PROTOCOL_PIVOT_VERSION) &&
                         (payload[0] != MISSION_ROUTE_PROTOCOL_ENTRY_VERSION)) ||
        (RouteProtocol_ReadLe16(&payload[3]) == 0U) ||
        (RouteProtocol_ReadLe16(&payload[3]) > ROUTE_STAGE_CAPACITY) ||
        (RouteProtocol_ReadLe16(&payload[5]) == 0U))
    {
        route_transaction_active = false;
        route_committed = false;
        RouteProtocol_SendResult(MISSION_ROUTE_PROTOCOL_MSG_BEGIN, 1U);
        return;
    }

    route_upload_version = payload[0];
    route_id = RouteProtocol_ReadLe16(&payload[1]);
    route_expected_count = RouteProtocol_ReadLe16(&payload[3]);
    route_expected_chunks = RouteProtocol_ReadLe16(&payload[5]);
    route_expected_crc = RouteProtocol_ReadLe16(&payload[7]);
    route_received_count = 0U;
    route_received_chunks = 0U;
    route_running_crc = 0xFFFFU;
    route_transaction_active = true;
    route_committed = false;
    RouteProtocol_SendResult(MISSION_ROUTE_PROTOCOL_MSG_BEGIN, 0U);
}

static void RouteProtocol_HandleChunk(const uint8_t *payload, uint16_t length)
{
    uint16_t incoming_route_id;
    uint8_t start_index;
    uint8_t count;
    uint16_t index;
    uint16_t offset;
    uint16_t wire_size=route_upload_version==MISSION_ROUTE_PROTOCOL_ENTRY_VERSION ? MISSION_ROUTE_PROTOCOL_ENTRY_WIRE_SIZE :
        route_upload_version==MISSION_ROUTE_PROTOCOL_PIVOT_VERSION ?
        MISSION_ROUTE_PROTOCOL_CORNER_WIRE_SIZE : MISSION_ROUTE_PROTOCOL_WAYPOINT_WIRE_SIZE;

    if (!route_transaction_active || (length < 4U))
    {
        RouteProtocol_SendResult(MISSION_ROUTE_PROTOCOL_MSG_CHUNK, 1U);
        return;
    }
    incoming_route_id = RouteProtocol_ReadLe16(&payload[0]);
    start_index = payload[2];
    count = payload[3];
    if ((incoming_route_id != route_id) || (count == 0U) ||
        ((uint16_t)start_index != route_received_count) ||
        ((uint16_t)start_index + count > route_expected_count) ||
        (length != (uint16_t)(4U + count * wire_size)))
    {
        RouteProtocol_SendResult(MISSION_ROUTE_PROTOCOL_MSG_CHUNK, 2U);
        return;
    }

    offset = 4U;
    for (index = 0U; index < count; index++)
    {
        if (!RouteProtocol_DecodeWaypoint(&payload[offset],
                                          &route_staging[route_received_count]))
        {
            RouteProtocol_SendResult(MISSION_ROUTE_PROTOCOL_MSG_CHUNK, 3U);
            return;
        }
        route_running_crc = RouteProtocol_Crc16_Update(
            route_running_crc,
            payload[offset]);
        {
            uint8_t byte_index;
            for (byte_index = 1U;
                 byte_index < wire_size;
                 byte_index++)
            {
                route_running_crc = RouteProtocol_Crc16_Update(
                    route_running_crc, payload[offset + byte_index]);
            }
        }
        route_received_count++;
        offset += wire_size;
    }
    route_received_chunks++;
    RouteProtocol_SendResult(MISSION_ROUTE_PROTOCOL_MSG_CHUNK, 0U);
}

static void RouteProtocol_HandleCommit(const uint8_t *payload, uint16_t length)
{
    if (!route_transaction_active || (length != 4U) ||
        (RouteProtocol_ReadLe16(&payload[0]) != route_id))
    {
        route_committed = false;
        RouteProtocol_SendResult(MISSION_ROUTE_PROTOCOL_MSG_COMMIT, 1U);
        return;
    }
    if (RouteProtocol_ReadLe16(&payload[2]) != route_expected_crc)
    {
        route_committed = false;
        RouteProtocol_SendResult(MISSION_ROUTE_PROTOCOL_MSG_COMMIT, 2U);
        return;
    }
    if ((route_received_count != route_expected_count) ||
        (route_received_chunks != route_expected_chunks))
    {
        route_committed = false;
        RouteProtocol_SendResult(MISSION_ROUTE_PROTOCOL_MSG_COMMIT, 3U);
        return;
    }
    if (route_running_crc != route_expected_crc)
    {
        route_committed = false;
        RouteProtocol_SendResult(MISSION_ROUTE_PROTOCOL_MSG_COMMIT, 4U);
        return;
    }
    if (!MissionRoute_Runtime_Load(route_staging, (uint8_t)route_received_count))
    {
        route_committed = false;
        RouteProtocol_SendResult(MISSION_ROUTE_PROTOCOL_MSG_COMMIT, 5U);
        return;
    }
    route_committed = true;
    route_transaction_active = false;
    RouteProtocol_SendResult(MISSION_ROUTE_PROTOCOL_MSG_COMMIT, 0U);
}

static void RouteProtocol_HandleFrame(uint8_t message_type,
                                      const uint8_t *payload,
                                      uint16_t length)
{
    switch (message_type)
    {
    case MISSION_TRAJECTORY_PROTOCOL_MSG_BEGIN:
        RouteProtocol_HandleTrajectoryBegin(payload, length);
        break;
    case MISSION_TRAJECTORY_PROTOCOL_MSG_CHUNK:
        RouteProtocol_HandleTrajectoryChunk(payload, length);
        break;
    case MISSION_TRAJECTORY_PROTOCOL_MSG_COMMIT:
        RouteProtocol_HandleTrajectoryCommit(payload, length);
        break;
    case MISSION_TRAJECTORY_PROTOCOL_MSG_START:
    case MISSION_TRAJECTORY_PROTOCOL_MSG_CANCEL:
    case MISSION_TRAJECTORY_PROTOCOL_MSG_STATUS_REQUEST:
        RouteProtocol_HandleTrajectoryControl(message_type, payload, length);
        break;
    case MISSION_ROUTE_PROTOCOL_MSG_BEGIN:
        RouteProtocol_HandleBegin(payload, length);
        break;
    case MISSION_ROUTE_PROTOCOL_MSG_CHUNK:
        RouteProtocol_HandleChunk(payload, length);
        break;
    case MISSION_ROUTE_PROTOCOL_MSG_COMMIT:
        RouteProtocol_HandleCommit(payload, length);
        break;
    case MISSION_ROUTE_PROTOCOL_MSG_START:
        if ((length == 2U) && route_committed &&
            (RouteProtocol_ReadLe16(payload) == route_id) &&
            MissionRoute_Runtime_Start())
        {
            RouteProtocol_SendResult(MISSION_ROUTE_PROTOCOL_MSG_START, 0U);
        }
        else
        {
            RouteProtocol_SendResult(MISSION_ROUTE_PROTOCOL_MSG_START, 1U);
        }
        break;
    case MISSION_ROUTE_PROTOCOL_MSG_CANCEL:
        if ((length == 2U) && (RouteProtocol_ReadLe16(payload) == route_id))
        {
            MissionRoute_Runtime_Cancel();
            RouteProtocol_SendResult(MISSION_ROUTE_PROTOCOL_MSG_CANCEL, 0U);
        }
        else
        {
            RouteProtocol_SendResult(MISSION_ROUTE_PROTOCOL_MSG_CANCEL, 1U);
        }
        break;
    case MISSION_ROUTE_PROTOCOL_MSG_STATUS_REQUEST:
        RouteProtocol_SendStatus();
        break;
    default:
        break;
    }
}

void MissionRouteProtocol_ResetRx(void)
{
    route_rx_state = ROUTE_RX_SYNC_0;
    route_rx_type = 0U;
    route_rx_length = 0U;
    route_rx_index = 0U;
    route_rx_crc = 0U;
}

void MissionRouteProtocol_Init(MissionRouteProtocol_SendFrameFn send_frame)
{
    MissionRouteProtocol_ResetRx();
    route_send_frame = send_frame;
    route_id = 0U;
    route_expected_count = 0U;
    route_expected_chunks = 0U;
    route_received_count = 0U;
    route_received_chunks = 0U;
    route_expected_crc = 0U;
    route_running_crc = 0U;
    route_transaction_active = false;
    route_committed = false;
    memset(route_staging, 0, sizeof(route_staging));
    MissionTrajectory_Init();
}

bool MissionRouteProtocol_RxIsPartial(void)
{
    return route_rx_state != ROUTE_RX_SYNC_0;
}

bool MissionRouteProtocol_ProcessByte(uint8_t byte, uint32_t receive_tick)
{
    uint8_t body_header[3U];
    uint16_t body_length;

    if ((route_rx_state == ROUTE_RX_SYNC_0) && (byte != ROUTE_SYNC_0))
    {
        return false;
    }

    switch (route_rx_state)
    {
    case ROUTE_RX_SYNC_0:
        route_rx_state = ROUTE_RX_SYNC_1;
        break;
    case ROUTE_RX_SYNC_1:
        route_rx_state = (byte == ROUTE_SYNC_1) ? ROUTE_RX_TYPE : ROUTE_RX_SYNC_0;
        break;
    case ROUTE_RX_TYPE:
        route_rx_type = byte;
        route_rx_state = ROUTE_RX_LENGTH_LO;
        break;
    case ROUTE_RX_LENGTH_LO:
        route_rx_length = byte;
        route_rx_state = ROUTE_RX_LENGTH_HI;
        break;
    case ROUTE_RX_LENGTH_HI:
        route_rx_length |= (uint16_t)byte << 8U;
        if (route_rx_length > MISSION_ROUTE_PROTOCOL_MAX_PAYLOAD)
        {
            route_rx_state = ROUTE_RX_SYNC_0;
            break;
        }
        route_rx_index = 0U;
        route_rx_state = route_rx_length == 0U ? ROUTE_RX_CRC_LO : ROUTE_RX_PAYLOAD;
        break;
    case ROUTE_RX_PAYLOAD:
        route_rx_payload[route_rx_index++] = byte;
        if (route_rx_index >= route_rx_length)
        {
            route_rx_state = ROUTE_RX_CRC_LO;
        }
        break;
    case ROUTE_RX_CRC_LO:
        route_rx_crc = byte;
        route_rx_state = ROUTE_RX_CRC_HI;
        break;
    case ROUTE_RX_CRC_HI:
        route_rx_crc |= (uint16_t)byte << 8U;
        body_header[0] = route_rx_type;
        body_header[1] = (uint8_t)route_rx_length;
        body_header[2] = (uint8_t)(route_rx_length >> 8U);
        body_length = (uint16_t)(3U + route_rx_length);
        {
            uint16_t crc = RouteProtocol_Crc16(body_header, 3U);
            uint16_t index;
            for (index = 0U; index < route_rx_length; index++)
            {
                crc = RouteProtocol_Crc16_Update(crc, route_rx_payload[index]);
            }
            if (crc == route_rx_crc)
            {
                RxFrame_t frame = {0};
                frame.tick = receive_tick;
                frame.type = route_rx_type;
                frame.length = route_rx_length;
                memcpy(frame.payload, route_rx_payload, route_rx_length);
                HealthMonitor_LinkFrame(RX_PORT_COMMAND, receive_tick);
                (void)RxService_PostFrame(RX_PORT_COMMAND, &frame);
            }
        }
        (void)body_length;
        route_rx_state = ROUTE_RX_SYNC_0;
        break;
    default:
        route_rx_state = ROUTE_RX_SYNC_0;
        break;
    }
    return true;
}

/* 只允许控制任务应用已校验帧，上传事务、START/CANCEL 均保留原控制权。 */
void MissionRouteProtocol_ApplyFrame(uint8_t type, const uint8_t *payload, uint16_t length)
{
    RouteProtocol_HandleFrame(type, payload, length);
}
