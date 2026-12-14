#include "mission_config.h"
#include "health_monitor.h"
#include "mission_route_runtime.h"

#include "mission_area_action_runner.h"
#include "Steer_control.h"
#include "tjc_usart_hmi.h"
#include "field_navigation.h"
#include "mission_trajectory.h"

#include <stddef.h>
#include <string.h>

bool Command_Control_Set_Dm_Target_Position(float target_position);
/* 起点按键重新选择时补发达妙启动帧，随后由本模块设定 0 rad 目标。 */
void Command_Control_Send_Dm_Start_Frame(void);


typedef enum
{
    MISSION_START_SELECTION_NONE = 0U,
    MISSION_START_SELECTION_WAIT_CLOSE,
    MISSION_START_SELECTION_WAIT_OPEN,
    MISSION_START_SELECTION_READY
} MissionStartSelectionState_t;

static MissionRoute_t mission_route_runtime;
static MissionRouteFaultSnapshot_t mission_route_first_fault;
static uint8_t mission_start_point_id;
static MissionStartSelectionState_t mission_start_selection_state;
static uint32_t mission_start_selection_deadline;

static void MissionRoute_Runtime_RecordError(MissionRoute_Error_t reason,
                                             uint8_t waypoint_index)
{
    FieldNavigationDiagnostics_t navigation = {0};

    if (mission_route_first_fault.valid)
    {
        return;
    }
    mission_route_first_fault.reason = reason;
    mission_route_first_fault.waypoint_index = waypoint_index;
    mission_route_first_fault.tick = HAL_GetTick();
    (void)FieldNavigation_Get_Diagnostics(&navigation);
    mission_route_first_fault.navigation_state = (uint8_t)navigation.state;
    mission_route_first_fault.navigation_fault = (uint8_t)navigation.fault;
    mission_route_first_fault.action_status = (uint8_t)MissionAreaAction_GetStatus();
    if (((reason == MISSION_ROUTE_ERROR_NAV_START_FAILED) ||
         (reason == MISSION_ROUTE_ERROR_NAV_FAILED)) &&
        (navigation.state == FIELD_NAV_FAULT) && navigation.fault_snapshot_valid)
    {
        mission_route_first_fault.tick = navigation.fault_tick;
        mission_route_first_fault.localization = navigation.fault_localization;
    }
    else
    {
        (void)Localization_Get_Diagnostics(&mission_route_first_fault.localization);
    }
    mission_route_first_fault.valid = 1U;
    HealthMonitor_Event(HEALTH_REASON_ROUTE_FAULT, waypoint_index, reason);
}

static bool MissionRoute_Runtime_TickReached(uint32_t now, uint32_t deadline)
{
    return (int32_t)(now - deadline) >= 0;
}

static void MissionRoute_Runtime_ProcessStartSelection(void)
{
    uint32_t now = HAL_GetTick();
    bool button1 = TJC_HMI_Take_Button1_Event();
    bool button2 = TJC_HMI_Take_Button2_Event();

    if (mission_route_runtime.state == MISSION_ROUTE_STATE_ACTIVE)
    {
        return;
    }

    if (mission_start_selection_state == MISSION_START_SELECTION_WAIT_CLOSE)
    {
        if (MissionRoute_Runtime_TickReached(now,
                                              mission_start_selection_deadline))
        {
            Steer_Claw_Open();
            mission_start_selection_deadline = now +
                MISSION_START_ACTION_OPEN_WAIT_MS;
            mission_start_selection_state = MISSION_START_SELECTION_WAIT_OPEN;
        }
        return;
    }

    if (mission_start_selection_state == MISSION_START_SELECTION_WAIT_OPEN)
    {
        if (MissionRoute_Runtime_TickReached(now,
                                              mission_start_selection_deadline))
        {
            mission_start_selection_state = MISSION_START_SELECTION_READY;
        }
        return;
    }

    if (button1 || button2)
    {
        mission_start_point_id = button1 ? 1U : 2U;
        /* 串口屏按键表示一次新的起点选择；补发达妙位置-速度模式启动帧，
         * 随后把后台斜坡目标明确设为 0 rad，避免电机在上一次任务状态上
         * 继续运行。按键事件仍由本任务消费，HAL 回调不直接执行动作。 */
        Command_Control_Send_Dm_Start_Frame();
        /* 起点 1 先转左侧，起点 2 先回中性。正式扫码路线启动后，
         * 保持对应扫码侧，由区域预备并行启动完整扫码姿态。 */
        (void)Command_Control_Set_Dm_Target_Position(
            mission_start_point_id == 1U
                ? MISSION_QR_LEFT_DM_POSITION
                : 0.0f);
        Steer_Claw_Close();
        mission_start_selection_deadline = now +
            MISSION_START_ACTION_CLOSE_WAIT_MS;
        mission_start_selection_state = MISSION_START_SELECTION_WAIT_CLOSE;
    }
}

static bool MissionRoute_Runtime_StartAction(
    const MissionRoute_Waypoint_t *waypoint)
{
    if (waypoint == NULL)
    {
        return false;
    }
    return MissionAreaAction_Start(waypoint->action,
                                   waypoint->action_arg,
                                   waypoint->timeout_ms);
}

static MissionRoute_ActionStatus_t MissionRoute_Runtime_GetActionStatus(void)
{
    switch (MissionAreaAction_GetStatus())
    {
    case MISSION_AREA_ACTION_STATUS_ACTIVE:
        return MISSION_ROUTE_ACTION_ACTIVE;
    case MISSION_AREA_ACTION_STATUS_HANDOFF_READY:
        return MISSION_ROUTE_ACTION_HANDOFF_READY;
    case MISSION_AREA_ACTION_STATUS_DONE:
        return MISSION_ROUTE_ACTION_DONE;
    case MISSION_AREA_ACTION_STATUS_FAULT:
    case MISSION_AREA_ACTION_STATUS_STOP_FAILED:
        return MISSION_ROUTE_ACTION_FAULT;
    case MISSION_AREA_ACTION_STATUS_IDLE:
    default:
        return MISSION_ROUTE_ACTION_IDLE;
    }
}

static void MissionRoute_Runtime_CancelAction(void)
{
    MissionAreaAction_Cancel();
}

static void MissionRoute_Runtime_GrantActionChassisControl(void)
{
    MissionAreaAction_GrantChassisControl();
}

void MissionRoute_Runtime_Init(void)
{
    const MissionRoute_ActionCallbacks_t action_callbacks = {
        MissionRoute_Runtime_StartAction,
        MissionRoute_Runtime_GetActionStatus,
        MissionRoute_Runtime_CancelAction,
        MissionRoute_Runtime_GrantActionChassisControl,
    };

    MissionAreaAction_Init();
    MissionRoute_Init(&mission_route_runtime);
    memset(&mission_route_first_fault, 0, sizeof(mission_route_first_fault));
    MissionRoute_SetErrorCallback(&mission_route_runtime,
                                  MissionRoute_Runtime_RecordError);
    mission_start_point_id = 0U;
    mission_start_selection_state = MISSION_START_SELECTION_NONE;
    mission_start_selection_deadline = 0U;
    (void)MissionRoute_BindFieldNavigation(&mission_route_runtime);
    (void)MissionRoute_SetActionCallbacks(&mission_route_runtime,
                                          &action_callbacks);
}

void MissionRoute_Runtime_Process(void)
{
    MissionRoute_Runtime_ProcessStartSelection();
    MissionAreaAction_Process();
    MissionRoute_Process(&mission_route_runtime);
}

MissionRoute_t *MissionRoute_Runtime_Get(void)
{
    return &mission_route_runtime;
}

bool MissionRoute_Runtime_Load(const MissionRoute_Waypoint_t *waypoints,
                               uint8_t waypoint_count)
{
    if (!MissionRoute_Load(&mission_route_runtime, waypoints, waypoint_count))
    {
        return false;
    }
    memset(&mission_route_first_fault, 0, sizeof(mission_route_first_fault));
    return true;
}

bool MissionRoute_Runtime_Start(void)
{
    MissionTrajectory_Status_t trajectory_status = {0};

    if (MissionTrajectory_GetStatus(&trajectory_status) &&
        trajectory_status.state == MISSION_TRAJECTORY_STATE_ACTIVE)
    {
        return false;
    }
    if ((mission_start_point_id == 0U) ||
        (mission_start_selection_state != MISSION_START_SELECTION_READY))
    {
        return false;
    }
    if (!MissionRoute_Start(&mission_route_runtime))
    {
        return false;
    }
    if ((mission_start_point_id == 1U) &&
        !Command_Control_Set_Dm_Target_Position(MISSION_QR_LEFT_DM_POSITION))
    {
        MissionRoute_Cancel(&mission_route_runtime);
        return false;
    }
    /* 扫码阶段现在由路线层完整预备机构，不再先转行驶位又转回扫码位。 */
    bool starts_with_qr = false;
    for (unsigned index=0; index<mission_route_runtime.waypoint_count; index++)
    {
        if (mission_route_runtime.waypoints[index].action != MISSION_ROUTE_ACTION_NONE)
        {
            starts_with_qr = mission_route_runtime.waypoints[index].action == MISSION_ROUTE_ACTION_SCAN_QR;
            break;
        }
    }
    if ((mission_start_point_id == 2U) &&
        !Command_Control_Set_Dm_Target_Position(starts_with_qr
            ? MISSION_QR_RIGHT_DM_POSITION : MISSION_DEBUG_NAVIGATION_DM_POSITION))
    {
        MissionRoute_Cancel(&mission_route_runtime);
        return false;
    }
    memset(&mission_route_first_fault, 0, sizeof(mission_route_first_fault));
    return true;
}

bool MissionRoute_Runtime_ExternalStart(void)
{
    if (mission_start_selection_state != MISSION_START_SELECTION_READY)
    {
        return false;
    }
    if (!mission_route_runtime.loaded)
    {
        return false;
    }
    return MissionRoute_Runtime_Start();
}

void MissionRoute_Runtime_Cancel(void)
{
    MissionRoute_Cancel(&mission_route_runtime);
}

uint8_t MissionRoute_Runtime_GetStartPointId(void)
{
    return mission_start_point_id;
}

bool MissionRoute_Runtime_GetFaultSnapshot(MissionRouteFaultSnapshot_t *snapshot)
{
    if (snapshot == NULL)
    {
        return false;
    }
    *snapshot = mission_route_first_fault;
    return snapshot->valid != 0U;
}
