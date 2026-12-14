#include "health_control.h"
#include "tx_service.h"
#include "health_monitor.h"
#include "health_platform.h"
#include "health_config.h"
#include "mission_route_runtime.h"
#include "mission_area_action_runner.h"
#include "mission_trajectory.h"
#include "field_navigation.h"
#include "Command_control.h"
#include "Command_Pro.h"
#include "Camera_revice.h"
#include "Emm_Transport.h"
#include "Chassis_control.h"
#include "Steer_control.h"
#include <stdio.h>

static bool boot_reported, fatal_handled;
static uint32_t last_context_tick, last_log_tick, logged_sequence, previous_warnings;
static HealthSnapshot_t control_snapshot;  /* 避免把完整快照放进控制任务栈。 */

static void HealthControl_ReportBoot(bool reply)
{
    HealthRetainedRecord_t record;
    uint32_t reset_flags;
    bool retained = HealthPlatform_GetBootRecord(&reset_flags, &record);
    if (reply)
    {
        (void)TxService_ReplyPrintf("[HEALTH BOOT] reset=0x%08lX retained=%u reason=%lu subject=%lu detail=%lu "
           "stage=%lu route=%lu waypoint=%lu route_stage=%lu phase=%lu session=%lu index=%lu "
           "cfsr=0x%08lX hfsr=0x%08lX\r\n",
           (unsigned long)reset_flags, retained ? 1U : 0U,
           (unsigned long)record.reason, (unsigned long)record.subject, (unsigned long)record.detail,
           (unsigned long)record.control_stage, (unsigned long)record.route_state,
           (unsigned long)record.waypoint, (unsigned long)record.route_stage,
           (unsigned long)record.phase, (unsigned long)record.session, (unsigned long)record.target_index,
           (unsigned long)record.cfsr, (unsigned long)record.hfsr);
    }
    else
    {
        printf("[HEALTH BOOT] reset=0x%08lX retained=%u reason=%lu subject=%lu detail=%lu "
           "stage=%lu route=%lu waypoint=%lu route_stage=%lu phase=%lu session=%lu index=%lu "
           "cfsr=0x%08lX hfsr=0x%08lX\r\n",
           (unsigned long)reset_flags, retained ? 1U : 0U,
           (unsigned long)record.reason, (unsigned long)record.subject, (unsigned long)record.detail,
           (unsigned long)record.control_stage, (unsigned long)record.route_state,
           (unsigned long)record.waypoint, (unsigned long)record.route_stage,
           (unsigned long)record.phase, (unsigned long)record.session, (unsigned long)record.target_index,
           (unsigned long)record.cfsr, (unsigned long)record.hfsr);
    }
}

bool HealthControl_BeginCycle(void)
{
    if (HealthMonitor_IsFatal())
    {
        if (!fatal_handled)
        {
            fatal_handled = true;
            HealthMonitor_SetStage(HEALTH_TASK_CONTROL, HEALTH_STAGE_STOP);
            /* 在原控制任务执行一次尽力停机，绝不从监控任务跨任务修改状态。
             * 发送失败仍保留，若发送本身卡住，IWDG 继续倒计时。 */
            bool chassis_stopped = Chassis_Vel_Move(0.0f, 0.0f, 0.0f);
            MissionRoute_Runtime_Cancel();
            MissionTrajectory_Status_t trajectory;
            if (MissionTrajectory_GetStatus(&trajectory))
            {
                (void)MissionTrajectory_Cancel(trajectory.session_id);
            }
            FieldNavigation_Cancel();
            bool arm_stopped = Command_Pro_Cancel();
            Light_Close();
            HealthMonitor_GetSnapshot(&control_snapshot);
            printf("[HEALTH FATAL] reason=%lu task=%s stage=%lu arm_stop=%u chassis_stop=%u watchdog_wait\r\n",
                   (unsigned long)control_snapshot.fatal_fault.reason,
                   HealthMonitor_TaskName(control_snapshot.fatal_fault.subject),
                   (unsigned long)control_snapshot.fatal_fault.detail,
                   arm_stopped ? 1U : 0U, chassis_stopped ? 1U : 0U);
        }
        return false;
    }
    uint32_t requests = HealthMonitor_TakeRecoveryRequests();
    if (requests & (1UL << RX_PORT_COMMAND))
    {
        Command_Control_RequestRxRecovery();
    }
    if (requests & (1UL << RX_PORT_CAMERA))
    {
        Camera_Revice_RequestRxRecovery();
    }
    if (requests & (1UL << RX_PORT_MOTOR8))
    {
        Emm_Transport_RequestRxRecovery(true);
    }
    if (requests & (1UL << RX_PORT_MOTOR9))
    {
        Emm_Transport_RequestRxRecovery(false);
    }
    return true;
}

void HealthControl_EndCycle(void)
{
    uint32_t now = HAL_GetTick();
    if (!boot_reported)
    {
        boot_reported = true;
        HealthControl_ReportBoot(false);
    }
    if ((uint32_t)(now - last_context_tick) < HEALTH_CONTEXT_PERIOD_MS)
    {
        return;
    }
    last_context_tick = now;
    MissionAreaActionDiagnostics_t area;
    MissionAreaAction_GetDiagnostics(&area);
    MissionRoute_t *route = MissionRoute_Runtime_Get();
    HealthContext_t context = {
        .tick = now, .route_state = route->state, .waypoint = route->waypoint_index,
        .action = area.action, .area_status = area.status, .phase = area.phase,
        .wait_reason = area.wait_reason, .session = area.session, .target_index = area.target_index,
        .phase_elapsed_ms = area.phase_elapsed_ms, .mechanical_busy = area.mechanical_busy,
        .expected_links = 1UL << RX_PORT_MOTOR8
    };
    if (route->waypoint_index < route->waypoint_count)
    {
        context.route_stage = route->waypoints[route->waypoint_index].stage_id;
    }
    if ((area.status == MISSION_AREA_ACTION_STATUS_ACTIVE ||
         area.status == MISSION_AREA_ACTION_STATUS_HANDOFF_READY) &&
        (area.wait_reason == MISSION_AREA_ACTION_WAIT_CAMERA_ACK ||
         area.wait_reason == MISSION_AREA_ACTION_WAIT_QR_RESULT ||
         area.wait_reason == MISSION_AREA_ACTION_WAIT_POSITION ||
         area.wait_reason == MISSION_AREA_ACTION_WAIT_GRAB_READY ||
         area.wait_reason == MISSION_AREA_ACTION_WAIT_RING_ALIGN ||
         area.wait_reason == MISSION_AREA_ACTION_WAIT_CAMERA_SEND))
    {
        context.expected_links |= 1UL << RX_PORT_CAMERA;
    }
    for (uint8_t id = 1U; id <= 4U; ++id)
    {
        Emm_Motor_Feedback_t feedback;
        if (Emm_Transport_Get_Feedback(id, &feedback))
        {
            uint32_t age = now - feedback.update_tick;
            context.wheel_valid_mask |= 1UL << (id - 1U);
            if (age > context.oldest_wheel_age_ms)
            {
                context.oldest_wheel_age_ms = age;
            }
        }
        else
        {
            context.oldest_wheel_age_ms = UINT32_MAX;
        }
    }
    HealthMonitor_PublishContext(&context);
    HealthMonitor_GetSnapshot(&control_snapshot);
    if ((control_snapshot.latest_event.sequence != logged_sequence ||
         control_snapshot.warning_tasks != previous_warnings) &&
        (uint32_t)(now - last_log_tick) >= HEALTH_EVENT_LOG_INTERVAL_MS)
    {
        logged_sequence = control_snapshot.latest_event.sequence;
        previous_warnings = control_snapshot.warning_tasks;
        last_log_tick = now;
        printf("[HEALTH] reason=%lu subject=%lu detail=%lu warn=0x%lX stale=0x%lX "
               "stage=%lu route=%lu waypoint=%lu phase=%lu wait=%lu session=%lu index=%lu wheel_age=%lu\r\n",
               (unsigned long)control_snapshot.latest_event.reason,
               (unsigned long)control_snapshot.latest_event.subject,
               (unsigned long)control_snapshot.latest_event.detail,
               (unsigned long)control_snapshot.warning_tasks, (unsigned long)control_snapshot.stale_links,
               (unsigned long)control_snapshot.tasks[HEALTH_TASK_CONTROL].stage,
               (unsigned long)context.route_state, (unsigned long)context.waypoint,
               (unsigned long)context.phase, (unsigned long)context.wait_reason,
               (unsigned long)context.session, (unsigned long)context.target_index,
               (unsigned long)context.oldest_wheel_age_ms);
    }
}

bool HealthControl_PrintStatus(void)
{
    HealthControl_ReportBoot(true);
    HealthMonitor_GetSnapshot(&control_snapshot);
    uint32_t now = HAL_GetTick();
    (void)TxService_ReplyPrintf("[HEALTH STATUS] armed=%lu fatal=%lu iwdg=%lu warn=0x%lX stale=0x%lX "
           "slow=%lu cycle_max=%lu reason=%lu first=%lu\r\n",
           (unsigned long)control_snapshot.armed, (unsigned long)control_snapshot.fatal,
           (unsigned long)control_snapshot.watchdog_enabled, (unsigned long)control_snapshot.warning_tasks,
           (unsigned long)control_snapshot.stale_links, (unsigned long)control_snapshot.slow_control_cycles,
           (unsigned long)control_snapshot.maximum_control_cycle_ms,
           (unsigned long)control_snapshot.latest_event.reason, (unsigned long)control_snapshot.first_fault.reason);
    const HealthContext_t *context = &control_snapshot.context;
    (void)TxService_ReplyPrintf("[HEALTH CONTEXT] age=%lu route=%lu waypoint=%lu route_stage=%lu action=%lu "
           "status=%lu phase=%lu wait=%lu session=%lu index=%lu phase_ms=%lu busy=%lu "
           "wheel_mask=0x%lX wheel_age=%lu first_subject=%lu first_detail=%lu fatal_reason=%lu\r\n",
           (unsigned long)(now - context->tick), (unsigned long)context->route_state,
           (unsigned long)context->waypoint, (unsigned long)context->route_stage,
           (unsigned long)context->action, (unsigned long)context->area_status,
           (unsigned long)context->phase, (unsigned long)context->wait_reason,
           (unsigned long)context->session, (unsigned long)context->target_index,
           (unsigned long)context->phase_elapsed_ms, (unsigned long)context->mechanical_busy,
           (unsigned long)context->wheel_valid_mask, (unsigned long)context->oldest_wheel_age_ms,
           (unsigned long)control_snapshot.first_fault.subject,
           (unsigned long)control_snapshot.first_fault.detail,
           (unsigned long)control_snapshot.fatal_fault.reason);
    for (unsigned task = 0U; task < HEALTH_TASK_COUNT; ++task)
    {
        (void)TxService_ReplyPrintf("[HEALTH TASK] name=%s seq=%lu age=%lu stage=%lu interval_max=%lu\r\n",
               HealthMonitor_TaskName(task), (unsigned long)control_snapshot.tasks[task].sequence,
               (unsigned long)(now - control_snapshot.tasks[task].last_completed_tick),
               (unsigned long)control_snapshot.tasks[task].stage,
               (unsigned long)control_snapshot.tasks[task].maximum_interval_ms);
    }
    for (unsigned port = 0U; port < RX_PORT_COUNT; ++port)
    {
        (void)TxService_ReplyPrintf("[HEALTH LINK] port=%u frames=%lu age=%lu recover=%lu fail=%lu error=0x%08lX\r\n",
               port, (unsigned long)control_snapshot.links[port].frames,
               (unsigned long)(now - control_snapshot.links[port].last_frame_tick),
               (unsigned long)control_snapshot.links[port].recoveries,
               (unsigned long)control_snapshot.links[port].recovery_failures,
               (unsigned long)control_snapshot.links[port].last_error);
    }
    return true;
}
