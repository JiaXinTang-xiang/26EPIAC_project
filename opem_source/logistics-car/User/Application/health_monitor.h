#ifndef CAR_HEALTH_MONITOR_H
#define CAR_HEALTH_MONITOR_H

#include <stdbool.h>
#include <stdint.h>
#include "rx_service.h"

typedef enum
{
    HEALTH_TASK_CONTROL = 0,
    HEALTH_TASK_RX,
    HEALTH_TASK_IMU,
    HEALTH_TASK_COUNT
} HealthTaskId_t;

typedef enum
{
    HEALTH_STAGE_IDLE = 0,
    HEALTH_STAGE_EMM,
    HEALTH_STAGE_COMMAND,
    HEALTH_STAGE_MOTOR,
    HEALTH_STAGE_POLL,
    HEALTH_STAGE_LOCALIZATION,
    HEALTH_STAGE_MISSION,
    HEALTH_STAGE_KEY,
    HEALTH_STAGE_NAVIGATION,
    HEALTH_STAGE_DIAGNOSTICS,
    HEALTH_STAGE_RX,
    HEALTH_STAGE_IMU,
    HEALTH_STAGE_STOP
} HealthStage_t;

typedef enum
{
    HEALTH_REASON_NONE = 0,
    HEALTH_REASON_TASK_STALLED,
    HEALTH_REASON_LINK_STALE,
    HEALTH_REASON_RX_RECOVERED,
    HEALTH_REASON_RX_RECOVERY_FAILED,
    HEALTH_REASON_RX_DROPPED,
    HEALTH_REASON_AREA_FAULT,
    HEALTH_REASON_ROUTE_FAULT,
    HEALTH_REASON_STACK_OVERFLOW,
    HEALTH_REASON_ASSERT,
    HEALTH_REASON_HARDFAULT,
    HEALTH_REASON_MEMFAULT,
    HEALTH_REASON_BUSFAULT,
    HEALTH_REASON_USAGEFAULT,
    HEALTH_REASON_ALLOC_FAILED,
    HEALTH_REASON_PLATFORM_FAILED
} HealthReason_t;

typedef struct
{
    uint32_t sequence, last_completed_tick, maximum_interval_ms;
    uint32_t stage, registered;
} HealthTaskState_t;

typedef struct
{
    uint32_t frames, last_frame_tick, errors, recoveries, recovery_failures;
    uint32_t last_error, last_recovery_tick;
} HealthLinkState_t;

/* 仅控制任务发布；监控任务读取快照，不能直接读写正在变化的业务状态。 */
typedef struct
{
    uint32_t tick, route_state, waypoint, route_stage;
    uint32_t action, area_status, phase, wait_reason, session, target_index;
    uint32_t phase_elapsed_ms, mechanical_busy, expected_links;
    uint32_t oldest_wheel_age_ms, wheel_valid_mask;
} HealthContext_t;

typedef struct
{
    uint32_t tick, reason, subject, detail, sequence;
} HealthEvent_t;

typedef struct
{
    HealthTaskState_t tasks[HEALTH_TASK_COUNT];
    HealthLinkState_t links[RX_PORT_COUNT];
    HealthContext_t context;
    HealthEvent_t latest_event, first_fault, fatal_fault;
    uint32_t armed, fatal, warning_tasks, stale_links, watchdog_enabled;
    uint32_t slow_control_cycles, maximum_control_cycle_ms, dropped_events;
} HealthSnapshot_t;

void HealthMonitor_Init(void);
bool HealthMonitor_Start(void);
void HealthMonitor_RegisterTask(HealthTaskId_t task);
void HealthMonitor_SetStage(HealthTaskId_t task, HealthStage_t stage);
void HealthMonitor_ReportProgress(HealthTaskId_t task);
void HealthMonitor_ReportCycle(uint32_t elapsed_ms);
void HealthMonitor_LinkFrame(RxPort_t port, uint32_t receive_tick);
void HealthMonitor_LinkError(RxPort_t port, uint32_t error);
void HealthMonitor_LinkRecovery(RxPort_t port, bool success, uint32_t error);
void HealthMonitor_Event(HealthReason_t reason, uint32_t subject, uint32_t detail);
void HealthMonitor_PublishContext(const HealthContext_t *context);
void HealthMonitor_GetSnapshot(HealthSnapshot_t *snapshot);
uint32_t HealthMonitor_TakeRecoveryRequests(void);
bool HealthMonitor_IsFatal(void);
/* 只在监控任务周期调用；独立入口便于主机验证策略。 */
void HealthMonitor_Evaluate(uint32_t now);
/* 异常/断言/栈钩子可调用，不使用 RTOS、分配内存或打印。 */
void HealthMonitor_Panic(uint32_t reason, uint32_t detail);
const char *HealthMonitor_TaskName(unsigned task);

#endif
