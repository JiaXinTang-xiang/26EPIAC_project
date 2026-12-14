#include "health_monitor.h"
#include "health_platform.h"
#include "health_config.h"
#include "stm32h7xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

static HealthSnapshot_t health;
static TaskHandle_t health_task_handle;
static volatile uint32_t fatal_latched;
static uint32_t initialized_tick, last_probe_tick, recovery_requests;
static uint32_t expected_since[RX_PORT_COUNT], last_request[RX_PORT_COUNT], previous_expected;

static uint32_t HealthMonitor_Lock(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static HealthRetainedRecord_t HealthMonitor_Record(uint32_t reason, uint32_t subject, uint32_t detail)
{
    HealthRetainedRecord_t record = {0};
    record.reason = reason;
    record.subject = subject;
    record.detail = detail;
    record.tick = HAL_GetTick();
    record.control_stage = health.tasks[HEALTH_TASK_CONTROL].stage;
    record.route_state = health.context.route_state;
    record.waypoint = health.context.waypoint;
    record.route_stage = health.context.route_stage;
    record.phase = health.context.phase;
    record.session = health.context.session;
    record.target_index = health.context.target_index;
    for (unsigned i = 0U; i < HEALTH_TASK_COUNT; ++i)
    {
        record.task_sequences[i] = health.tasks[i].sequence;
    }
    return record;
}

static void HealthMonitor_SetEvent(uint32_t reason, uint32_t subject, uint32_t detail, uint32_t now)
{
    health.latest_event = (HealthEvent_t){
        .tick = now, .reason = reason, .subject = subject, .detail = detail,
        .sequence = health.latest_event.sequence + 1U
    };
}

static void HealthMonitor_LatchFault(uint32_t reason, uint32_t subject, uint32_t detail, uint32_t now)
{
    if (health.fatal)
    {
        return;
    }
    HealthMonitor_SetEvent(reason, subject, detail, now);
    health.fatal_fault = health.latest_event;
    if (health.first_fault.reason == HEALTH_REASON_NONE)
    {
        health.first_fault = health.latest_event;
    }
    health.fatal = fatal_latched = 1U;
    HealthRetainedRecord_t record = HealthMonitor_Record(reason, subject, detail);
    HealthPlatform_SaveRecord(&record);
}

void HealthMonitor_Init(void)
{
    memset(&health, 0, sizeof(health));
    fatal_latched = 0U;
    initialized_tick = HAL_GetTick();
    last_probe_tick = initialized_tick;
    memset(expected_since, 0, sizeof(expected_since));
    memset(last_request, 0, sizeof(last_request));
    previous_expected = recovery_requests = 0U;
}

void HealthMonitor_RegisterTask(HealthTaskId_t task)
{
    if ((unsigned)task >= HEALTH_TASK_COUNT)
    {
        return;
    }
    uint32_t primask = HealthMonitor_Lock();
    health.tasks[task].registered = 1U;
    health.tasks[task].last_completed_tick = HAL_GetTick();
    __set_PRIMASK(primask);
}

void HealthMonitor_SetStage(HealthTaskId_t task, HealthStage_t stage)
{
    if ((unsigned)task < HEALTH_TASK_COUNT)
    {
        health.tasks[task].stage = (uint32_t)stage;
    }
    __DMB();
}

void HealthMonitor_ReportProgress(HealthTaskId_t task)
{
    if ((unsigned)task >= HEALTH_TASK_COUNT)
    {
        return;
    }
    uint32_t now = HAL_GetTick();
    uint32_t primask = HealthMonitor_Lock();
    HealthTaskState_t *state = &health.tasks[task];
    uint32_t elapsed = now - state->last_completed_tick;
    if (state->sequence != 0U && elapsed > state->maximum_interval_ms)
    {
        state->maximum_interval_ms = elapsed;
    }
    state->last_completed_tick = now;
    state->sequence++;
    __set_PRIMASK(primask);
}

void HealthMonitor_ReportCycle(uint32_t elapsed_ms)
{
    uint32_t primask = HealthMonitor_Lock();
    if (elapsed_ms > health.maximum_control_cycle_ms)
    {
        health.maximum_control_cycle_ms = elapsed_ms;
    }
    if (elapsed_ms > HEALTH_SLOW_CYCLE_MS)
    {
        health.slow_control_cycles++;
    }
    __set_PRIMASK(primask);
}

void HealthMonitor_LinkFrame(RxPort_t port, uint32_t receive_tick)
{
    if ((unsigned)port >= RX_PORT_COUNT)
    {
        return;
    }
    uint32_t primask = HealthMonitor_Lock();
    health.links[port].frames++;
    health.links[port].last_frame_tick = receive_tick;
    __set_PRIMASK(primask);
}

void HealthMonitor_LinkError(RxPort_t port, uint32_t error)
{
    if ((unsigned)port >= RX_PORT_COUNT)
    {
        return;
    }
    uint32_t primask = HealthMonitor_Lock();
    health.links[port].errors++;
    health.links[port].last_error = error;
    __set_PRIMASK(primask);
}

void HealthMonitor_LinkRecovery(RxPort_t port, bool success, uint32_t error)
{
    if ((unsigned)port >= RX_PORT_COUNT)
    {
        return;
    }
    uint32_t primask = HealthMonitor_Lock();
    HealthLinkState_t *link = &health.links[port];
    link->last_recovery_tick = HAL_GetTick();
    link->last_error = error;
    if (success)
    {
        link->recoveries++;
    }
    else
    {
        link->recovery_failures++;
    }
    if (!health.fatal)
    {
        HealthMonitor_SetEvent(success ? HEALTH_REASON_RX_RECOVERED : HEALTH_REASON_RX_RECOVERY_FAILED,
                               port, error, link->last_recovery_tick);
    }
    __set_PRIMASK(primask);
}

void HealthMonitor_Event(HealthReason_t reason, uint32_t subject, uint32_t detail)
{
    uint32_t primask = HealthMonitor_Lock();
    /* 软件故障锁存后不允许后续恢复信息盖掉根因。 */
    if (!health.fatal)
    {
        HealthMonitor_SetEvent(reason, subject, detail, HAL_GetTick());
        if ((reason == HEALTH_REASON_AREA_FAULT || reason == HEALTH_REASON_ROUTE_FAULT) &&
            health.first_fault.reason == HEALTH_REASON_NONE)
        {
            health.first_fault = health.latest_event;
            HealthRetainedRecord_t record = HealthMonitor_Record(reason, subject, detail);
            HealthPlatform_SaveRecord(&record);
        }
        if (reason == HEALTH_REASON_RX_DROPPED)
        {
            health.dropped_events++;
        }
    }
    __set_PRIMASK(primask);
}

void HealthMonitor_PublishContext(const HealthContext_t *context)
{
    if (context == NULL)
    {
        return;
    }
    uint32_t primask = HealthMonitor_Lock();
    health.context = *context;
    __set_PRIMASK(primask);
}

void HealthMonitor_GetSnapshot(HealthSnapshot_t *snapshot)
{
    if (snapshot == NULL)
    {
        return;
    }
    uint32_t primask = HealthMonitor_Lock();
    *snapshot = health;
    __set_PRIMASK(primask);
}

bool HealthMonitor_IsFatal(void)
{
    return fatal_latched != 0U;
}

uint32_t HealthMonitor_TakeRecoveryRequests(void)
{
    uint32_t primask = HealthMonitor_Lock();
    uint32_t requests = recovery_requests;
    recovery_requests = 0U;
    __set_PRIMASK(primask);
    return requests;
}

void HealthMonitor_Evaluate(uint32_t now)
{
    static const uint32_t warn_ms[HEALTH_TASK_COUNT] = {
        HEALTH_CONTROL_WARN_MS, HEALTH_RX_WARN_MS, HEALTH_IMU_WARN_MS
    };
    static const uint32_t fault_ms[HEALTH_TASK_COUNT] = {
        HEALTH_CONTROL_FAULT_MS, HEALTH_RX_FAULT_MS, HEALTH_IMU_FAULT_MS
    };
    uint32_t primask = HealthMonitor_Lock();
    if (health.fatal)
    {
        __set_PRIMASK(primask);
        return;
    }
    bool started = true;
    for (unsigned i = 0U; i < HEALTH_TASK_COUNT; ++i)
    {
        if (!health.tasks[i].registered || health.tasks[i].sequence == 0U)
        {
            started = false;
        }
    }
    if (started)
    {
        health.armed = 1U;
    }
    if (!health.armed)
    {
        if ((uint32_t)(now - initialized_tick) > HEALTH_STARTUP_GRACE_MS)
        {
            HealthMonitor_LatchFault(HEALTH_REASON_TASK_STALLED, HEALTH_TASK_COUNT, 0U, now);
        }
        __set_PRIMASK(primask);
        return;
    }
    health.warning_tasks = 0U;
    for (unsigned i = 0U; i < HEALTH_TASK_COUNT; ++i)
    {
        uint32_t age = now - health.tasks[i].last_completed_tick;
        if (age > warn_ms[i])
        {
            health.warning_tasks |= 1UL << i;
        }
        if (age > fault_ms[i])
        {
            HealthMonitor_LatchFault(HEALTH_REASON_TASK_STALLED, i, health.tasks[i].stage, now);
            break;
        }
    }
    uint32_t expected = health.context.expected_links;
    health.stale_links = 0U;
    for (unsigned port = 0U; port < RX_PORT_COUNT; ++port)
    {
        uint32_t bit = 1UL << port;
        if (!(expected & bit))
        {
            continue;
        }
        if (!(previous_expected & bit))
        {
            expected_since[port] = now;
            last_request[port] = now;
        }
        uint32_t last = expected_since[port];
        if (health.links[port].frames != 0U &&
            (int32_t)(health.links[port].last_frame_tick - last) > 0)
        {
            last = health.links[port].last_frame_tick;
        }
        if ((uint32_t)(now - last) > HEALTH_LINK_STALE_MS)
        {
            health.stale_links |= bit;
            if (!health.fatal && (uint32_t)(now - last_request[port]) >= HEALTH_LINK_RETRY_MS)
            {
                recovery_requests |= bit;
                last_request[port] = now;
                HealthMonitor_SetEvent(HEALTH_REASON_LINK_STALE, port, now - last, now);
            }
        }
    }
    previous_expected = expected;
    __set_PRIMASK(primask);
}

void HealthMonitor_Assert(uint32_t line)
{
    HealthMonitor_Panic(HEALTH_REASON_ASSERT, line);
}

void HealthMonitor_Panic(uint32_t reason, uint32_t detail)
{
    uint32_t primask = HealthMonitor_Lock();
    if (health.fatal)
    {
        __set_PRIMASK(primask);
        return;
    }
    HealthMonitor_SetEvent(reason, HEALTH_TASK_COUNT, detail, HAL_GetTick());
    health.fatal_fault = health.latest_event;
    if (health.first_fault.reason == HEALTH_REASON_NONE)
    {
        health.first_fault = health.latest_event;
    }
    health.fatal = fatal_latched = 1U;
    HealthRetainedRecord_t record = HealthMonitor_Record(reason, HEALTH_TASK_COUNT, detail);
    record.cfsr = SCB->CFSR;
    record.hfsr = SCB->HFSR;
    record.bfar = SCB->BFAR;
    record.mmfar = SCB->MMFAR;
    HealthPlatform_SaveRecord(&record);
    __set_PRIMASK(primask);
}

const char *HealthMonitor_TaskName(unsigned task)
{
    static const char *const names[HEALTH_TASK_COUNT] = {"ControlTask", "RxTask", "ImuTask"};
    return task < HEALTH_TASK_COUNT ? names[task] : "startup/system";
}

static void HealthMonitor_Task(void *argument)
{
    (void)argument;
    TickType_t last_wake = xTaskGetTickCount();
    if (!HealthPlatform_StartWatchdog())
    {
        HealthMonitor_Panic(HEALTH_REASON_PLATFORM_FAILED, 1U);
    }
    else
    {
        health.watchdog_enabled = HEALTH_IWDG_ENABLED;
    }
    for (;;)
    {
        uint32_t now = HAL_GetTick();
        HealthMonitor_Evaluate(now);
        if (!HealthMonitor_IsFatal())
        {
            if ((uint32_t)(now - last_probe_tick) >= HEALTH_RX_PROBE_PERIOD_MS)
            {
                last_probe_tick = now;
                RxService_Probe();
            }
            HealthPlatform_RefreshWatchdog();
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(HEALTH_TASK_PERIOD_MS));
    }
}

bool HealthMonitor_Start(void)
{
    return xTaskCreate(HealthMonitor_Task, "HealthTask", HEALTH_TASK_STACK, NULL,
                       HEALTH_TASK_PRIORITY, &health_task_handle) == pdPASS;
}
