#include "runtime_config.h"
#include "rx_service.h"
#include "tx_service.h"
#include "health_monitor.h"
#include "health_control.h"
#include "Start_task.h"
#include "motor_service.h"
#include "Emm_Transport.h"
/* K230 I2C QR logic is temporarily disabled; source is retained. */
// #include "k230_i2c_slave.h"

#include <stdio.h>

TaskHandle_t start_task_handle;
static void StartTask(void *pvParameters);

TaskHandle_t imu_task_handle;
static void ImuTask(void *pvParameters);

TaskHandle_t control_task_handle;
static void ControlTask(void *pvParameters);

TaskHandle_t debug_task_handle;
static void DebugTask(void *pvParameters);

void freertos_start(void)
{
    HealthMonitor_Init();
    if (!TxService_Init() || !RxService_Init())
    {
        HealthMonitor_Panic(HEALTH_REASON_ALLOC_FAILED, 1U);
        taskDISABLE_INTERRUPTS();
        for (;;)
        {
        }
    }

    BaseType_t created = xTaskCreate(StartTask,
                      "StartTask",
                      (configSTACK_DEPTH_TYPE)START_TASK_STACK,
                      NULL,
                      (UBaseType_t)START_TASK_PRIORITY,
                      &start_task_handle);
    configASSERT(created == pdPASS);

    vTaskStartScheduler();
    /* 内核无法分配 Idle/Timer 等启动资源时可能返回，不能静默退出启动入口。 */
    HealthMonitor_Panic(HEALTH_REASON_ALLOC_FAILED, 2U);
    taskDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}

static void StartTask(void *pvParameters)
{
    (void)pvParameters;

    HealthMonitor_RegisterTask(HEALTH_TASK_CONTROL);
    HealthMonitor_RegisterTask(HEALTH_TASK_RX);
    HealthMonitor_RegisterTask(HEALTH_TASK_IMU);
    bool health_started = HealthMonitor_Start();
    configASSERT(health_started);
    BaseType_t created_DebugTask = xTaskCreate(DebugTask,
                      "DebugTask",
                      (configSTACK_DEPTH_TYPE)DEBUG_TASK_STACK,
                      NULL,
                      (UBaseType_t)DEBUG_TASK_PRIORITY,
                      &debug_task_handle);
    configASSERT(created_DebugTask == pdPASS);

    MissionRoute_Runtime_Init();
    bool rx_started = RxService_Start();
    configASSERT(rx_started);

    BaseType_t created_ImuTask = xTaskCreate(ImuTask,
                      "ImuTask",
                      (configSTACK_DEPTH_TYPE)IMU_TASK_STACK,
                      NULL,
                      (UBaseType_t)IMU_TASK_PRIORITY,
                      &imu_task_handle);
    configASSERT(created_ImuTask == pdPASS);

    BaseType_t created_ControlTask = xTaskCreate(ControlTask,
                      "ControlTask",
                      (configSTACK_DEPTH_TYPE)CONTROL_TASK_STACK,
                      NULL,
                      (UBaseType_t)CONTROL_TASK_PRIORITY,
                      &control_task_handle);
    configASSERT(created_ControlTask == pdPASS);

    vTaskDelete(NULL);
}

static void ImuTask(void *pvParameters)
{
    TickType_t last_wake_time = xTaskGetTickCount();

    (void)pvParameters;

    for (;;)
    {
        HealthMonitor_SetStage(HEALTH_TASK_IMU, HEALTH_STAGE_IMU);
        (void)IMU_Attitude_Update();
        HealthMonitor_ReportProgress(HEALTH_TASK_IMU);
        vTaskDelayUntil(&last_wake_time,pdMS_TO_TICKS(IMU_TASK_PERIOD_MS));
    }
}

static void ControlTask(void *pvParameters)
{
    TickType_t last_wake_time = xTaskGetTickCount();

    (void)pvParameters;

    for (;;)
    {
        uint32_t cycle_start = HAL_GetTick();
        if (!HealthControl_BeginCycle())
        {
            vTaskDelay(pdMS_TO_TICKS(CONTROL_TASK_PERIOD_MS));
            continue;
        }
        // K230_I2C_Slave_Process();
        /* 原 Command_Control_Process 的执行顺序在这里显式保留。 */
        HealthMonitor_SetStage(HEALTH_TASK_CONTROL, HEALTH_STAGE_EMM);
        Emm_Transport_Process();
        if (HealthMonitor_IsFatal())
        {
            continue;
        }
        HealthMonitor_SetStage(HEALTH_TASK_CONTROL, HEALTH_STAGE_COMMAND);
        Command_Control_Process();
        if (HealthMonitor_IsFatal())
        {
            continue;
        }
        HealthMonitor_SetStage(HEALTH_TASK_CONTROL, HEALTH_STAGE_MOTOR);
        MotorService_Process();
        if (HealthMonitor_IsFatal())
        {
            continue;
        }
        HealthMonitor_SetStage(HEALTH_TASK_CONTROL, HEALTH_STAGE_POLL);
        Emm_Transport_Position_Poll_Process();
        if (HealthMonitor_IsFatal())
        {
            continue;
        }
        HealthMonitor_SetStage(HEALTH_TASK_CONTROL, HEALTH_STAGE_LOCALIZATION);
        Localization_Update();
        if (HealthMonitor_IsFatal())
        {
            continue;
        }
        HealthMonitor_SetStage(HEALTH_TASK_CONTROL, HEALTH_STAGE_MISSION);
        MissionRoute_Runtime_Process();
        if (HealthMonitor_IsFatal())
        {
            continue;
        }
        HealthMonitor_SetStage(HEALTH_TASK_CONTROL, HEALTH_STAGE_KEY);
        if (g_key_pressed)
        {
            g_key_pressed = 0;
            if (MissionRoute_Runtime_ExternalStart())
            {
                printf("external start: accepted\r\n");
            }
            else
            {
                printf("external start: select start and download route first\r\n");
            }
        }
        if (HealthMonitor_IsFatal())
        {
            continue;
        }
        HealthMonitor_SetStage(HEALTH_TASK_CONTROL, HEALTH_STAGE_NAVIGATION);
        FieldNavigation_Process();
        if (HealthMonitor_IsFatal())
        {
            continue;
        }

        HealthMonitor_SetStage(HEALTH_TASK_CONTROL, HEALTH_STAGE_DIAGNOSTICS);
        HealthControl_EndCycle();
        HealthMonitor_ReportCycle((uint32_t)(HAL_GetTick() - cycle_start));
        HealthMonitor_ReportProgress(HEALTH_TASK_CONTROL);
        HealthMonitor_SetStage(HEALTH_TASK_CONTROL, HEALTH_STAGE_IDLE);
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(CONTROL_TASK_PERIOD_MS));
    }
}

static void DebugTask(void *pvParameters)
{
    TxService_Run(pvParameters);
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *task_name)
{
    (void)task_name;
    /* 不解引用可能已损坏的任务名；保留 TCB 地址供 ELF/调试器定位。 */
    HealthMonitor_Panic(HEALTH_REASON_STACK_OVERFLOW, (uint32_t)(uintptr_t)task);

    taskDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}
