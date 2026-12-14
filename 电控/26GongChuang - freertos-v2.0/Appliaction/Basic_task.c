#include "Basic_task.h"
#include "Power_task.h"
#include "Arm_link_task.h"

/* FreeRTOS栈深度的单位是32位word，不是字节。 */
#define OLED_STACK_SIZE         768U /* 浮点排版+I2C页缓冲现已集中到这个任务。 */
#define IMU_STACK_SIZE         512U
#define STEPCTRL_STACK_SIZE     512U
#define MOTION_STACK_SIZE      1024U
#define POWER_STACK_SIZE        256U

/* 0为Idle；运动任务优先于反馈和显示，串口任务只提交请求。 */
#define MOTION_PRIORITY           3U
#define FEEDBACK_PRIORITY         2U
#define OLED_PRIORITY             1U
#define POWER_PRIORITY            1U

#define OLED_TASK_PERIOD         pdMS_TO_TICKS(200U)

TaskHandle_t OLED_handle = NULL;
TaskHandle_t IMU_handle = NULL;
TaskHandle_t STEPCTRL_handle = NULL;
TaskHandle_t RUNMAP_handle = NULL;
TaskHandle_t POWER_handle = NULL;
static TaskHandle_t arm_link_handle;

volatile uint8_t app_fault_code = 0U;
volatile uint32_t oled_overrun_count = 0U;

#if ROSE_DEBUG_OLED
void OLED_Refresh_Task(void *pvParameters);
#endif
void IMU_Read_Task(void *pvParameters);
void Stepcontrol_task(void *pvParameters);
void Runmap_task(void *pvParameters);

/* 任务创建失败时禁止进入不完整的调度状态；故障码在Keil Watch中可读。 */
static void App_CreateTask(TaskFunction_t entry, const char *name,
                           configSTACK_DEPTH_TYPE stack_words, UBaseType_t priority,
                           TaskHandle_t *handle, uint8_t fault_code)
{
    if (xTaskCreate(entry, name, stack_words, NULL, priority, handle) != pdPASS)
    {
        app_fault_code = fault_code;
        RGB_Control(1, 0, 0);
        for (;;) { }
    }
}

/**
 * @brief 按任务重要性创建任务，运动只有Runmap一个入口，不再创建独立航向测试。
 */
void freertos_start(void)
{
#if ROSE_DEBUG_OLED
    App_CreateTask(OLED_Refresh_Task, "OLED_Refresh", OLED_STACK_SIZE,
                   OLED_PRIORITY, &OLED_handle, 2U);
#endif
    App_CreateTask(IMU_Read_Task, "IMU_Read", IMU_STACK_SIZE,
                   FEEDBACK_PRIORITY, &IMU_handle, 3U);
    App_CreateTask(Stepcontrol_task, "Stepcontrol", STEPCTRL_STACK_SIZE,
                   FEEDBACK_PRIORITY, &STEPCTRL_handle, 5U);
    App_CreateTask(Runmap_task, "Runmap", MOTION_STACK_SIZE,
                   MOTION_PRIORITY, &RUNMAP_handle, 6U);
    App_CreateTask(Power_task, "Power", POWER_STACK_SIZE,
                   POWER_PRIORITY, &POWER_handle, 10U);
    App_CreateTask(ChassisArmLink_Task, "ArmLink", 512U, 1U, &arm_link_handle, 11U);
    vTaskStartScheduler();
    /* 正常情况下调度器绝不会返回；返回通常表示Idle任务也创建失败。 */
    app_fault_code = 7U;
    RGB_Control(1, 0, 0);
    for (;;) { }
}

#if ROSE_DEBUG_OLED
/**
 * @brief 唯一的OLED运行期写入者：先排版、后整屏I2C刷新。
 * @note  OLED坏/慢只会延迟自身，不应在控制任务中等待I2C。
 */
void OLED_Refresh_Task(void *pvParameters)
{
    TickType_t last_wake = xTaskGetTickCount();
    (void)pvParameters;
    /* 上电LOGO只在启动时显示；进入实时界面前先清掉其残留像素。 */
    OLED_operate_gram(PEN_CLEAR);
    for (;;)
    {
        /* 跑图调试统一绘制五行，距离只显示上次停车结果。 */
        Stepcontrol_OLED_Render();
        OLED_refresh_gram();
        if ((xTaskGetTickCount() - last_wake) >= OLED_TASK_PERIOD)
        {
            /* I2C出错/超时后跳过过期帧，避免刷屏任务连续补刷。 */
            oled_overrun_count++;
            last_wake = xTaskGetTickCount();
        }
        vTaskDelayUntil(&last_wake, OLED_TASK_PERIOD);
    }
}
#endif

/* malloc/栈故障不做复杂CAN调用：当前上下文可能已损坏，必须依赖硬件急停。 */
void vApplicationMallocFailedHook(void)
{
    app_fault_code = 8U;
    RGB_Control(1, 0, 0);
    taskDISABLE_INTERRUPTS();
    for (;;) { }
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    app_fault_code = 9U;
    RGB_Control(1, 0, 0);
    taskDISABLE_INTERRUPTS();
    for (;;) { }
}
