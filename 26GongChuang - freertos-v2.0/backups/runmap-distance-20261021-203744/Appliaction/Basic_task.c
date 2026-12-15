#include "Basic_task.h"
#include "HeadingTest_task.h"

/* FreeRTOS栈深度的单位是32位word，不是字节。 */
#define KEY_STACK_SIZE          192U
#define OLED_STACK_SIZE         768U /* 浮点排版+I2C页缓冲现已集中到这个任务。 */
#define JY62_STACK_SIZE         512U
#define COM_STACK_SIZE          256U
#define STEPCTRL_STACK_SIZE     512U
#define MOTION_STACK_SIZE      1024U

/* 0为Idle；按键停轮必须最先响应，控制高于反馈，OLED/上位机低于控制。 */
#define KEY_PRIORITY              4U
#define MOTION_PRIORITY           3U
#define FEEDBACK_PRIORITY         2U
#define COM_PRIORITY              1U
#define OLED_PRIORITY             1U

#define KEY_TASK_PERIOD          pdMS_TO_TICKS(10U)
#define OLED_TASK_PERIOD         pdMS_TO_TICKS(200U)

TaskHandle_t KEY_handle = NULL;
TaskHandle_t OLED_handle = NULL;
TaskHandle_t JY62_handle = NULL;
TaskHandle_t COM_handle = NULL;
TaskHandle_t STEPCTRL_handle = NULL;
TaskHandle_t RUNMAP_handle = NULL;
#if HEADING_TEST_ENABLE
TaskHandle_t HEADING_TEST_handle = NULL;
#endif

volatile uint8_t app_fault_code = 0U;
volatile uint32_t oled_overrun_count = 0U;

void Key_task(void *pvParameters);
#if ROSE_DEBUG_OLED
void OLED_Refresh_Task(void *pvParameters);
#endif
void JY62_Read_Task(void *pvParameters);
void Communication_task(void *pvParameters);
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
 * @brief 按任务重要性创建任务，检测堆不足；运动测试与原跑图互斥。
 */
void freertos_start(void)
{
    App_CreateTask(Key_task, "Key_task", KEY_STACK_SIZE, KEY_PRIORITY, &KEY_handle, 1U);
#if ROSE_DEBUG_OLED
    App_CreateTask(OLED_Refresh_Task, "OLED_Refresh", OLED_STACK_SIZE,
                   OLED_PRIORITY, &OLED_handle, 2U);
#endif
    App_CreateTask(JY62_Read_Task, "JY62_Read", JY62_STACK_SIZE,
                   FEEDBACK_PRIORITY, &JY62_handle, 3U);
    App_CreateTask(Communication_task, "Communication", COM_STACK_SIZE,
                   COM_PRIORITY, &COM_handle, 4U);
    App_CreateTask(Stepcontrol_task, "Stepcontrol", STEPCTRL_STACK_SIZE,
                   FEEDBACK_PRIORITY, &STEPCTRL_handle, 5U);
#if HEADING_TEST_ENABLE
    App_CreateTask(HeadingTest_task, "HeadingTest", MOTION_STACK_SIZE,
                   MOTION_PRIORITY, &HEADING_TEST_handle, 6U);
#else
    App_CreateTask(Runmap_task, "Runmap", MOTION_STACK_SIZE,
                   MOTION_PRIORITY, &RUNMAP_handle, 6U);
#endif
    vTaskStartScheduler();
    /* 正常情况下调度器绝不会返回；返回通常表示Idle任务也创建失败。 */
    app_fault_code = 7U;
    RGB_Control(1, 0, 0);
    for (;;) { }
}

/**
 * @brief 10ms非阻塞扫描按键，连续两次读数相同才确认，按下一次只发一次命令。
 * @note  KEY2同时按下时优先；高优先级任务内不得使用HAL_Delay忙等。
 */
void Key_task(void *pvParameters)
{
    TickType_t last_wake = xTaskGetTickCount();
    uint8_t sample = 0U, previous_sample = 0U, stable = 0U, same_count = 0U;
    (void)pvParameters;
    for (;;)
    {
        sample = (KEY2 == GPIO_PIN_RESET) ? KEY2_PRESS :
                 ((KEY1 == GPIO_PIN_RESET) ? KEY1_PRESS : 0U);
        same_count = (sample == previous_sample) ? (same_count < 2U ? same_count + 1U : 2U) : 1U;
        previous_sample = sample;
        if (same_count >= 2U && sample != stable)
        {
            stable = sample;
            if (stable == KEY1_PRESS)
            {
#if HEADING_TEST_ENABLE
                /* STOP尚未被控制任务取走时，后来的KEY1不能覆盖急停请求。 */
                if (heading_test_command != HEADING_TEST_CMD_STOP)
                    heading_test_command = HEADING_TEST_CMD_START;
#else
                Run = 0;
                flag = 1;
                RGB_Control(0, 0, 1);
#endif
            }
            else if (stable == KEY2_PRESS)
            {
#if HEADING_TEST_ENABLE
                heading_test_command = HEADING_TEST_CMD_STOP;
#else
                RGB_Control(1, 0, 0);
#endif
            }
        }
        vTaskDelayUntil(&last_wake, KEY_TASK_PERIOD);
    }
}

#if ROSE_DEBUG_OLED
/**
 * @brief 唯一的OLED运行期写入者：先排版、后整屏I2C刷新。
 * @note  OLED坏/慢只会延迟自身，不应在控制任务中等待I2C。
 */
void OLED_Refresh_Task(void *pvParameters)
{
    TickType_t last_wake = xTaskGetTickCount();
#if !HEADING_TEST_ENABLE
    char line[32];
#endif
    (void)pvParameters;
    /* 上电LOGO只在启动时显示；进入实时界面前先清掉其残留像素。 */
    OLED_operate_gram(PEN_CLEAR);
    for (;;)
    {
        /* 航向测试由专用排版函数绘制五行；正常模式仍保留三轴角度。 */
#if !HEADING_TEST_ENABLE
        snprintf(line, sizeof(line), "P%+4.0f R%+4.0f Y%+6.1f",
                 Xreadangle.Pitch, Xreadangle.Roll, Xreadangle.Yaw);
        OLED_show_line(0, line);
#endif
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
