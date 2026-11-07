#include "Basic_task.h"
#include "Runmap_task.h"
#include "Power_task.h"

/* FreeRTOS栈深度的单位是32位word，不是字节。 */
#define KEY_STACK_SIZE          192U
#define OLED_STACK_SIZE         768U /* 浮点排版+I2C页缓冲现已集中到这个任务。 */
#define JY62_STACK_SIZE         512U
#define STEPCTRL_STACK_SIZE     512U
#define MOTION_STACK_SIZE      1024U
#define POWER_STACK_SIZE        256U

/* 0为Idle；按键停轮必须最先响应，控制高于反馈，OLED低于控制。 */
#define KEY_PRIORITY              4U
#define MOTION_PRIORITY           3U
#define FEEDBACK_PRIORITY         2U
#define OLED_PRIORITY             1U
#define POWER_PRIORITY            1U

#define KEY_TASK_PERIOD          pdMS_TO_TICKS(10U)
#define OLED_TASK_PERIOD         pdMS_TO_TICKS(200U)

TaskHandle_t KEY_handle = NULL;
TaskHandle_t OLED_handle = NULL;
TaskHandle_t JY62_handle = NULL;
TaskHandle_t STEPCTRL_handle = NULL;
TaskHandle_t RUNMAP_handle = NULL;
TaskHandle_t POWER_handle = NULL;

volatile uint8_t app_fault_code = 0U;
volatile uint32_t oled_overrun_count = 0U;

void Key_task(void *pvParameters);
#if ROSE_DEBUG_OLED
void OLED_Refresh_Task(void *pvParameters);
#endif
void JY62_Read_Task(void *pvParameters);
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
    App_CreateTask(Key_task, "Key_task", KEY_STACK_SIZE, KEY_PRIORITY, &KEY_handle, 1U);
#if ROSE_DEBUG_OLED
    App_CreateTask(OLED_Refresh_Task, "OLED_Refresh", OLED_STACK_SIZE,
                   OLED_PRIORITY, &OLED_handle, 2U);
#endif
    App_CreateTask(JY62_Read_Task, "JY62_Read", JY62_STACK_SIZE,
                   FEEDBACK_PRIORITY, &JY62_handle, 3U);
    App_CreateTask(Stepcontrol_task, "Stepcontrol", STEPCTRL_STACK_SIZE,
                   FEEDBACK_PRIORITY, &STEPCTRL_handle, 5U);
    App_CreateTask(Runmap_task, "Runmap", MOTION_STACK_SIZE,
                   MOTION_PRIORITY, &RUNMAP_handle, 6U);
    App_CreateTask(Power_task, "Power", POWER_STACK_SIZE,
                   POWER_PRIORITY, &POWER_handle, 10U);
    vTaskStartScheduler();
    /* 正常情况下调度器绝不会返回；返回通常表示Idle任务也创建失败。 */
    app_fault_code = 7U;
    RGB_Control(1, 0, 0);
    for (;;) { }
}

/**
 * @brief 10ms非阻塞消抖；KEY1短按松手运行起点2，长按1秒运行起点1，只触发一次。
 * @note KEY2优先且立即投递停轮；停止后两键都释放才重新允许启动，不用HAL_Delay忙等。
 */
void Key_task(void *pvParameters)
{
    TickType_t last_wake = xTaskGetTickCount();
    uint8_t sample = 0U, previous_sample = 0U, stable = 0U, same_count = 0U;
    uint8_t start_armed = 1U; // 一次按下只启动一次；停止后先释放两键，才允许再次启动
    uint8_t key1_pending = 0U;
    TickType_t key1_pressed_tick = 0U;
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
            if (stable == 0U)
            {
                /* 短按必须到松手才决定，避免先启动起点2再触发起点1长按。 */
                if (key1_pending && start_armed)
                {
                    Runmap_RequestStart();
                    RGB_Control(0, 0, 1);
                }
                key1_pending = 0U;
                start_armed = 1U;
            }
            else if (stable == KEY1_PRESS)
            {
                if (start_armed)
                {
                    key1_pending = 1U;
                    key1_pressed_tick = xTaskGetTickCount();
                }
            }
            else if (stable == KEY2_PRESS)
            {
                start_armed = 0U; // 松开KEY2但仍按住KEY1，不得被误认为再次按下启动
                key1_pending = 0U; // 取消待定短按及长按
                Runmap_RequestStop();
                RGB_Control(1, 0, 0);
            }
        }
        /* 当前采样也必须仍是KEY1，松手或按下KEY2的第一帧不再触发长按。 */
        if (sample == KEY1_PRESS && stable == KEY1_PRESS && key1_pending && start_armed &&
            (TickType_t)(xTaskGetTickCount() - key1_pressed_tick) >= pdMS_TO_TICKS(KEY1_ROUTE_LONG_PRESS_MS))
        {
            Runmap_RequestStartRoute(RUNMAP_ROUTE_START1);
            RGB_Control(0, 1, 0);
            key1_pending = 0U;
            start_armed = 0U; // 长按已启动，继续按住或随后松手都不再发短按启动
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
