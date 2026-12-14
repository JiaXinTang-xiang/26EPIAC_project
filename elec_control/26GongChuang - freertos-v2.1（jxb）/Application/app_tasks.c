#include "app_tasks.h"
#include "gimbal_control.h"
#include "arm_motion.h"
#include "stepper_feedback_task.h"
#include "can_driver.h"

static TaskHandle_t damiao_test_handle;
static TaskHandle_t arm_handle;
static TaskHandle_t stepcontrol_handle;

/* 同一CAN1上：1、2号用扩展帧，3号达妙用标准帧。
 * Arm依次完成1号和2号回零，3号独立启动，不等待前两轴。
 * 达妙优先级高于Arm，避免前两轴的停稳确认阻塞其20ms控制周期。
 * 保留毫米接口和碰撞保护，不创建OLED、按键或舵机测试任务。
 */
void Arm_TasksStart(void)
{
    BaseType_t created;
    if (CAN_Driver_InitTxMutex() != HAL_OK) Error_Handler();
    created = xTaskCreate(Arm_MotionTask, "Arm_MotionTask", 1024U, NULL, 3U, &arm_handle);
    if (created != pdPASS) Error_Handler();
    created = xTaskCreate(StepperFeedback_Task, "StepperFeedback_Task", 512U, NULL, 1U, &stepcontrol_handle);
    if (created != pdPASS) Error_Handler();
#if GIMBAL_CONTROL_ENABLE
    created = xTaskCreate(Gimbal_ControlTask, "Gimbal_ControlTask", 1024U, NULL, 4U, &damiao_test_handle);
    if (created != pdPASS) Error_Handler();
#endif
    created = xTaskCreate(Communication_task, "ArmLink", 640U, NULL, 2U, NULL);
    if (created != pdPASS) Error_Handler();
    vTaskStartScheduler();
    Error_Handler();
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    (void)name;
    taskDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}
