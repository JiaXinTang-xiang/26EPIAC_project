#ifndef CAR_RUNTIME_CONFIG_H
#define CAR_RUNTIME_CONFIG_H

/*============================== FreeRTOS 启动任务 ==============================*/
#define START_TASK_STACK                       256U                                     // 任务栈深度，单位 StackType_t 字；当前 Cortex-M7 每字 4 byte
#define START_TASK_PRIORITY                    1U                                       // 任务优先级，无量纲；数值越大优先级越高

/*============================== BMI088 姿态任务：当前导航使用 HWT101 ==============================*/
#define IMU_TASK_STACK                         512U                                     // 任务栈深度，单位 StackType_t 字；当前 Cortex-M7 每字 4 byte
#define IMU_TASK_PRIORITY                      6U                                       // 任务优先级，无量纲；数值越大优先级越高
#define IMU_TASK_PERIOD_MS                     1U                                       // 任务调度周期，单位 ms

/*============================== 下位机控制任务调度 ==============================*/
#define CONTROL_TASK_STACK                     768U                                     // 任务栈深度，单位 StackType_t 字；当前 Cortex-M7 每字 4 byte
#define CONTROL_TASK_PRIORITY                  4U                                       // 任务优先级，无量纲；数值越大优先级越高
#define CONTROL_TASK_PERIOD_MS                 2U                                       // 任务调度周期，单位 ms

/*============================== 事件驱动串口接收：无数据时阻塞等待通知 ==============================*/
#define RX_TASK_STACK                          768U                                     // 栈深度，单位 StackType_t 字
#define RX_TASK_PRIORITY                       5U                                       // 高于控制任务，低于 IMU
#define RX_TASK_BYTES_PER_PORT                 128U                                     // 每轮每串口最大解析字节数
#define RX_TASK_MAX_ACTIVE_PASSES              4U                                       // 同一 tick 连续接收唤醒达到此次数后也让出 CPU
#define RX_TASK_BACKLOG_YIELD_MS               1U                                       // 持续积压时阻塞让出 CPU，单位 ms
#define RX_FRAME_QUEUE_DEPTH                   12U                                      // 各串口独立完整消息队列深度
#define RX_CONTROL_FRAMES_PER_PORT             12U                                      // 控制周期内每串口最多应用消息数

/*============================== USART1 发送服务：复用 DebugTask，通知驱动 ==============================*/
#define DEBUG_TASK_STACK                       768U                                     // 任务栈深度，单位 StackType_t 字；当前 Cortex-M7 每字 4 byte
#define DEBUG_TASK_PRIORITY                    3U                                       // 任务优先级，无量纲；数值越大优先级越高

#endif /* CAR_RUNTIME_CONFIG_H */
