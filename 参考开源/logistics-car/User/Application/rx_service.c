#include "rx_service.h"
#include "health_monitor.h"
#include "stm32h7xx_hal.h"
#include "runtime_config.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "Command_control.h"
#include "Camera_revice.h"
#include "Emm_Transport.h"

static TaskHandle_t rx_task_handle;
static QueueHandle_t rx_queues[RX_PORT_COUNT];
static RxPortStats_t rx_stats[RX_PORT_COUNT];
static bool rx_queue_overflow[RX_PORT_COUNT];

void RxStream_Reset(RxStream_t *stream)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    stream->head = 0U;
    stream->tail = 0U;
    stream->overflow = false;
    __set_PRIMASK(primask);
}

void RxStream_Push(RxStream_t *stream, uint8_t byte, uint32_t tick, uint32_t generation)
{
    uint16_t next = (uint16_t)((stream->head + 1U) % stream->capacity);
    if (stream->overflow || next == stream->tail)
    {
        stream->overflow = true;
        stream->dropped_bytes++;
        return;
    }
    stream->bytes[stream->head] = byte;
    stream->ticks[stream->head] = tick;
    if (stream->generations != NULL) stream->generations[stream->head] = generation;
    __DMB();
    stream->head = next;
}

bool RxStream_Pop(RxStream_t *stream, uint8_t *byte, uint32_t *tick, uint32_t *generation)
{
    if (stream->overflow || stream->tail == stream->head) return false;
    __DMB();
    *byte = stream->bytes[stream->tail];
    *tick = stream->ticks[stream->tail];
    *generation = stream->generations != NULL ? stream->generations[stream->tail] : 0U;
    __DMB();
    stream->tail = (uint16_t)((stream->tail + 1U) % stream->capacity);
    return true;
}

bool RxStream_RecoverOverflow(RxStream_t *stream)
{
    bool overflow;
    taskENTER_CRITICAL();
    overflow = stream->overflow;
    if (overflow)
    {
        stream->tail = stream->head;
        stream->overflow = false;
    }
    taskEXIT_CRITICAL();
    return overflow;
}

bool RxStream_HasData(const RxStream_t *stream)
{
    return stream->overflow || stream->head != stream->tail;
}

bool RxService_Init(void)
{
    for (unsigned port = 0U; port < RX_PORT_COUNT; ++port)
    {
        rx_queues[port] = xQueueCreate(RX_FRAME_QUEUE_DEPTH, sizeof(RxFrame_t));
        if (rx_queues[port] == NULL)
        {
            for (unsigned previous = 0U; previous < port; ++previous)
            {
                vQueueDelete(rx_queues[previous]);
                rx_queues[previous] = NULL;
            }
            return false;
        }
    }
    return true;
}

static void RxService_Task(void *argument)
{
    uint32_t events;
    unsigned active_passes = 0U;
    (void)argument;
    for (;;)
    {
        /* 启动时先处理调度器启动前积累的数据；只有 RxTask 消费原始字节。 */
        HealthMonitor_SetStage(HEALTH_TASK_RX, HEALTH_STAGE_RX);
        bool pending = Emm_Transport_ReceiveProcess(true, RX_TASK_BYTES_PER_PORT);
        pending = Emm_Transport_ReceiveProcess(false, RX_TASK_BYTES_PER_PORT) || pending;
        pending = Camera_Revice_ReceiveProcess(RX_TASK_BYTES_PER_PORT) || pending;
        pending = Command_Control_ReceiveProcess(RX_TASK_BYTES_PER_PORT) || pending;
        HealthMonitor_ReportProgress(HEALTH_TASK_RX);
        if (pending || ++active_passes >= RX_TASK_MAX_ACTIVE_PASSES)
        {
            /* 超载时让出一个 tick，保证较低优先级控制任务仍有执行机会。
             * taskYIELD 只能让给同优先级任务，不能替代这里的阻塞。 */
            vTaskDelay(pdMS_TO_TICKS(RX_TASK_BACKLOG_YIELD_MS));
            active_passes = 0U;
        }
        else
        {
            /* 不清除等待前已到达的通知，覆盖检查空队列与阻塞之间的竞态。 */
            TickType_t before_wait = xTaskGetTickCount();
            (void)xTaskNotifyWait(0U, UINT32_MAX, &events, portMAX_DELAY);
            if (xTaskGetTickCount() != before_wait) active_passes = 0U;
        }
    }
}

bool RxService_Start(void)
{
    return xTaskCreate(RxService_Task, "RxTask", RX_TASK_STACK, NULL,
                       RX_TASK_PRIORITY, &rx_task_handle) == pdPASS;
}

void RxService_Probe(void)
{
    if (rx_task_handle != NULL) (void)xTaskNotify(rx_task_handle, 1UL << 31U, eSetBits);
}

bool RxService_IsStarted(void)
{
    return rx_task_handle != NULL;
}

void RxService_NotifyFromISR(RxPort_t port)
{
    BaseType_t higher_priority_woken = pdFALSE;
    if (rx_task_handle == NULL || (unsigned)port >= RX_PORT_COUNT) return;
    (void)xTaskNotifyFromISR(rx_task_handle, 1UL << port, eSetBits, &higher_priority_woken);
    portYIELD_FROM_ISR(higher_priority_woken);
}

void RxService_Notify(RxPort_t port)
{
    if (rx_task_handle != NULL && (unsigned)port < RX_PORT_COUNT)
        (void)xTaskNotify(rx_task_handle, 1UL << port, eSetBits);
}

bool RxService_PostFrame(RxPort_t port, const RxFrame_t *frame)
{
    if ((unsigned)port >= RX_PORT_COUNT || frame == NULL || frame->length > RX_FRAME_PAYLOAD_CAPACITY ||
        rx_queues[port] == NULL) return false;
    if (xQueueSend(rx_queues[port], frame, 0U) != pdPASS)
    {
        taskENTER_CRITICAL();
        rx_queue_overflow[port] = true;
        rx_stats[port].dropped_frames++;
        HealthMonitor_Event(HEALTH_REASON_RX_DROPPED, port, rx_stats[port].dropped_frames);
        taskEXIT_CRITICAL();
        return false;
    }
    taskENTER_CRITICAL();
    rx_stats[port].frames++;
    uint32_t delay = (uint32_t)(HAL_GetTick() - frame->tick);
    if (delay > rx_stats[port].maximum_parse_delay_ms)
        rx_stats[port].maximum_parse_delay_ms = delay;
    uint32_t count = (uint32_t)uxQueueMessagesWaiting(rx_queues[port]);
    if (count > rx_stats[port].queue_high_water) rx_stats[port].queue_high_water = count;
    taskEXIT_CRITICAL();
    return true;
}

bool RxService_TakeFrame(RxPort_t port, RxFrame_t *frame)
{
    return (unsigned)port < RX_PORT_COUNT && frame != NULL && rx_queues[port] != NULL &&
           xQueueReceive(rx_queues[port], frame, 0U) == pdPASS;
}

bool RxService_TakeOverflow(RxPort_t port)
{
    bool overflow;
    if ((unsigned)port >= RX_PORT_COUNT) return false;
    taskENTER_CRITICAL();
    overflow = rx_queue_overflow[port];
    rx_queue_overflow[port] = false;
    taskEXIT_CRITICAL();
    return overflow;
}

void RxService_GetStats(RxPort_t port, RxPortStats_t *stats)
{
    if ((unsigned)port >= RX_PORT_COUNT || stats == NULL) return;
    taskENTER_CRITICAL();
    *stats = rx_stats[port];
    taskEXIT_CRITICAL();
}
