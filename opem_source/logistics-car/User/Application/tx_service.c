#include "tx_service.h"
#include "tx_config.h"
#include "debug_config.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define TX_NOTIFY_DATA  1UL
#define TX_NOTIFY_DONE  2UL
#define TX_NOTIFY_ERROR 4UL

typedef struct
{
    uint16_t length;
    uint32_t tick, id;
} TxMetadata_t;

typedef struct
{
    TaskHandle_t owner;
    uint16_t length;
    bool discard, formatting;
    char bytes[TX_LOG_LINE_BYTES];
    char formatted[TX_LOG_LINE_BYTES];
} TxLogLine_t;

/* 池只由 CPU 访问；DMA 永远使用专用 RAM_D1 暂存，绝不引用调用者栈或 RTOS 堆。 */
static uint8_t protocol_data[TX_PROTOCOL_DEPTH][TX_PROTOCOL_BYTES] __attribute__((section(".tx_buffer")));
static uint8_t log_data[TX_LOG_DEPTH][TX_LOG_LINE_BYTES] __attribute__((section(".tx_buffer")));
static TxLogLine_t lines[TX_LOG_PRODUCERS] __attribute__((section(".tx_buffer")));
static uint8_t dma_data[TX_PROTOCOL_BYTES] __attribute__((section(".dma_buffer"), aligned(32)));
static TxMetadata_t protocol_meta[TX_PROTOCOL_DEPTH], log_meta[TX_LOG_DEPTH];
static QueueHandle_t protocol_free, protocol_ready, log_free, log_ready;
static TaskHandle_t tx_task, reply_owner;
static TxServiceStats_t statistics;
static bool boot_ready, sealed, initialized, offline, reply_failed;
static bool format_busy;
static uint16_t reply_slot, reply_length;
static uint32_t next_id;
static volatile bool active;
static volatile uint32_t active_events;
static char boot_format[TX_LOG_LINE_BYTES] __attribute__((section(".tx_buffer")));

static uint32_t Tx_Lock(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    return mask;
}

static bool Tx_TaskContext(void)
{
    return __get_IPSR() == 0U && __get_PRIMASK() == 0U &&
           __get_BASEPRI() == 0U && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING;
}

static TxSubmitResult_t Tx_Reject(TxSubmitResult_t result)
{
    uint32_t mask = Tx_Lock();
    statistics.protocol_submit_failed++;
    __set_PRIMASK(mask);
    return result;
}

static void Tx_Drop(uint32_t bytes, bool record)
{
    uint32_t mask = Tx_Lock();
    statistics.log_bytes_dropped += bytes;
    if (record) statistics.log_dropped++;
    __set_PRIMASK(mask);
}

static bool Tx_FormatAcquire(void)
{
    uint32_t mask = Tx_Lock();
    bool available = !format_busy;
    if (available) format_busy = true;
    __set_PRIMASK(mask);
    return available;
}

static void Tx_FormatRelease(void)
{
    uint32_t mask = Tx_Lock();
    format_busy = false;
    __set_PRIMASK(mask);
}

static void Tx_Notify(void)
{
    if (tx_task != NULL) (void)xTaskNotify(tx_task, TX_NOTIFY_DATA, eSetBits);
}

void TxService_BootReady(void)
{
    boot_ready = true;
}

bool TxService_Init(void)
{
    /* 即使分配失败，也不能在调度器启动后偷偷回退为同步发送。 */
    sealed = true;
    if (initialized) return true;
    memset(lines, 0, sizeof(lines));
    protocol_free = xQueueCreate(TX_PROTOCOL_DEPTH, sizeof(uint16_t));
    protocol_ready = xQueueCreate(TX_PROTOCOL_DEPTH, sizeof(uint16_t));
    log_free = xQueueCreate(TX_LOG_DEPTH, sizeof(uint16_t));
    log_ready = xQueueCreate(TX_LOG_DEPTH, sizeof(uint16_t));
    if (protocol_free == NULL || protocol_ready == NULL || log_free == NULL || log_ready == NULL)
    {
        if (protocol_free != NULL) vQueueDelete(protocol_free);
        if (protocol_ready != NULL) vQueueDelete(protocol_ready);
        if (log_free != NULL) vQueueDelete(log_free);
        if (log_ready != NULL) vQueueDelete(log_ready);
        protocol_free = protocol_ready = log_free = log_ready = NULL;
        offline = true;
        return false;
    }
    for (uint16_t i = 0; i < TX_PROTOCOL_DEPTH; ++i) (void)xQueueSend(protocol_free, &i, 0);
    for (uint16_t i = 0; i < TX_LOG_DEPTH; ++i) (void)xQueueSend(log_free, &i, 0);
    initialized = true;
    return true;
}

static TxSubmitResult_t Tx_Reserve(uint16_t *slot)
{
    if (!initialized || offline || !Tx_TaskContext()) return Tx_Reject(TX_SUBMIT_UNAVAILABLE);
    if (xQueueReceive(protocol_free, slot, 0) != pdPASS) return Tx_Reject(TX_SUBMIT_FULL);
    return TX_SUBMIT_ACCEPTED;
}

static TxSubmitResult_t Tx_Publish(uint16_t slot, uint16_t length, uint32_t *ticket)
{
    uint32_t mask = Tx_Lock();
    uint32_t id = ++next_id;
    __set_PRIMASK(mask);
    protocol_meta[slot] = (TxMetadata_t){length, HAL_GetTick(), id};
    /* 临界区覆盖发布/峰值读取，避免消费者先取走导致峰值漏计。 */
    taskENTER_CRITICAL();
    BaseType_t sent = offline ? pdFAIL : xQueueSend(protocol_ready, &slot, 0);
    uint32_t depth = uxQueueMessagesWaiting(protocol_ready);
    if (depth > statistics.protocol_peak) statistics.protocol_peak = depth;
    taskEXIT_CRITICAL();
    if (sent != pdPASS)
    {
        (void)xQueueSend(protocol_free, &slot, 0);
        return Tx_Reject(offline ? TX_SUBMIT_UNAVAILABLE : TX_SUBMIT_FULL);
    }
    if (ticket != NULL) *ticket = id;
    Tx_Notify();
    return TX_SUBMIT_ACCEPTED;
}

TxSubmitResult_t TxService_SubmitProtocol(const void *data, uint16_t length, uint32_t *ticket)
{
    if (data == NULL || length == 0U) return Tx_Reject(TX_SUBMIT_INVALID);
    if (length > TX_PROTOCOL_BYTES) return Tx_Reject(TX_SUBMIT_TOO_LONG);
    uint16_t slot;
    TxSubmitResult_t result = Tx_Reserve(&slot);
    if (result != TX_SUBMIT_ACCEPTED) return result;
    memcpy(protocol_data[slot], data, length);
    return Tx_Publish(slot, length, ticket);
}

TxSubmitResult_t TxService_ReplyBegin(void)
{
    if (reply_owner != NULL) return Tx_Reject(TX_SUBMIT_UNAVAILABLE);
    TxSubmitResult_t result = Tx_Reserve(&reply_slot);
    if (result == TX_SUBMIT_ACCEPTED)
    {
        reply_owner = xTaskGetCurrentTaskHandle();
        reply_length = 0U;
        reply_failed = false;
    }
    return result;
}

int TxService_ReplyPrintf(const char *format, ...)
{
    if (format == NULL || !Tx_TaskContext() || reply_owner != xTaskGetCurrentTaskHandle() || reply_failed) return -1;
    if (!Tx_FormatAcquire()) { reply_failed = true; return -1; }
    va_list args;
    va_start(args, format);
    int length = vsnprintf((char *)&protocol_data[reply_slot][reply_length],
                          TX_PROTOCOL_BYTES - reply_length, format, args);
    va_end(args);
    Tx_FormatRelease();
    if (length < 0 || (unsigned)length >= TX_PROTOCOL_BYTES - reply_length)
    {
        reply_failed = true;
        return -1;
    }
    reply_length += (uint16_t)length;
    return length;
}

TxSubmitResult_t TxService_ReplyEnd(bool success)
{
    if (!Tx_TaskContext() || reply_owner != xTaskGetCurrentTaskHandle()) return Tx_Reject(TX_SUBMIT_UNAVAILABLE);
    if (TxService_ReplyPrintf(success ? "OK\r\n" : "ERR\r\n") < 0)
    {
        /* 构造失败不发送半份查询；已预留的槽仍能承载原协议 ERR。 */
        memcpy(protocol_data[reply_slot], "ERR\r\n", 5U);
        reply_length = 5U;
        (void)Tx_Reject(TX_SUBMIT_TOO_LONG);
    }
    uint16_t slot = reply_slot, length = reply_length;
    bool failed = reply_failed;
    reply_owner = NULL;
    TxSubmitResult_t result = Tx_Publish(slot, length, NULL);
    return failed && result == TX_SUBMIT_ACCEPTED ? TX_SUBMIT_TOO_LONG : result;
}

static bool Tx_LogPublish(const char *data, uint16_t length)
{
    uint16_t slot;
    if (offline || xQueueReceive(log_free, &slot, 0) != pdPASS) return false;
    memcpy(log_data[slot], data, length);
    log_meta[slot] = (TxMetadata_t){length, HAL_GetTick(), 0U};
    taskENTER_CRITICAL();
    BaseType_t sent = offline ? pdFAIL : xQueueSend(log_ready, &slot, 0);
    uint32_t depth = uxQueueMessagesWaiting(log_ready);
    if (depth > statistics.log_peak) statistics.log_peak = depth;
    taskEXIT_CRITICAL();
    if (sent != pdPASS) (void)xQueueSend(log_free, &slot, 0);
    else Tx_Notify();
    return sent == pdPASS;
}

static TxLogLine_t *Tx_Line(TaskHandle_t owner)
{
    TxLogLine_t *line = NULL;
    uint32_t mask = Tx_Lock();
    for (unsigned i = 0U; i < TX_LOG_PRODUCERS; ++i)
    {
        if (lines[i].owner == owner) { line = &lines[i]; break; }
    }
    if (line == NULL)
    {
        for (unsigned i = 0U; i < TX_LOG_PRODUCERS; ++i)
        {
            if (lines[i].owner == NULL) { line = &lines[i]; line->owner = owner; break; }
        }
    }
    __set_PRIMASK(mask);
    return line;
}

/* 绕开共享 stdout FILE 的缓冲；避免不同任务的 printf 先在 newlib 中拼成半条。
 * 保留普通 printf 源码/格式内容，GCC 将无格式 printf 优化为 puts 时也覆盖。 */
int __wrap_printf(const char *format, ...)
{
#if !DEBUG_PRINTF_TO_UART1
    va_list args;
    va_start(args, format);
    int result = vprintf(format, args);
    va_end(args);
    return result;
#else
    if (format == NULL) return -1;
    if (__get_IPSR() != 0U || __get_PRIMASK() != 0U || __get_BASEPRI() != 0U)
    {
        Tx_Drop(0U, true);
        return -1;
    }
    TxLogLine_t *line = NULL;
    char *buffer = boot_format;
    if (sealed)
    {
        if (!initialized || offline || !Tx_TaskContext()) return TxService_WriteLog("", 1);
        line = Tx_Line(xTaskGetCurrentTaskHandle());
        if (line == NULL || line->formatting) { Tx_Drop(0U, true); return -1; }
        line->formatting = true;
        buffer = line->formatted;
    }
    /* 当前 newlib 未启用每任务 _reent；格式化互斥采用立即失败，绝不让控制等待。 */
    if (!Tx_FormatAcquire())
    {
        if (line != NULL) line->formatting = false;
        Tx_Drop(0U, true);
        return -1;
    }
    va_list args;
    va_start(args, format);
    int length = vsnprintf(buffer, TX_LOG_LINE_BYTES, format, args);
    va_end(args);
    Tx_FormatRelease();
    if (line != NULL) line->formatting = false;
    if (length < 0 || length >= (int)TX_LOG_LINE_BYTES)
    {
        /* 格式化被截断时不发布前缀；丢弃当前半行，后续调用不能补成伪完整行。 */
        Tx_Drop(length > 0 ? (uint32_t)length : 0U, true);
        uint32_t mask = Tx_Lock();
        statistics.log_oversize++;
        __set_PRIMASK(mask);
        if (line != NULL)
        {
            Tx_Drop(line->length, false);
            line->length = 0U;
            /* 当前项目 printf 均完整行；截断输出保守丢弃后续到 LF。 */
            line->discard = true;
        }
        return -1;
    }
    return TxService_WriteLog(buffer, length);
#endif
}

int __wrap_puts(const char *text)
{
#if !DEBUG_PRINTF_TO_UART1
    extern int __real_puts(const char *);
    return __real_puts(text);
#else
    int length = (int)strlen(text);
    int accepted = TxService_WriteLog(text, length);
    int ended = TxService_WriteLog("\n", 1);
    return accepted < 0 || ended < 0 ? -1 : length + 1;
#endif
}

int __wrap_putchar(int character)
{
#if !DEBUG_PRINTF_TO_UART1
    extern int __real_putchar(int);
    return __real_putchar(character);
#else
    char byte = (char)character;
    return TxService_WriteLog(&byte, 1) < 0 ? -1 : (unsigned char)byte;
#endif
}

int TxService_WriteLog(const char *data, int length)
{
    if (data == NULL || length <= 0) return 0;
    if (!sealed && boot_ready && __get_IPSR() == 0U && __get_PRIMASK() == 0U &&
        __get_BASEPRI() == 0U && xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED &&
        huart1.gState == HAL_UART_STATE_READY)
    {
        if (length <= (int)TX_LOG_LINE_BYTES &&
            HAL_UART_Transmit(&huart1, (const uint8_t *)data, (uint16_t)length, TX_BOOT_TIMEOUT_MS) == HAL_OK)
        {
            statistics.boot_completed++;
            return length;
        }
        statistics.boot_failed++;
        Tx_Drop((uint32_t)length, true);
        return -1;
    }
    if (!initialized || offline || !Tx_TaskContext())
    {
        uint32_t mask = Tx_Lock();
        statistics.log_context_rejected++;
        __set_PRIMASK(mask);
        Tx_Drop((uint32_t)length, true);
        return -1;
    }
    TxLogLine_t *line = Tx_Line(xTaskGetCurrentTaskHandle());
    uint32_t mask;
    if (line == NULL)
    {
        Tx_Drop((uint32_t)length, true);
        return -1;
    }
    bool accepted = true;
    for (int i = 0; i < length; ++i)
    {
        if (line->discard)
        {
            Tx_Drop(1U, false);
            accepted = false;
            if (data[i] == '\n') line->discard = false;
            continue;
        }
        if (line->length == TX_LOG_LINE_BYTES)
        {
            Tx_Drop((uint32_t)line->length + 1U, true);
            mask = Tx_Lock();
            statistics.log_oversize++;
            __set_PRIMASK(mask);
            line->length = 0U;
            line->discard = data[i] != '\n';
            accepted = false;
            continue;
        }
        line->bytes[line->length++] = data[i];
        if (data[i] == '\n')
        {
            if (!Tx_LogPublish(line->bytes, line->length))
            {
                Tx_Drop(line->length, true);
                accepted = false;
            }
            line->length = 0U;
        }
    }
    if (line->length == 0U && !line->discard)
    {
        mask = Tx_Lock();
        line->owner = NULL;
        __set_PRIMASK(mask);
    }
    return accepted ? length : -1;
}

void TxService_GetStats(TxServiceStats_t *stats)
{
    if (stats == NULL) return;
    uint32_t mask = Tx_Lock();
    *stats = statistics;
    stats->online = initialized && !offline && tx_task != NULL;
    __set_PRIMASK(mask);
}

bool TxService_PrintStats(void)
{
    TxServiceStats_t s;
    TxService_GetStats(&s);
    return TxService_ReplyPrintf("[TX] online=%lu protocol_peak=%lu log_peak=%lu log_drop=%lu bytes_drop=%lu "
        "submit_fail=%lu oversize=%lu context=%lu protocol_done=%lu log_done=%lu failed=%lu "
        "start_fail=%lu errors=%lu timeouts=%lu recover_fail=%lu protocol_wait_max=%lu log_wait_max=%lu "
        "boot_done=%lu boot_fail=%lu done_id=%lu fail_id=%lu result=%lu hal=0x%lX dma=0x%lX\r\n",
        (unsigned long)s.online, (unsigned long)s.protocol_peak, (unsigned long)s.log_peak,
        (unsigned long)s.log_dropped, (unsigned long)s.log_bytes_dropped,
        (unsigned long)s.protocol_submit_failed, (unsigned long)s.log_oversize,
        (unsigned long)s.log_context_rejected, (unsigned long)s.protocol_completed,
        (unsigned long)s.log_completed, (unsigned long)s.send_failed, (unsigned long)s.start_failed,
        (unsigned long)s.errors, (unsigned long)s.timeouts, (unsigned long)s.recovery_failed,
        (unsigned long)s.protocol_max_queue_ms, (unsigned long)s.log_max_queue_ms,
        (unsigned long)s.boot_completed, (unsigned long)s.boot_failed,
        (unsigned long)s.last_completed_id, (unsigned long)s.last_failed_id,
        (unsigned long)s.last_result, (unsigned long)s.last_hal_error,
        (unsigned long)s.last_dma_error) >= 0;
}

static void Tx_InterruptEvent(uint32_t event)
{
    if (!active || tx_task == NULL) return;
    active_events |= event;
    BaseType_t wake = pdFALSE;
    (void)xTaskNotifyFromISR(tx_task, event, eSetBits, &wake);
    portYIELD_FROM_ISR(wake);
}

void TxService_TxCompleteFromISR(void)
{
    Tx_InterruptEvent(TX_NOTIFY_DONE);
}

void TxService_DmaErrorFromISR(DMA_HandleTypeDef *dma)
{
    if (dma != huart1.hdmatx) return;
    /* 不走 HAL 通用 UART_DMAError：该函数会结束同一 UART 的 RX。 */
    ATOMIC_CLEAR_BIT(huart1.Instance->CR3, USART_CR3_DMAT);
    ATOMIC_CLEAR_BIT(huart1.Instance->CR1, USART_CR1_TCIE);
    statistics.last_dma_error = dma->ErrorCode;
    Tx_InterruptEvent(TX_NOTIFY_ERROR);
}

static bool Tx_Stop(void)
{
    /* 错误路径只停 TX。失败时保留 DMA 暂存，进入离线，禁止复用/回退同步。 */
    HAL_StatusTypeDef result = HAL_UART_AbortTransmit(&huart1);
    if (huart1.hdmatx != NULL && HAL_DMA_Abort(huart1.hdmatx) != HAL_OK &&
        huart1.hdmatx->State != HAL_DMA_STATE_READY) result = HAL_ERROR;
    __HAL_UART_CLEAR_FLAG(&huart1, UART_CLEAR_TCF);
    HAL_NVIC_ClearPendingIRQ(DMA1_Stream5_IRQn);
    return result == HAL_OK && huart1.hdmatx != NULL &&
           ((((DMA_Stream_TypeDef *)huart1.hdmatx->Instance)->CR & DMA_SxCR_EN) == 0U);
}

static TxResult_t Tx_Send(uint16_t length)
{
    uint32_t ignored;
    (void)xTaskNotifyWait(0U, UINT32_MAX, &ignored, 0U);
    if (huart1.Init.BaudRate == 0U) return TX_RESULT_START_FAILED;
    uint32_t mask = Tx_Lock();
    active_events = 0U;
    active = true;
    /* D-Cache 当前未启用；以后启用时仅 clean 此独占且按 cache line 对齐的缓冲。 */
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U)
        SCB_CleanDCache_by_Addr((uint32_t *)dma_data, (int32_t)((length + 31U) & ~31U));
    __DMB();
    HAL_StatusTypeDef started = huart1.hdmatx == NULL ? HAL_ERROR :
                               HAL_UART_Transmit_DMA(&huart1, dma_data, length);
    __set_PRIMASK(mask);
    TxResult_t result = TX_RESULT_START_FAILED;
    if (started == HAL_OK)
    {
        TickType_t begin = xTaskGetTickCount();
        uint32_t wire_ms = ((uint32_t)length * 10000U + huart1.Init.BaudRate - 1U) / huart1.Init.BaudRate;
        TickType_t budget = pdMS_TO_TICKS(wire_ms + TX_DMA_MARGIN_MS);
        for (;;)
        {
            uint32_t events = active_events;
            if (events & TX_NOTIFY_ERROR) { result = TX_RESULT_ERROR; break; }
            if (events & TX_NOTIFY_DONE) { result = TX_RESULT_COMPLETE; break; }
            TickType_t elapsed = xTaskGetTickCount() - begin;
            if (elapsed >= budget) { result = TX_RESULT_TIMEOUT; break; }
            (void)xTaskNotifyWait(0U, UINT32_MAX, &ignored, budget - elapsed);
        }
    }
    mask = Tx_Lock();
    active = false;
    statistics.last_hal_error = huart1.ErrorCode;
    __set_PRIMASK(mask);
    if (result != TX_RESULT_COMPLETE && !Tx_Stop())
    {
        mask = Tx_Lock();
        offline = true;
        statistics.recovery_failed++;
        __set_PRIMASK(mask);
    }
    return result;
}

void TxService_Run(void *argument)
{
    (void)argument;
    tx_task = xTaskGetCurrentTaskHandle();
    for (;;)
    {
        uint16_t slot;
        taskENTER_CRITICAL();
        bool protocol = xQueueReceive(protocol_ready, &slot, 0U) == pdPASS;
        bool found = protocol || xQueueReceive(log_ready, &slot, 0U) == pdPASS;
        taskEXIT_CRITICAL();
        if (!found)
        {
            uint32_t events;
            /* 不在等待入口清 pending；提交发生在检查为空与阻塞之间也不会丢唤醒。 */
            (void)xTaskNotifyWait(0U, UINT32_MAX, &events, portMAX_DELAY);
            continue;
        }
        TxMetadata_t meta = protocol ? protocol_meta[slot] : log_meta[slot];
        if (!offline) memcpy(dma_data, protocol ? protocol_data[slot] : log_data[slot], meta.length);
        uint32_t wait = HAL_GetTick() - meta.tick;
        uint32_t mask = Tx_Lock();
        uint32_t *maximum = protocol ? &statistics.protocol_max_queue_ms : &statistics.log_max_queue_ms;
        if (wait > *maximum) *maximum = wait;
        __set_PRIMASK(mask);
        TxResult_t result = offline ? TX_RESULT_OFFLINE : Tx_Send(meta.length);
        mask = Tx_Lock();
        statistics.last_result = result;
        if (result == TX_RESULT_COMPLETE)
        {
            if (protocol) { statistics.protocol_completed++; statistics.last_completed_id = meta.id; }
            else statistics.log_completed++;
        }
        else
        {
            statistics.send_failed++;
            if (protocol) statistics.last_failed_id = meta.id;
            if (result == TX_RESULT_START_FAILED) statistics.start_failed++;
            if (result == TX_RESULT_ERROR) statistics.errors++;
            if (result == TX_RESULT_TIMEOUT) statistics.timeouts++;
        }
        __set_PRIMASK(mask);
        (void)xQueueSend(protocol ? protocol_free : log_free, &slot, 0U);
        /* 已离线时仅清理有界待发队列，不再写 dma_data；队列空后无限阻塞。 */
    }
}
