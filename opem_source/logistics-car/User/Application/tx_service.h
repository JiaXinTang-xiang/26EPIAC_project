#ifndef CAR_TX_SERVICE_H
#define CAR_TX_SERVICE_H

#include <stdbool.h>
#include <stdint.h>
#include "usart.h"

typedef enum
{
    TX_SUBMIT_ACCEPTED = 0,
    TX_SUBMIT_INVALID,
    TX_SUBMIT_TOO_LONG,
    TX_SUBMIT_FULL,
    TX_SUBMIT_UNAVAILABLE
} TxSubmitResult_t;

typedef enum
{
    TX_RESULT_NONE = 0,
    TX_RESULT_COMPLETE,
    TX_RESULT_START_FAILED,
    TX_RESULT_ERROR,
    TX_RESULT_TIMEOUT,
    TX_RESULT_OFFLINE
} TxResult_t;

typedef struct
{
    uint32_t protocol_peak, log_peak, log_dropped, log_bytes_dropped;
    uint32_t protocol_submit_failed, log_oversize, log_context_rejected;
    uint32_t protocol_completed, log_completed, send_failed;
    uint32_t start_failed, errors, timeouts, recovery_failed;
    uint32_t protocol_max_queue_ms, log_max_queue_ms;
    uint32_t boot_completed, boot_failed, last_completed_id, last_failed_id;
    uint32_t last_result, last_hal_error, last_dma_error, online;
} TxServiceStats_t;

/* 外设初始化成功后允许有限启动期同步日志；Init 后永久关闭此回退。 */
void TxService_BootReady(void);
bool TxService_Init(void);
void TxService_Run(void *argument);

/* 仅任务上下文，立即复制；ACCEPTED 只表示入队，不代表 UART 完成或对端确认。
 * ticket 可为 NULL；快照仅保留最近完成/失败编号，并非完整消息历史。 */
TxSubmitResult_t TxService_SubmitProtocol(const void *data, uint16_t length, uint32_t *ticket);
/* 单个控制任务查询批次：先预留一个协议槽，Append 不发送，End 原子提交含 OK/ERR 的结果。 */
TxSubmitResult_t TxService_ReplyBegin(void);
int TxService_ReplyPrintf(const char *format, ...);
TxSubmitResult_t TxService_ReplyEnd(bool success);
bool TxService_PrintStats(void);

/* printf/_write 兼容入口，按调用任务聚合完整 LF 行；丢弃时返回 -1 并统计。 */
int TxService_WriteLog(const char *data, int length);
void TxService_GetStats(TxServiceStats_t *stats);
/* 中断入口：只记录和通知；TX DMA IRQ 在 HAL 分发前安装方向专用错误回调。 */
void TxService_TxCompleteFromISR(void);
void TxService_DmaErrorFromISR(DMA_HandleTypeDef *dma);

#endif
