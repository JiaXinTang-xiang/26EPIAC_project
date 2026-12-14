#ifndef CAR_TX_CONFIG_H
#define CAR_TX_CONFIG_H

/*============================== USART1 统一异步发送 ==============================*/
#define TX_PROTOCOL_DEPTH       16U     // 协议独立槽数；含正在构造/发送的回复，不借给日志
#define TX_PROTOCOL_BYTES       2048U   // 单槽字节数；容纳整帧或一次多行只读查询
#define TX_LOG_DEPTH            8U      // 普通日志槽数；满时整行丢弃，不等待
#define TX_LOG_LINE_BYTES       512U    // 完整日志行上限，含 CR/LF；超长丢弃到下个 LF
#define TX_LOG_PRODUCERS        4U      // 可同时保留半行的任务数；现有主要生产者为 ControlTask
#define TX_DMA_MARGIN_MS        30U     // 理论线速之外的完成通知余量，单位 ms
#define TX_BOOT_TIMEOUT_MS      20U     // 调度器启动前同步日志单次上限，单位 ms

#endif
