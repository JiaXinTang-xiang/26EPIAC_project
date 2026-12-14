#ifndef CAR_RX_SERVICE_H
#define CAR_RX_SERVICE_H

#include <stdbool.h>
#include <stdint.h>

/* 数据与通知分离：通知只唤醒任务，字节和完整帧保存在各自缓冲区。 */
typedef enum
{
    RX_PORT_COMMAND = 0,
    RX_PORT_CAMERA,
    RX_PORT_MOTOR8,
    RX_PORT_MOTOR9,
    RX_PORT_COUNT
} RxPort_t;

#define RX_FRAME_PAYLOAD_CAPACITY 192U

/* 消息类别独立于线上的 type，未知二进制类型不能误当文本命令执行。 */
typedef enum
{
    RX_FRAME_PROTOCOL = 0,
    RX_FRAME_ASCII,
    RX_FRAME_COMMAND_ERROR
} RxFrameKind_t;

typedef struct
{
    uint32_t tick;
    uint32_t generation;
    uint16_t length;
    uint8_t type;
    uint8_t sequence;
    uint8_t kind;
    uint8_t payload[RX_FRAME_PAYLOAD_CAPACITY];
} RxFrame_t;

typedef struct
{
    uint32_t frames;
    uint32_t dropped_frames;
    uint32_t maximum_parse_delay_ms;
    uint32_t queue_high_water;
} RxPortStats_t;

/* 单写者 ISR、单读者 RxTask；溢出后丢弃不连续字节并重置解帧状态。 */
typedef struct
{
    uint8_t *bytes;
    uint32_t *ticks;
    uint32_t *generations;
    uint16_t capacity;
    volatile uint16_t head;
    volatile uint16_t tail;
    volatile bool overflow;
    volatile uint32_t dropped_bytes;
} RxStream_t;

void RxStream_Reset(RxStream_t *stream);
void RxStream_Push(RxStream_t *stream, uint8_t byte, uint32_t tick, uint32_t generation);
bool RxStream_Pop(RxStream_t *stream, uint8_t *byte, uint32_t *tick, uint32_t *generation);
bool RxStream_RecoverOverflow(RxStream_t *stream);
bool RxStream_HasData(const RxStream_t *stream);

bool RxService_Init(void);
bool RxService_Start(void);
bool RxService_IsStarted(void);
void RxService_Probe(void);  // 低频健康探测，只唤醒任务，不伪造接收数据
void RxService_NotifyFromISR(RxPort_t port);
void RxService_Notify(RxPort_t port);
bool RxService_PostFrame(RxPort_t port, const RxFrame_t *frame);
bool RxService_TakeFrame(RxPort_t port, RxFrame_t *frame);
bool RxService_TakeOverflow(RxPort_t port);
void RxService_GetStats(RxPort_t port, RxPortStats_t *stats);

#endif
