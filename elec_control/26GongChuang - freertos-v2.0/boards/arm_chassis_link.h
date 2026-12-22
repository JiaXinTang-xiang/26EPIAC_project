#ifndef ARM_CHASSIS_LINK_H
#define ARM_CHASSIS_LINK_H

#include "usart.h"

/* 两板共用固定帧：A5 5A、类型、32位任务号（低字节先）、工位序号、CRC16。
 * CRC-16/CCITT-FALSE 覆盖类型、任务号及工位序号，校验值低字节先。
 * LINK_START沿用路线2，LINK_START_ROUTE1单独发起路线1。
 * 扫码报文使用工位0，六个作业工位仍按1～6编号。 */
enum {
    LINK_IDLE = 1, LINK_START, LINK_ACTIVE, LINK_PREPARE, LINK_PARKED,
    LINK_PREGRASP_READY, LINK_TRAVEL_READY, LINK_DONE, LINK_STOP,
    LINK_STOPPED, LINK_ARM_FAULT, LINK_NOT_READY, LINK_START_ROUTE1,
    LINK_QR_WAIT, LINK_QR_READY, LINK_IMU_SPAN,
    LINK_SETUP_STILL, LINK_SETUP_READY, LINK_SETUP_MOVE, LINK_SETUP_STOP, LINK_SETUP_STATUS,
    LINK_DRIVE_START, LINK_DRIVE_SPEED, LINK_DRIVE_FINISH
};

/* 底盘发ID=0的IDLE/NOT_READY时，工位字节携带IMU上电状态。旧固件发0。 */
enum {
    LINK_IMU_UNREPORTED, LINK_IMU_WAIT, LINK_IMU_CAL, LINK_IMU_CHECK,
    LINK_IMU_OK, LINK_IMU_ERR, LINK_IMU_WAIT_ARM
};
/* LINK_IMU_SPAN仅用于空闲校准显示，32位字段为峰峰值（千分之一度），工位字段为IMU状态。 */
#define LINK_IMU_SPAN_MAX_MDEG 360000U
#define LINK_FRAME_SIZE 10U
#define LINK_RX_SIZE 128U
#define LINK_PERIOD_MS 200U
#define LINK_FRESH_MS 1200U  /* 两板就绪心跳有效时长，单位毫秒。 */

typedef struct {
    uint8_t bytes[LINK_RX_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
} LinkRx;

typedef struct {
    uint8_t bytes[LINK_FRAME_SIZE];
    uint8_t size;
} LinkDecoder;

/* ISR只搬字节，任务消费；满时丢弃新数据，下一帧重新同步。 */
static inline void Link_Push(LinkRx *rx, const uint8_t *data, uint16_t size)
{
    while (size-- != 0U)
    {
        uint16_t next = (rx->head + 1U) % LINK_RX_SIZE;
        if (next == rx->tail) return;
        rx->bytes[rx->head] = *data++;
        __DMB();
        rx->head = next;
    }
}

static inline uint8_t Link_Pop(LinkRx *rx, uint8_t *byte)
{
    if (rx->head == rx->tail) return 0U;
    __DMB();
    *byte = rx->bytes[rx->tail];
    __DMB();
    rx->tail = (rx->tail + 1U) % LINK_RX_SIZE;
    return 1U;
}

static inline uint16_t Link_Crc(const uint8_t *bytes)
{
    uint16_t crc = 0xFFFFU;
    for (uint8_t i = 0U; i < 6U; ++i)
    {
        crc ^= (uint16_t)bytes[i] << 8;
        for (uint8_t bit = 0U; bit < 8U; ++bit)
        {
            if (crc & 0x8000U) crc = (uint16_t)((crc << 1) ^ 0x1021U);
            else crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static inline uint8_t Link_Decode(LinkDecoder *decoder, uint8_t byte,
                                  uint8_t *type, uint32_t *id, uint8_t *station)
{
    uint8_t *frame = decoder->bytes;
    if (decoder->size == 0U && byte != 0xA5U) return 0U;
    if (decoder->size == 1U && byte != 0x5AU)
    {
        decoder->size = byte == 0xA5U;
        return 0U;
    }
    frame[decoder->size++] = byte;
    if (decoder->size < LINK_FRAME_SIZE) return 0U;
    decoder->size = 0U;
    if (Link_Crc(&frame[2]) != ((uint16_t)frame[8] | ((uint16_t)frame[9] << 8)))
        return 0U;
    *type = frame[2];
    *station = frame[7];
    *id = (uint32_t)frame[3] | ((uint32_t)frame[4] << 8) |
          ((uint32_t)frame[5] << 16) | ((uint32_t)frame[6] << 24);
    return 1U;
}

/* 任务侧串行发送。115200下每帧不足1ms，发送失败由下一周期补发状态。 */
static inline void Link_Send(UART_HandleTypeDef *port, uint8_t type, uint32_t id, uint8_t station)
{
    uint8_t frame[LINK_FRAME_SIZE] = {0xA5U, 0x5AU, type, (uint8_t)id,
                                    (uint8_t)(id >> 8), (uint8_t)(id >> 16),
                                    (uint8_t)(id >> 24), station};
    uint16_t crc = Link_Crc(&frame[2]);
    frame[8] = (uint8_t)crc;
    frame[9] = (uint8_t)(crc >> 8);
    (void)HAL_UART_Transmit(port, frame, sizeof(frame), 3U);
}
#endif
