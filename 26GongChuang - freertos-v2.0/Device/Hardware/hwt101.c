#include "hwt101.h"
#include <string.h>

static uint8_t HWT101_IsFrameType(uint8_t type)
{
    return type == 0x52U || type == 0x53U || type == 0x5FU;
}

/* 未收齐一帧时不因载荷中的0x55提前重启，避免把正常数据当成新帧头。 */
uint8_t HWT101_PushByte(HWT101Parser *parser, uint8_t byte)
{
    uint8_t sum = 0U;
    uint8_t i;

    if (parser == 0) return 0U;
    if (parser->used == 0U && byte != 0x55U) return 0U;

    parser->frame[parser->used++] = byte;
    if (parser->used == 2U && !HWT101_IsFrameType(byte))
    {
        /* 连续两个0x55时，第二个仍可作为下一帧头。 */
        parser->used = 0U;
        if (byte == 0x55U) parser->used = 1U;
        return 0U;
    }
    if (parser->used < 11U) return 0U;

    for (i = 0U; i < 10U; i++) sum = (uint8_t)(sum + parser->frame[i]);
    if (sum == parser->frame[10])
    {
        parser->used = 0U;
        parser->valid_frames++;
        return 1U;
    }

    parser->checksum_errors++;
    /* 损坏帧可能已经吞入下一帧的一部分，保留最早的候选头继续组帧。 */
    for (i = 1U; i < 11U; i++)
    {
        if (parser->frame[i] != 0x55U) continue;
        if (i < 10U && !HWT101_IsFrameType(parser->frame[i + 1U])) continue;
        parser->used = (uint8_t)(11U - i);
        memmove(parser->frame, parser->frame + i, parser->used);
        return 0U;
    }
    parser->used = 0U;
    return 0U;
}

/* 显式按16位有符号数解释，负角和负角速度不能按无符号数换算。 */
int16_t HWT101_ReadZ(const uint8_t frame[11])
{
    return (int16_t)((uint16_t)frame[6] | ((uint16_t)frame[7] << 8));
}
