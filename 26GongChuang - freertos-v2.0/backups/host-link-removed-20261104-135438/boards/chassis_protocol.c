#include "chassis_protocol.h"
#include <string.h>

/* 逐位计算CCITT-FALSE，协议帧很短，无需额外CRC查表占用。 */
uint16_t ChassisProtocol_CRC(const uint8_t *data, size_t length)
{
    uint16_t crc=0xFFFFU;
    size_t i;
    unsigned bit;
    for(i=0;i<length;i++) {
        crc^=(uint16_t)data[i]<<8;
        for(bit=0;bit<8;bit++) crc=(uint16_t)((crc&0x8000U)?((uint32_t)crc<<1)^0x1021U:(uint32_t)crc<<1);
    }
    return crc;
}
/* 从字节数组读取小端整数，不依赖CPU未对齐访问。 */
uint16_t ChassisProtocol_ReadU16(const uint8_t *p)
{ return (uint16_t)((uint16_t)p[0] | (uint16_t)p[1]<<8); }
uint32_t ChassisProtocol_ReadU32(const uint8_t *p)
{ return (uint32_t)p[0] | (uint32_t)p[1]<<8 | (uint32_t)p[2]<<16 | (uint32_t)p[3]<<24; }
/* 逐字段写入小端整数；有符号数由调用方转换成对应无符号补码。 */
void ChassisProtocol_WriteU16(uint8_t *p, uint16_t value)
{ p[0]=(uint8_t)value; p[1]=(uint8_t)(value>>8); }
void ChassisProtocol_WriteU32(uint8_t *p, uint32_t value)
{
    p[0]=(uint8_t)value; p[1]=(uint8_t)(value>>8);
    p[2]=(uint8_t)(value>>16); p[3]=(uint8_t)(value>>24);
}
/* 清空当前半包；不修改任何底盘状态。 */
void ChassisProtocol_Init(ChassisParser *parser)
{ parser->used=0U; }

/* 去掉已消费/非法前缀，保留后面的潜在完整帧。 */
static void Discard(ChassisParser *parser, uint16_t count)
{
    parser->used=(uint16_t)(parser->used-count);
    memmove(parser->bytes,parser->bytes+count,parser->used);
}
/* 上层每Push一个字节就尝试Next，缓冲最多保存一个最大长度帧。 */
void ChassisProtocol_Push(ChassisParser *parser, uint8_t byte)
{
    if(parser->used==CHASSIS_PROTOCOL_MAX_FRAME) Discard(parser,1U);
    parser->bytes[parser->used++]=byte;
}
/* 版本、序号、长度和CRC均正确才产出帧；损坏帧不会进入业务层。 */
int ChassisProtocol_Next(ChassisParser *parser, ChassisFrame *frame)
{
    uint8_t *p=parser->bytes;
    uint16_t length,total;
    while(parser->used>=2U) {
        if(p[0]!=0xA5U || p[1]!=0x5AU) { Discard(parser,1U); continue; }
        if(parser->used<13U) return 0;
        length=ChassisProtocol_ReadU16(p+11);
        if(p[2]!=1U || ChassisProtocol_ReadU16(p+4)==0U || length>CHASSIS_PROTOCOL_MAX_PAYLOAD) {
            Discard(parser,1U); continue;
        }
        total=(uint16_t)(15U+length);
        if(parser->used<total) return 0;
        if(ChassisProtocol_CRC(p+2,total-4U)!=ChassisProtocol_ReadU16(p+total-2U)) {
            Discard(parser,1U); continue;
        }
        frame->command=p[3]; frame->seq=ChassisProtocol_ReadU16(p+4);
        frame->run_id=ChassisProtocol_ReadU32(p+6); frame->station=p[10];
        frame->length=length; memcpy(frame->payload,p+13,length);
        Discard(parser,total);
        return 1;
    }
    return 0;
}
/* 回包与请求使用同一格式；CRC本身也按小端写入。 */
uint16_t ChassisProtocol_Encode(const ChassisFrame *frame, uint8_t *out, size_t capacity)
{
    uint16_t total;
    if(frame==NULL || out==NULL || frame->seq==0U || frame->length>CHASSIS_PROTOCOL_MAX_PAYLOAD) return 0;
    total=(uint16_t)(15U+frame->length);
    if(capacity<total) return 0;
    out[0]=0xA5U; out[1]=0x5AU; out[2]=1U; out[3]=frame->command;
    ChassisProtocol_WriteU16(out+4,frame->seq); ChassisProtocol_WriteU32(out+6,frame->run_id);
    out[10]=frame->station; ChassisProtocol_WriteU16(out+11,frame->length);
    memcpy(out+13,frame->payload,frame->length);
    ChassisProtocol_WriteU16(out+total-2U,ChassisProtocol_CRC(out+2,total-4U));
    return total;
}
