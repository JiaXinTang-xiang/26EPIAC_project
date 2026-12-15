#ifndef CHASSIS_PROTOCOL_H
#define CHASSIS_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>

/* 与树莓派protocol.py共用的V1帧常量；纯C组帧器，不操作HAL、任务或电机。 */
#define CHASSIS_PROTOCOL_MAX_PAYLOAD 128U
#define CHASSIS_PROTOCOL_MAX_FRAME   (15U + CHASSIS_PROTOCOL_MAX_PAYLOAD)

enum {
    CHASSIS_PING=0x01, CHASSIS_GET_STATUS=0x02, CHASSIS_STOP=0x03, CHASSIS_RELEASE=0x04,
    CHASSIS_STATION_MOVE=0x05, CHASSIS_STATION_RETURN=0x06,
    CHASSIS_STATION_SEARCH=0x07, CHASSIS_STATION_HOLD=0x08,
    CHASSIS_PONG=0x81, CHASSIS_STATUS=0x82, CHASSIS_ACK=0x83,
    CHASSIS_DONE=0x84, CHASSIS_NACK=0x85, CHASSIS_ARRIVED=0x86
};
enum { CHASSIS_OK=0, CHASSIS_BAD_LENGTH=1, CHASSIS_UNSUPPORTED=2, CHASSIS_BUSY=3,
       CHASSIS_WRONG_CONTEXT=4, CHASSIS_BAD_VALUE=5, CHASSIS_CANCELLED=8 };

typedef struct {
    uint8_t command, station;
    uint16_t seq, length;
    uint32_t run_id;
    uint8_t payload[CHASSIS_PROTOCOL_MAX_PAYLOAD];
} ChassisFrame;
typedef struct {
    uint8_t bytes[CHASSIS_PROTOCOL_MAX_FRAME];
    uint16_t used;
} ChassisParser;

/* CRC覆盖version至payload，初值FFFF、多项式1021、不反射；123456789应得29B1。 */
uint16_t ChassisProtocol_CRC(const uint8_t *data, size_t length);
/* 小端字段读写；不通过强转结构体解析，避免对齐、padding及端序问题。 */
uint16_t ChassisProtocol_ReadU16(const uint8_t *p);
uint32_t ChassisProtocol_ReadU32(const uint8_t *p);
void ChassisProtocol_WriteU16(uint8_t *p, uint16_t value);
void ChassisProtocol_WriteU32(uint8_t *p, uint32_t value);
/* 初始化后逐字节Push、反复Next取帧；支持半包/粘包，CRC错误从下一字节重新找帧头。
 * 示例：Push(&parser, byte); while (Next(&parser, &frame)) { 处理frame; }
 * 接收溢出时重新Init；不使用残帧倒计时。 */
void ChassisProtocol_Init(ChassisParser *parser);
void ChassisProtocol_Push(ChassisParser *parser, uint8_t byte);
int ChassisProtocol_Next(ChassisParser *parser, ChassisFrame *frame);
/* 输出完整帧，返回实际字节数；参数/容量无效返回0，out至少应有MAX_FRAME字节。 */
uint16_t ChassisProtocol_Encode(const ChassisFrame *frame, uint8_t *out, size_t capacity);

#endif
