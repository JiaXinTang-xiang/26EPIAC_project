#ifndef HWT101_H
#define HWT101_H

#include <stdint.h>

/* HWT101串口帧固定11字节；帧头、类型、8字节数据和校验和。 */
typedef struct {
    uint8_t frame[11];
    uint8_t used;
    uint32_t valid_frames;
    uint32_t checksum_errors;
} HWT101Parser;

/* 解析器初始清零；同一个实例只由一个接收入口使用。
 * 每收到一个字节调用一次，返回1表示frame内是一帧已校验的0x52、0x53或0x5F。
 * 支持DMA分包、粘包、丢字节后的重新找帧；不操作串口、RTOS或电机。
 * 示例：if (HWT101_PushByte(&parser, byte)) { 复制parser.frame供任务解码; }
 */
uint8_t HWT101_PushByte(HWT101Parser *parser, uint8_t byte);

/* 已校验帧的第6/7字节为该实物协议的Yaw或校准后Wz，低字节在前。
 * 返回有符号原始数；角度乘180/32768，角速度乘2000/32768。
 * 该布局已与接入前板上收到的HWT101实际帧核对，不能只按通用帧头猜类型。
 */
int16_t HWT101_ReadZ(const uint8_t frame[11]);

#endif
