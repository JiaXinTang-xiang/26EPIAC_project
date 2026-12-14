#ifndef HEADING_HOST_CAN_H
#define HEADING_HOST_CAN_H
#include <stdint.h>
/* 电脑测试替身，不加入Keil工程。 */
typedef struct { uint32_t id; uint8_t is_extended, is_remote, dlc, data[8]; } CAN_Message_t;
typedef struct {
    struct { uint32_t IDE, ExtId, StdId, DLC, RTR; } Header;
    uint8_t Data[8];
} Struct_CAN_Rx_Buffer;
#define CAN_ID_EXT 4U
#define CAN_RTR_REMOTE 2U
#endif
