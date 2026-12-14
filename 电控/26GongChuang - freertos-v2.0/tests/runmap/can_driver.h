#ifndef RUNMAP_HOST_CAN_H
#define RUNMAP_HOST_CAN_H
#include "main.h"
typedef struct { uint32_t id; uint8_t is_extended, is_remote, dlc, data[8]; } CAN_Message_t;
typedef struct { CAN_RxHeaderTypeDef Header; uint8_t Data[8]; } Struct_CAN_Rx_Buffer;
#define CAN_ID_EXT 4U
#define CAN_RTR_REMOTE 2U
HAL_StatusTypeDef CAN_Driver_SendExtendedData(uint32_t id, const uint8_t *data,
                                             uint32_t len, uint32_t timeout);
#endif
