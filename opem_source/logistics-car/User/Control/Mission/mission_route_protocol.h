#ifndef MISSION_ROUTE_PROTOCOL_H
#define MISSION_ROUTE_PROTOCOL_H

#include "mission_route.h"
#include "mission_trajectory.h"

#include <stdbool.h>
#include <stdint.h>

#define MISSION_ROUTE_PROTOCOL_MSG_BEGIN          0x30U
#define MISSION_ROUTE_PROTOCOL_MSG_CHUNK          0x31U
#define MISSION_ROUTE_PROTOCOL_MSG_COMMIT         0x32U
#define MISSION_ROUTE_PROTOCOL_MSG_START          0x33U
#define MISSION_ROUTE_PROTOCOL_MSG_CANCEL         0x34U
#define MISSION_ROUTE_PROTOCOL_MSG_STATUS_REQUEST 0x35U
#define MISSION_ROUTE_PROTOCOL_MSG_ACK            0x36U
#define MISSION_ROUTE_PROTOCOL_MSG_NACK           0x37U
#define MISSION_ROUTE_PROTOCOL_MSG_STATUS         0x38U

/* 轨迹流沿用 AA 55 二进制帧；固定值属于协议，不是调参项。 */
#define MISSION_TRAJECTORY_PROTOCOL_MSG_BEGIN          0x39U
#define MISSION_TRAJECTORY_PROTOCOL_MSG_CHUNK          0x3AU
#define MISSION_TRAJECTORY_PROTOCOL_MSG_COMMIT         0x3BU
#define MISSION_TRAJECTORY_PROTOCOL_MSG_START          0x3CU
#define MISSION_TRAJECTORY_PROTOCOL_MSG_CANCEL         0x3DU
#define MISSION_TRAJECTORY_PROTOCOL_MSG_STATUS_REQUEST 0x3EU
#define MISSION_TRAJECTORY_PROTOCOL_MSG_ACK            0x3FU
#define MISSION_TRAJECTORY_PROTOCOL_MSG_STATUS         0x40U
#define MISSION_TRAJECTORY_PROTOCOL_VERSION            1U
#define MISSION_TRAJECTORY_PROTOCOL_MAX_PAYLOAD        MISSION_ROUTE_PROTOCOL_MAX_PAYLOAD

#define MISSION_ROUTE_PROTOCOL_VERSION             1U
#define MISSION_ROUTE_PROTOCOL_PIVOT_VERSION       4U       // 通用圆角BEGIN版本；拒绝旧v2/v3圆角语义
#define MISSION_ROUTE_PROTOCOL_ENTRY_VERSION       5U       // 入口移动旋转BEGIN版本，显式新增长度，不重新解释旧0x40
#define MISSION_ROUTE_PROTOCOL_ENTRY_WIRE_SIZE    28U       // 前24字节不变，追加入口长度u16mm和保留u16=0
#define MISSION_ROUTE_PROTOCOL_MAX_PAYLOAD         192U
#define MISSION_ROUTE_PROTOCOL_WAYPOINT_WIRE_SIZE 20U
#define MISSION_ROUTE_PROTOCOL_CORNER_WIRE_SIZE   24U      // v4保留前20字节，追加半径u16mm和CCW转角i16cdeg
/*============================== STATUS 固定协议字段：不是动作调参项 ==============================*/
/* 保留原 0..70 字节，在末尾追加独立版本的区域诊断。
 * 维护入口见 Others/文档/下位机开发与维护准则.txt；线格式以 RouteProtocol_SendStatus 为准。 */
#define MISSION_ROUTE_STATUS_DIAGNOSTIC_VERSION    1U       // byte20：原路线诊断版本保持不变
#define MISSION_ROUTE_STATUS_AREA_VERSION          1U       // byte71：区域诊断扩展版本
#define MISSION_ROUTE_STATUS_PAYLOAD_SIZE          137U     // 完整状态负载长度，单位 byte

typedef bool (*MissionRouteProtocol_SendFrameFn)(uint8_t message_type,
                                                 const uint8_t *payload,
                                                 uint16_t payload_length);

void MissionRouteProtocol_Init(MissionRouteProtocol_SendFrameFn send_frame);
/* 丢弃接收错误导致的未完整帧；保留上传事务、已提交路线及轨迹运行状态。 */
void MissionRouteProtocol_ResetRx(void);
/* Returns true while the byte belongs to a binary route frame. */
bool MissionRouteProtocol_ProcessByte(uint8_t byte, uint32_t receive_tick);
bool MissionRouteProtocol_RxIsPartial(void);
void MissionRouteProtocol_ApplyFrame(uint8_t type, const uint8_t *payload, uint16_t length);

#endif
