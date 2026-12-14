#ifndef MISSION_ROUTE_H
#define MISSION_ROUTE_H

#include <stdbool.h>
#include <stdint.h>

#define MISSION_ROUTE_MAX_WAYPOINTS 128U
#define MISSION_ROUTE_FLAG_PASS_THROUGH 0x01U
#define MISSION_ROUTE_FLAG_APPROACH     0x02U
#define MISSION_ROUTE_FLAG_STOP_ACTION  0x04U
#define MISSION_ROUTE_FLAG_REVERSE      0x08U
#define MISSION_ROUTE_FLAG_TURN_IN_PLACE 0x10U
#define MISSION_ROUTE_FLAG_IGNORE_YAW   0x20U
#define MISSION_ROUTE_FLAG_TURN_HANDOFF 0x40U  /* 兼容旧路线标志；正式路线会在下发时清除 */
#define MISSION_ROUTE_FLAG_ENTRY_ROTATE 0x40U  /* 仅BEGIN v5：沿直线移动并旋转到工作航向；旧版本保留原兼容语义 */
#define MISSION_ROUTE_FLAG_PIVOT_BR_CW  0x80U  /* 协议v4通用连续圆角，兼容原标志名；半径/有符号转角由扩展字段指定 */

#define MISSION_ROUTE_ACTION_NONE          0U
#define MISSION_ROUTE_ACTION_SCAN_QR       1U
#define MISSION_ROUTE_ACTION_PICK_RAW      2U
#define MISSION_ROUTE_ACTION_PLACE_ROUGH   3U
#define MISSION_ROUTE_ACTION_PLACE_STORAGE 4U
#define MISSION_ROUTE_ACTION_FINISH        5U

typedef enum
{
    MISSION_ROUTE_STATE_IDLE = 0U,
    MISSION_ROUTE_STATE_ACTIVE,
    MISSION_ROUTE_STATE_DONE,
    MISSION_ROUTE_STATE_ERROR
} MissionRoute_State_t;

typedef enum
{
    MISSION_ROUTE_NAV_IDLE = 0U,
    MISSION_ROUTE_NAV_ACTIVE,
    MISSION_ROUTE_NAV_DONE,
    MISSION_ROUTE_NAV_FAULT
} MissionRoute_NavigationStatus_t;

typedef enum
{
    MISSION_ROUTE_ACTION_IDLE = 0U,
    MISSION_ROUTE_ACTION_ACTIVE = 1U,
    MISSION_ROUTE_ACTION_HANDOFF_READY = 4U,
    MISSION_ROUTE_ACTION_DONE = 2U,
    MISSION_ROUTE_ACTION_FAULT = 3U
} MissionRoute_ActionStatus_t;

typedef enum
{
    MISSION_ROUTE_ERROR_NONE = 0U,
    MISSION_ROUTE_ERROR_NAV_START_FAILED,
    MISSION_ROUTE_ERROR_NAV_FAILED,
    MISSION_ROUTE_ERROR_ACTION_UNAVAILABLE,
    MISSION_ROUTE_ERROR_ACTION_START_FAILED,
    MISSION_ROUTE_ERROR_ACTION_FAILED,
    MISSION_ROUTE_ERROR_ACTION_INVALID_STATE
} MissionRoute_Error_t;

/* Diagnostic-only notification before cancellation clears subsystem state. */
typedef void (*MissionRoute_ErrorCallbackFn)(MissionRoute_Error_t error,
                                            uint8_t waypoint_index);

typedef struct
{
    float x_mm;
    float y_mm;
    float yaw_deg;
    uint32_t timeout_ms;
    uint8_t action;
    uint16_t acceptance_mm;
    uint8_t flags;
    uint8_t action_arg;
    uint8_t stage_id;
    float corner_radius_mm;   // v4圆角半径，单位mm；普通点必须为0，不属于全局调参
    float corner_sweep_deg;   // v4有符号90度转角，世界CCW为正；倒车另由REVERSE表达
    float entry_length_mm;    // v5入口移动旋转长度，单位mm；普通点和切线圆角必须为0
} MissionRoute_Waypoint_t;

typedef bool (*MissionRoute_StartNavigationFn)(float x_mm,
                                               float y_mm,
                                               float yaw_deg,
                                               uint32_t timeout_ms,
                                               uint16_t acceptance_mm,
                                               uint8_t flags);
typedef MissionRoute_NavigationStatus_t
    (*MissionRoute_GetNavigationStatusFn)(void);
typedef void (*MissionRoute_CancelNavigationFn)(void);

typedef bool (*MissionRoute_StartActionFn)(const MissionRoute_Waypoint_t *waypoint);
typedef MissionRoute_ActionStatus_t (*MissionRoute_GetActionStatusFn)(void);
typedef void (*MissionRoute_CancelActionFn)(void);

typedef struct
{
    MissionRoute_StartNavigationFn start_navigation;
    MissionRoute_GetNavigationStatusFn get_navigation_status;
    MissionRoute_CancelNavigationFn cancel_navigation;
} MissionRoute_Callbacks_t;

typedef struct
{
    MissionRoute_StartActionFn start_action;
    MissionRoute_GetActionStatusFn get_action_status;
    MissionRoute_CancelActionFn cancel_action;
    void (*grant_chassis_control)(void);
} MissionRoute_ActionCallbacks_t;

typedef struct
{
    MissionRoute_Waypoint_t waypoints[MISSION_ROUTE_MAX_WAYPOINTS];
    MissionRoute_Callbacks_t callbacks;
    MissionRoute_ActionCallbacks_t action_callbacks;
    MissionRoute_ErrorCallbackFn on_error;
    MissionRoute_Error_t last_error;
    MissionRoute_State_t state;
    uint8_t waypoint_count;
    uint8_t waypoint_index;
    uint8_t navigation_started;
    uint16_t start_retry_count;
    uint8_t action_started;
    uint8_t action_only_started; /* 原料视觉逼近接管底盘时，动作已启动但没有固定导航目标 */
    uint8_t action_handoff_pending; /* 动作已交接底盘但区域收尾仍在后台；持续监视故障 */
    uint16_t action_retry_count;
    uint8_t loaded;
} MissionRoute_t;

void MissionRoute_Init(MissionRoute_t *route);
bool MissionRoute_SetCallbacks(MissionRoute_t *route,
                               const MissionRoute_Callbacks_t *callbacks);
bool MissionRoute_SetActionCallbacks(
    MissionRoute_t *route,
    const MissionRoute_ActionCallbacks_t *callbacks);
void MissionRoute_SetErrorCallback(MissionRoute_t *route,
                                   MissionRoute_ErrorCallbackFn callback);
bool MissionRoute_BindFieldNavigation(MissionRoute_t *route);
bool MissionRoute_Load(MissionRoute_t *route,
                       const MissionRoute_Waypoint_t *waypoints,
                       uint8_t waypoint_count);
bool MissionRoute_Start(MissionRoute_t *route);
void MissionRoute_Process(MissionRoute_t *route);
void MissionRoute_Cancel(MissionRoute_t *route);
MissionRoute_State_t MissionRoute_GetState(const MissionRoute_t *route);
bool MissionRoute_GetCurrent(const MissionRoute_t *route,
                             MissionRoute_Waypoint_t *waypoint);
/* 路线层生成的只读导航约束，不改变上传航点或推进路线。 */
typedef struct
{
    float direction_x;            // 名义当前航段的世界坐标 X 单位分量；零长度时为 0
    float direction_y;            // 名义当前航段的世界坐标 Y 单位分量；首点采用实际起点
    float continuation_mm;        // 当前点之后可贯通的同向直线长度，单位 mm
    uint16_t turn_acceptance_mm;  // 同坐标转向前需满足的径向容差，单位 mm；0 表示普通目标
    float entry_speed_mm_s;      // 连续入口/圆角后合流的非零交接末速，单位 mm/s；不跨停车、转向或业务边界
    bool corner_merge;           // 仅圆角后的短合流使用专用方向/横偏门槛，普通入弯前瞻不放宽走廊
} MissionRoute_NavigationProfile_t;

/* 使用相邻航点判断名义直线，实际起点只用于横向偏差/越界保护；首点无前一
 * 航点时使用实际起点。无效输入返回 false，查询不消费事件或启动动作。 */
bool MissionRoute_GetNavigationProfile(const MissionRoute_t *route,
                                       float from_x_mm, float from_y_mm,
                                       MissionRoute_NavigationProfile_t *profile);
/* 兼容距离查询；由上方统一约束查询计算，动作/转向/折线/航向变化结束前瞻。 */
float MissionRoute_GetStraightContinuation(const MissionRoute_t *route,
                                           float from_x_mm, float from_y_mm);
uint8_t MissionRoute_GetCurrentIndex(const MissionRoute_t *route);

#endif
