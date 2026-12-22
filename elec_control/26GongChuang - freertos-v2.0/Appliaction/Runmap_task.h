#ifndef _RUNMAP_TASK_H
#define _RUNMAP_TASK_H

#include "bsp.h"
#include "chassis_config.h" // 通用调参入口；固定点坐标及两条动作表在Runmap_task.c
/* 只有Runmap任务发送运动指令，串口任务通过Request接口提交请求。 */
typedef enum {
    RUNMAP_READY = 0, RUNMAP_WAIT, RUNMAP_FORWARD,
    RUNMAP_PAUSE, RUNMAP_TURN, RUNMAP_STOPPED, RUNMAP_DONE, RUNMAP_SETTLE, RUNMAP_TURN_TRIM,
    RUNMAP_ARM_WAIT, RUNMAP_QR_WAIT
} RunmapState;

/* 平移阶段的只读诊断。反馈等待累计次数每次发车清零。 */
typedef enum {
    RUNMAP_DRIVE_NORMAL = 0, RUNMAP_DRIVE_ALIGN, RUNMAP_DRIVE_APPROACH, RUNMAP_DRIVE_FEEDBACK_WAIT
} RunmapDrivePhase;

typedef enum { RUNMAP_LONGITUDINAL = 0, RUNMAP_LATERAL } RunmapAxis;
/* 0沿用原起点2默认值；这里只选择路线，不新建第二个电机控制任务。 */
typedef enum { RUNMAP_ROUTE_START2 = 0, RUNMAP_ROUTE_START1 } RunmapRouteId;
/* 地图点保存车心坐标，单位mm，X向右、Y向上。粗加工停靠点按路线单独配置。 */
typedef enum {
    RUNMAP_POINT_START2 = 0, RUNMAP_POINT_START1,
    RUNMAP_POINT_EXIT2, RUNMAP_POINT_EXIT1, RUNMAP_POINT_QR,
    RUNMAP_POINT_NE, RUNMAP_POINT_RAW, RUNMAP_POINT_PROC,
    RUNMAP_POINT_CENTER, RUNMAP_POINT_BUF, RUNMAP_POINT_SW,
    RUNMAP_POINT_SE, RUNMAP_POINT_PROC_ROUTE2, RUNMAP_POINT_COUNT
} RunmapPointId;
typedef struct { float x_mm, y_mm; } RunmapPoint;
extern RunmapPoint runmap_points[RUNMAP_POINT_COUNT]; // 唯一坐标配置表；修改后重新编译下载

/* 一行引用一个固定点，随后停留/转弯；相邻行引用同一点表示原地动作。 */
typedef struct {
    RunmapAxis axis;       // 主行驶轴：前后/左右；前进后退符号由坐标差与计划朝向自动计算
    RunmapPointId point;  // runmap_points中的目标编号；不再填写或累计段距离
    float speed_rpm;      // 本段最大平移RPM，填写正数
    float turn_deg;       // 平移后据此更新计划航向并调用Motor_TurnTo；-90逆时针，+90顺时针，0不转
    uint32_t hold_ms;     // 测试停留，不代表机械或视觉动作已完成
    const char *label;    // 简短点位标记，供OLED显示
} RunmapLeg;
extern RunmapLeg runmap_route[]; // 起点2：车头朝下，倒车到扫码点，工位停留按固定右臂朝向配置
extern const uint16_t runmap_route_count;
extern RunmapLeg runmap_route_start1[]; // 起点1：车头朝下；同样满足固定右臂工位朝向，支持后退
extern const uint16_t runmap_route_start1_count;

typedef struct {
    RunmapState state;
    float target_mm, distance_mm;       // 相邻固定点间名义距离/沿本段路线方向的实时估算位移
    float final_mm, final_target_mm;    // 最近一次停车估算距离/对应目标
    float speed_rpm, target_yaw_deg;    // 当前有符号平移规划RPM/本段锁定航向；非实测速度
    uint32_t completed_legs;            // 本次地图已到点的路线段数，重新发车时清零
    uint8_t final_valid;
    uint16_t step_index;             // 当前地图段下标，从0开始
    RunmapAxis axis;                 // 当前平移方向，DF仍仅为本段估算距离
    RunmapRouteId route_id;          // 当前选择的路线；不是地图坐标或IMU角度
    uint16_t route_count;            // 当前路线动作数，不能固定使用原起点2数组长度
    float x_mm, y_mm, heading_deg;      // 融合估算车心X/Y/航向；地图右/上为正，车头朝上0度
    float goal_x_mm, goal_y_mm;         // 当前路线段绝对目标点；只用于底盘控制和本地OLED
    float last_turn_error_deg;          // 上一次确认完成的转弯角差，单位度
    float goal_heading_deg;             // 当前计划地图航向，单位度；与heading_deg同一坐标系
    RunmapDrivePhase drive_phase;
    uint32_t feedback_waits;            // 位置超龄导致的停轮次数，可在Watch查看
    uint8_t arm_coordinated;  // 串口发起的协作路线
    uint8_t arm_station;      // 当前或下一站的任务内序号，从1开始
    uint8_t arm_prepare;      // 低速进站阶段或已停稳到站
    uint8_t arm_stop_confirmed; // 停车后已观察到新的低速位姿样本
    uint8_t pose_valid;                 // 已建立起点且至少有一批有效四轮反馈
} RunmapStatus;

extern volatile uint32_t runmap_overrun_count;
/* 独立跑图接口供电脑回归使用。无参数时从起点2开始。 */
void Runmap_RequestStart(void);
void Runmap_RequestStartRoute(RunmapRouteId route_id);
/* 串口任务按屏幕选择提交路线。运动任务每20ms处理请求。
 * 返回1表示已排队，0表示尚未校准、底盘忙或路线编号无效。 */
uint8_t Runmap_RequestArmStart(RunmapRouteId route_id);
void Runmap_RequestArmFinish(void);
/* 收到当前任务的扫码放行后调用；只有在扫码点停车时才接受。 */
void Runmap_RequestQrFinish(void);
void Runmap_RequestStop(void);         // 串口STOP请求停车，优先于开始
/* 台架一次低速点动，方向1~6为前、后、左、右、逆时针、顺时针。
 * ticks 单位40ms。例如 Runmap_RequestNudge(id, 1, 4) 前移一个视觉采样步。
 * 状态 0运行、1已停、2拒绝、3故障、4停止；Runmap_Update 独占轮速。 */
void Runmap_RequestNudge(uint32_t id, uint8_t direction, uint8_t ticks);
void Runmap_StopNudge(uint32_t id);
/* 连续对车速度，前/左/逆时针为正，单位为各轴短步最大轮速的百分比。
 * station=0 在台架空闲时启动；非零须匹配正式停车工位。
 * 例：Runmap_StartDrive(42, 2) 后刷新 Runmap_SetDriveSpeed(42, 50, 0, 0)。 */
void Runmap_StartDrive(uint32_t id, uint8_t station);
void Runmap_SetDriveSpeed(uint8_t token, int8_t forward, int8_t left, int8_t ccw);
void Runmap_FinishDrive(uint32_t id);
uint32_t Runmap_NudgeStatus(uint8_t *result);
uint8_t Runmap_CanNudge(void);
void Runmap_Update(void);              // 按RUNMAP_CONTROL_PERIOD_MS周期调用，流程只在这里编排
void Runmap_GetStatus(RunmapStatus *status); // OLED/Watch只读，不参与控制
/* 调用示例：串口任务收到路线1请求后调用Runmap_RequestArmStart(RUNMAP_ROUTE_START1)。
 * 唯一运动任务每20ms调用Runmap_Update()，到站目标来自动作表point。
 * 发车时建立目标坐标快照，行驶中编辑Watch不会移动当前路线目标。
 * 坐标配置只决定几何目标；调整后仍须检查通道、进出方向和转弯车体包络。 */
void Runmap_task(void *pvParameters);
#if ROSE_DEBUG_OLED
void Runmap_OLED_Render(void);         // 仅由唯一OLED任务调用
#endif
	
#endif  // _RUNMAP_TASK_H
