/**
 * @file Runmap_task.c
 * @brief 串口屏选择起点1或起点2，两条路线均经过两批工位后回到所选起点。
 * @note 四轮位置与HWT101航向融合成地图X/Y；梯形规划按地图目标点剩余距离运行。
 *       本文件只编排路线和下发电机指令；位姿与速度算法均放在Algorithm目录。
 */
#include "Runmap_task.h"
#include "Stepcontrol_task.h"
#include "trapezoid_profile.h"
#include "chassis_odometry.h"
#include "imu_feedback.h"
#include <float.h>
#include <stdlib.h>
#include <string.h>

/* 固定地图坐标：左下角(0,0)，X向右、Y向上，单位mm，均表示车心。
 * 进出距离在发车时重算。原料和东北拐点共用Y，暂存和西南拐点共用X。
 * 原料和暂存点共用，粗加工按路线设点，两批在同一路线用同一点。HOME引用对应START。
 * 车头朝上0度、逆时针为正。右侧机械臂作业时，原料/粗加工/暂存的车头分别朝左/右/下。
 * 本表是预停靠坐标，不能补偿未知打滑；改点后须核对直线通道及原地转弯包络。
 */
RunmapPoint runmap_points[RUNMAP_POINT_COUNT] = {
    {2250,  150}, // RUNMAP_POINT_START2：车头朝下摆车；也是此路线HOME
    {2250, 2250}, // RUNMAP_POINT_START1：起点1，首次摆车朝下；也是此路线HOME
    {2130,  150}, // RUNMAP_POINT_EXIT2 ：右下出入区连接点
    {2130, 2250}, // RUNMAP_POINT_EXIT1 ：右上出入区连接点
    {2130, 1200}, // RUNMAP_POINT_QR    ：停靠点；也是起点1回程东侧拐点
    {2130, 2080}, // RUNMAP_POINT_NE    ：原料区东侧接近拐点，与原料同Y
    {1200, 2080}, // RUNMAP_POINT_RAW   ：原料预停靠点，两批共用
    {1200,  420}, // RUNMAP_POINT_PROC  ：路线1粗加工停靠点，与原料和中央路口同X
    {1200, 1200}, // RUNMAP_POINT_CENTER：中央十字路口，独立于各工位
    { 400, 1200}, // RUNMAP_POINT_BUF   ：暂存预停靠点，两批共用
    { 400,  350}, // RUNMAP_POINT_SW    ：起点2回程西南拐点，与暂存同X
    {2130,  350}, // RUNMAP_POINT_SE    ：起点2回程东南拐点
    {1200,  390}  // RUNMAP_POINT_PROC_ROUTE2：粗加工近边Y=150，加车体半宽140及右侧间距100
};

/* 两表字段：主行驶轴、固定目标点、最大基础RPM、到点停留后的转角、停留ms、OLED标记。
 * -90逆时针、+90顺时针；独立跑图的同点动作仍检查X/Y，超差时低速回到该点。
 * 首尾横移、中间前后直行和原地转弯。当前两条路线各有16次90度转弯。
 * 若改点后相邻目标不再处于同一条计划轴线上，须同时安排对齐拐点；本次未加入自动避障规划。
 */
/* 起点2：出发和结束均朝下。倒车到扫码点，保持相机作业朝向。 */
RunmapLeg runmap_route[] = {
    {RUNMAP_LATERAL, RUNMAP_POINT_EXIT2, 500,   0,  200, "EXIT"}, // 01 右移到(2130,150)，车头朝下
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_QR, 1000,   0, 3000U, "QR"}, // 02 倒车到扫码点，协作路线等扫码
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_NE, 1000,  90,  200, "NE"}, // 03 倒车到东北拐点，右转朝左
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_RAW, 1000, -90, 3000, "RAW1"}, // 04 前进到原料区，右臂朝上；停3秒后左转朝下
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_PROC_ROUTE2, 1000, -90,  200, "APRP"}, // 05 朝下前进到粗加工点，左转朝右
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_PROC_ROUTE2, 500,   0, 3000, "PROC1"}, // 06 车头朝右，右臂朝下，停3秒
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_PROC_ROUTE2, 500, -90,  200, "OUTP"}, // 07 粗加工1离站，原地左转朝上
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_CENTER, 1000,  90,    0, "CROSS"}, // 08 停稳后直接右转，转稳后接倒车
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_BUF, 1000,  90,  200, "TURNR"}, // 09 朝右后退到暂存点，右转朝下
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_BUF, 500,   0, 3000, "BUF1"}, // 10 车头朝下，右臂朝左，停3秒
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_BUF, 500,  90,  200, "TURNR"}, // 11 暂存1离站，原地右转朝左
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_CENTER, 1000, -90,  200, "CROSS"}, // 12 后退到(1200,1200)，车头朝左后逆时针转向下
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_RAW, 1000,  90,  200, "APRR"}, // 13 朝下后退到原料区，右转朝左
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_RAW, 500, -90, 3000, "RAW2"}, // 14 右臂朝上，停3秒后左转朝下
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_PROC_ROUTE2, 1000, -90,  200, "APRP"}, // 15 朝下前进到粗加工点，左转朝右
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_PROC_ROUTE2, 500,   0, 3000, "PROC2"}, // 16 车头朝右，右臂朝下，停3秒
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_PROC_ROUTE2, 1000, 90,  200, "OUTP"}, // 17 粗加工2离站，原地右转朝下
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_CENTER, 500, -90,  200, "CROSS"}, // 18 后退到(1200,1200)，车头朝下后逆时针转向右
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_BUF, 1000,  90,  200, "TURNR"}, // 19 朝右后退到暂存点，右转朝下
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_BUF, 500,   0, 3000, "BUF2"}, // 20 车头朝下，右臂朝左，停3秒
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_SW, 1000,  90,  200, "SW"}, // 21 朝下前进到西南拐点，右转朝左
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_SE, 1000, -90,  200, "SE"}, // 22 后退到东南拐点，车头朝左后逆时针转向下
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_EXIT2, 500,   0,  200, "PARK"}, // 23 前进到(2130,150)，车头朝下
    {RUNMAP_LATERAL, RUNMAP_POINT_START2, 500,   0,  200, "HOME"}, // 24 左移到(2250,150)，车头朝下
};
const uint16_t runmap_route_count = sizeof(runmap_route) / sizeof(runmap_route[0]);

/* 起点1：出发和结束均朝下；左转8次、右转8次。 */
RunmapLeg runmap_route_start1[] = {
    {RUNMAP_LATERAL, RUNMAP_POINT_EXIT1, 500,   0,  200, "EXIT"}, // 01 右移到(2130,2250)，车头朝下
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_QR, 1000,   0, 3000U, "QR"}, // 02 车头朝下；协作路线等扫码
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_NE, 1000,  90,  200, "NE"}, // 03 朝下后退到东北拐点，右转朝左
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_RAW, 1000, -90, 3000, "RAW1"}, // 04 前进到原料区，右臂朝上；停3秒后左转朝下
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_PROC, 1000, -90,  200, "APRP"}, // 05 朝下前进到粗加工点，左转朝右
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_PROC, 500, -90, 3000, "PROC1"}, // 06 右臂朝下，停3秒后左转朝上
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_CENTER, 1000,  90,  200, "CROSS"}, // 07 朝上前进到(1200,1200)，右转向右
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_BUF, 1000,  90,  200, "APRB"}, // 08 朝右后退到暂存点，右转朝下
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_BUF, 500,  90, 3000, "BUF1"}, // 09 右臂朝左，停3秒后右转朝左
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_CENTER, 1000, -90,  200, "CROSS"}, // 10 后退到(1200,1200)，车头朝左后逆时针转向下
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_RAW, 1000,  90,  200, "APRR"}, // 11 朝下后退到原料区，右转朝左
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_RAW, 500, -90, 3000, "RAW2"}, // 12 右臂朝上，停3秒后左转朝下
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_PROC, 1000, -90,  200, "APRP"}, // 13 朝下前进到粗加工点，左转朝右
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_PROC, 500,  90, 3000, "PROC2"}, // 14 右臂朝下，停3秒后右转朝下
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_CENTER, 1000, -90,  200, "CROSS"}, // 15 后退到(1200,1200)，车头朝下后逆时针转向右
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_BUF, 1000,  90,  200, "APRB"}, // 16 朝右后退到暂存点，右转朝下
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_BUF, 500, -90, 3000, "BUF2"}, // 17 右臂朝左，停3秒后左转朝右
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_QR, 1000,  90,  200, "EAST"}, // 18 前进到(2130,1200)，车头朝右后顺时针转向下
    {RUNMAP_LONGITUDINAL, RUNMAP_POINT_EXIT1, 1000,   0,  200, "PARK"}, // 19 后退到(2130,2250)，车头朝下
    {RUNMAP_LATERAL, RUNMAP_POINT_START1, 500,   0,  200, "HOME"}, // 20 左移到(2250,2250)，车头朝下
};
const uint16_t runmap_route_start1_count = sizeof(runmap_route_start1) / sizeof(runmap_route_start1[0]);

/* 发车时从固定点表建立一次路线快照；只计算点间距离与方向，不累计生成坐标。 */
typedef struct {
    ChassisPose goal;
    float travel_x, travel_y, distance_mm;
    uint8_t follows_centerline; // 标称两端位于同一条十字中轴
} RunmapWaypoint;
static RunmapWaypoint waypoints[sizeof(runmap_route) / sizeof(runmap_route[0])];
static ChassisOdometry odometry;
static uint32_t odometry_batch;
static uint32_t odometry_tick;
static float odometry_speed_mm_s;
static uint8_t odometry_speed_valid;
static float leg_start_x_mm, leg_start_y_mm;
static float start_x_mm, start_y_mm;

/* 当前路线指针只在允许启动的状态切换；已有起点2参数表不会被复制/覆盖。 */
static const RunmapLeg *active_route = runmap_route;
static uint16_t active_route_count = sizeof(runmap_route) / sizeof(runmap_route[0]);
static volatile RunmapRouteId requested_route_id = RUNMAP_ROUTE_START2;

/* 通用参数唯一入口为chassis_config.h；任务只将配置传给Algorithm，不重复填写数值。 */
static TrapezoidProfileConfig move_profile_config = {
    RUNMAP_ACCEL_MM_S2,    // 加速度mm/s^2
    RUNMAP_DECEL_MM_S2,    // 减速度mm/s^2
    RUNMAP_APPROACH_RPM,   // 末端收尾RPM
    RUNMAP_ARRIVAL_MM,     // 运行中按路点选取停车阈值
    RUNMAP_BRAKE_DELAY_S
};

volatile uint32_t runmap_overrun_count = 0U;
static RunmapStatus route; // 静态区默认清零，state=RUNMAP_READY
/* 按键和串口只投递请求；1按键启动、2停轮、3协作启动、4工位放行、5扫码放行。 */
static volatile uint8_t command;
static volatile struct {
    uint32_t id, started_ms;
    uint16_t duration_ms;
    uint8_t direction, result, phase, cancel, streaming, finish;
    uint32_t speed_tick;
    int8_t forward, left, ccw;
} nudge;
/* 复核样本来自零速之后的完整轮反馈和新航向。 */
static ChassisPose settle_pose;
static uint32_t settle_batch, settle_position_tick, settle_angle_sequence, settle_angle_tick;
static uint8_t settle_samples, pose_corrections;
static uint32_t trim_start_tick;
static uint8_t trim_ccw;
static float previous_turn_error_deg; // 本次主转弯的上一拍角差，用于判断是否跨过目标
static uint8_t align_centerline, approach_active, correction_active;
static uint32_t last_batch, pause_tick, origin_wait_tick;
static uint8_t distance_tracking;
static uint8_t stop_retry; // 零速未全部发送成功时，下一周期补发；不新增任务或超时
static RunmapLeg active_leg; // 段开始锁定参数，中途不会因修改参数表而跳变
static uint8_t after_planned_turn;
static uint8_t workstation_aligned; // 正式视觉对车结束后，用对车位置完成离站原地转向
static uint8_t planned_yaw_valid;
static float planned_yaw_deg; // 由地图目标航向和起步基准换算，不继承实测停车残差
static float move_sign = 1.0f, move_max_rpm;
static uint32_t pause_wait_ms = RUNMAP_POST_TURN_PAUSE_MS; // 各段停留开始时由路线hold_ms覆盖
static TrapezoidProfile move_profile; // 本任务独占一份规划状态，算法内没有隐藏的全局状态
/* 独立跑图接口供电脑回归使用，默认起点2。 */
void Runmap_RequestStart(void)
{
    Runmap_RequestStartRoute(RUNMAP_ROUTE_START2);
}

/* 独立运行只提交请求，电机指令统一由运动任务发送。 */
void Runmap_RequestStartRoute(RunmapRouteId route_id)
{
    if (route_id != RUNMAP_ROUTE_START2 && route_id != RUNMAP_ROUTE_START1) return;
    if (IMU_GetBootCalState() != IMU_BOOT_READY) return;
    taskENTER_CRITICAL();
    if (command != 2U && command != 3U && !route.arm_coordinated && !nudge.phase)
    {
        requested_route_id = route_id;
        command = 1U;
    }
    taskEXIT_CRITICAL();
}

/* 路线表同一坐标上可有转向或离站动作。只认六个正式作业行。 */
static uint8_t Runmap_IsWorkstation(const RunmapLeg *leg)
{
    const char *label = leg->label;
    return strcmp(label, "RAW1") == 0 || strcmp(label, "PROC1") == 0 ||
           strcmp(label, "BUF1") == 0 || strcmp(label, "RAW2") == 0 ||
           strcmp(label, "PROC2") == 0 || strcmp(label, "BUF2") == 0;
}

/* 仅在可开始的状态排队，流程仍由Runmap线程执行。 */
uint8_t Runmap_RequestArmStart(RunmapRouteId route_id)
{
    uint8_t accepted = 0U;
    if (route_id != RUNMAP_ROUTE_START1 && route_id != RUNMAP_ROUTE_START2) return 0U;
    if (IMU_GetBootCalState() != IMU_BOOT_READY) return 0U;

    taskENTER_CRITICAL();
    if (command == 0U && !stop_retry && !route.arm_coordinated && !nudge.phase &&
        (route.state == RUNMAP_READY || route.state == RUNMAP_DONE || route.state == RUNMAP_STOPPED))
    {
        requested_route_id = route_id;
        route.arm_coordinated = 1U;
        route.arm_station = 1U;
        route.arm_prepare = 0U;
        route.arm_stop_confirmed = 0U;
        command = 3U;
        accepted = 1U;
    }
    taskEXIT_CRITICAL();
    return accepted;
}

/* 机械臂确认返回运输姿态后，才允许完成本站停留。 */
void Runmap_RequestArmFinish(void)
{
    taskENTER_CRITICAL();
    if (command != 2U && !nudge.phase && route.arm_coordinated &&
        (route.state == RUNMAP_ARM_WAIT ||
         (route.state == RUNMAP_STOPPED && route.arm_stop_confirmed)))
        command = 4U;
    taskEXIT_CRITICAL();
}

/* 扫码单独放行，RAW1 仍是本轮第1个作业工位。STOP 请求优先。 */
void Runmap_RequestQrFinish(void)
{
    taskENTER_CRITICAL();
    if (command != 2U && route.arm_coordinated && route.state == RUNMAP_QR_WAIT)
        command = 5U;
    taskEXIT_CRITICAL();
}

/* STOP优先，避免同周期的其他请求覆盖停轮请求。 */
void Runmap_RequestStop(void)
{
    taskENTER_CRITICAL();
    command = 2U;
    taskEXIT_CRITICAL();
}

/* 点动只占用空闲底盘，正式路线的运动入口保持唯一。 */
static uint8_t Runmap_NudgeIdle(void)
{
    return command == 0U && !stop_retry &&
           !route.arm_coordinated && !nudge.phase &&
           (route.state == RUNMAP_READY || route.state == RUNMAP_DONE || route.state == RUNMAP_STOPPED);
}

uint8_t Runmap_CanNudge(void)
{
    taskENTER_CRITICAL();
    uint8_t ready = Runmap_NudgeIdle();
    taskEXIT_CRITICAL();
    return ready;
}

void Runmap_RequestNudge(uint32_t id, uint8_t direction, uint8_t ticks)
{
    taskENTER_CRITICAL();
    if (id != 0U && (nudge.id == 0U || (int32_t)(id - nudge.id) > 0) && !nudge.phase)
    {
        nudge.id = id;
        nudge.result = 2U;
        if (Runmap_NudgeIdle() && direction >= 1U && direction <= 6U &&
            ticks > 0U && ticks <= RUNMAP_NUDGE_MAX_TICKS)
        {
            nudge.direction = direction;
            nudge.streaming = 0U;
            nudge.duration_ms = ticks * RUNMAP_NUDGE_TICK_MS;
            nudge.cancel = 0U;
            nudge.result = 0U;
            nudge.phase = 1U;
        }
    }
    taskEXIT_CRITICAL();
}

void Runmap_StartDrive(uint32_t id, uint8_t station)
{
    taskENTER_CRITICAL();
    const uint8_t station_ready = station != 0U && command == 0U && !stop_retry && !nudge.phase &&
        route.arm_coordinated && route.state == RUNMAP_ARM_WAIT && route.arm_station == station;
    if (id != 0U && (nudge.id == 0U || (int32_t)(id - nudge.id) > 0) &&
        (station == 0U ? Runmap_NudgeIdle() : station_ready))
    {
        nudge.id = id;
        nudge.streaming = 1U;
        nudge.finish = nudge.cancel = nudge.result = 0U;
        nudge.forward = nudge.left = nudge.ccw = 0;
        nudge.speed_tick = HAL_GetTick();
        nudge.phase = 2U;
    }
    taskEXIT_CRITICAL();
}

void Runmap_SetDriveSpeed(uint8_t token, int8_t forward, int8_t left, int8_t ccw)
{
    if (abs((int)forward) > RUNMAP_DRIVE_SCALE || abs((int)left) > RUNMAP_DRIVE_SCALE ||
        abs((int)ccw) > RUNMAP_DRIVE_SCALE) return;
    taskENTER_CRITICAL();
    if (nudge.streaming && nudge.phase == 2U && (uint8_t)nudge.id == token &&
        !nudge.finish && !nudge.cancel)
    {
        nudge.forward = forward;
        nudge.left = left;
        nudge.ccw = ccw;
        nudge.speed_tick = HAL_GetTick();
    }
    taskEXIT_CRITICAL();
}

void Runmap_FinishDrive(uint32_t id)
{
    taskENTER_CRITICAL();
    if (nudge.streaming && nudge.phase == 2U && nudge.id == id) nudge.finish = 1U;
    taskEXIT_CRITICAL();
}

void Runmap_StopNudge(uint32_t id)
{
    taskENTER_CRITICAL();
    if (nudge.phase && id == nudge.id) nudge.cancel = 1U;
    taskEXIT_CRITICAL();
}

uint32_t Runmap_NudgeStatus(uint8_t *result)
{
    taskENTER_CRITICAL();
    *result = nudge.result;
    uint32_t id = nudge.id;
    taskEXIT_CRITICAL();
    return id;
}

/* 台架短步直接用低速轮速，停轮后等待画面稳定。地图仍使用IMU校准和航向控制。 */
static void Runmap_PollNudge(uint32_t now, uint8_t stop)
{
    if (nudge.phase == 3U)
    {
        if (stop) nudge.cancel = 1U;
        if (now - nudge.started_ms >= RUNMAP_POST_TURN_PAUSE_MS)
        {
            taskENTER_CRITICAL();
            if (nudge.result == 0U) nudge.result = nudge.cancel ? 4U : 1U;
            if (route.state == RUNMAP_ARM_WAIT && nudge.streaming && nudge.result == 1U)
                workstation_aligned = 1U;
            nudge.phase = 0U;
            taskEXIT_CRITICAL();
        }
        return;
    }
    uint8_t cancel = nudge.cancel || stop;
    if (nudge.phase == 1U)
    {
        nudge.started_ms = now;
        nudge.phase = 2U;
    }
    if (nudge.streaming)
    {
        int8_t forward, left, ccw;
        uint8_t finish;
        uint32_t speed_tick;
        taskENTER_CRITICAL();
        forward = nudge.forward;
        left = nudge.left;
        ccw = nudge.ccw;
        finish = nudge.finish;
        speed_tick = nudge.speed_tick;
        taskEXIT_CRITICAL();
        uint8_t expired = HAL_GetTick() - speed_tick >= RUNMAP_DRIVE_LEASE_MS;
        if (!cancel && !finish && !expired)
        {
            float scale = RUNMAP_NUDGE_TRANSLATION_RPM /
                          fmaxf(RUNMAP_DRIVE_SCALE, abs((int)forward) + abs((int)left));
            float turn = ccw * RUNMAP_NUDGE_ROTATION_RPM / RUNMAP_DRIVE_SCALE;
            float peak = (abs((int)forward) + abs((int)left)) * scale + fabsf(turn);
            float limit = fmaxf(RUNMAP_NUDGE_TRANSLATION_RPM, RUNMAP_NUDGE_ROTATION_RPM);
            float ratio = limit / fmaxf(limit, peak);
            HAL_StatusTypeDef sent = forward || left || ccw ?
                Motor_MovePlanarWithYaw(forward * scale * ratio, left * scale * ratio, turn * ratio) :
                Motor_Stop();
            if (sent == HAL_OK) return;
            nudge.result = 3U;
        }
        else if (nudge.result == 0U && (cancel || expired)) nudge.result = 4U;
    }
    else if (!cancel && now - nudge.started_ms < nudge.duration_ms)
    {
        const float rpm = RUNMAP_NUDGE_TRANSLATION_RPM;
        HAL_StatusTypeDef sent;
        switch (nudge.direction)
        {
        case 1U: sent = Motor_MovePlanar(rpm, 0); break;
        case 2U: sent = Motor_MovePlanar(-rpm, 0); break;
        case 3U: sent = Motor_MovePlanar(0, rpm); break;
        case 4U: sent = Motor_MovePlanar(0, -rpm); break;
        default:
            sent = Motor_RotateAtRpm(nudge.direction == 5U ? -RUNMAP_NUDGE_ROTATION_RPM
                                                           : RUNMAP_NUDGE_ROTATION_RPM);
            break;
        }
        if (sent == HAL_OK) return;
        nudge.result = 3U;
    }
    else if (cancel && nudge.result == 0U) nudge.result = 4U;
    if (Motor_Stop() != HAL_OK)
    {
        nudge.result = 3U;
        nudge.cancel = 1U;
        return; /* 下一周期继续发零速。 */
    }
    nudge.started_ms = HAL_GetTick();
    nudge.phase = 3U;
}

/* 角差统一到正负180度，只用于目标和显示，不改变原角度环。 */
static float Runmap_Wrap(float angle)
{
    return ChassisOdometry_Wrap(angle);
}

/* 从独立地图点建立快照；只有相邻点间距离联动，后续目标坐标不随工位修改而平移。 */
static void Runmap_BuildWaypoints(RunmapRouteId route_id)
{
    const RunmapPoint *start = &runmap_points[route_id == RUNMAP_ROUTE_START1 ?
                                               RUNMAP_POINT_START1 : RUNMAP_POINT_START2];
    const RunmapPoint *center = &runmap_points[RUNMAP_POINT_CENTER];
    float x = start->x_mm, y = start->y_mm;
    float heading = 180.0f; // 两条路线均以车头朝地图下方的姿态摆车。
    uint16_t i;
    start_x_mm = x;
    start_y_mm = y;
    for (i = 0U; i < active_route_count; ++i)
    {
        const RunmapLeg *leg = &active_route[i];
        const RunmapPoint *goal = &runmap_points[leg->point];
        RunmapWaypoint *point = &waypoints[i];
        float radians = heading * (3.1415926536f / 180.0f);
        float axis_x = leg->axis == RUNMAP_LONGITUDINAL ? -sinf(radians) : -cosf(radians);
        float axis_y = leg->axis == RUNMAP_LONGITUDINAL ?  cosf(radians) : -sinf(radians);
        float dx = goal->x_mm - x, dy = goal->y_mm - y;
        float length = sqrtf(dx * dx + dy * dy);
        point->goal = (ChassisPose){goal->x_mm, goal->y_mm, heading}; // 本段行驶/停留的地图位姿
        point->distance_mm = (dx * axis_x + dy * axis_y < 0.0f) ? -length : length;
        point->travel_x = length > 0.0f ? dx / length : axis_x;
        point->travel_y = length > 0.0f ? dy / length : axis_y;
        point->follows_centerline = (dx == 0.0f && dy != 0.0f && x == center->x_mm) ||
                                    (dy == 0.0f && dx != 0.0f && y == center->y_mm);
        x = goal->x_mm;
        y = goal->y_mm;
        heading = Runmap_Wrap(heading - leg->turn_deg);
    }
}

/* 每批四轮位置只融合一次；转弯和停留期间也更新全局位姿，不在各段重新归零。
 * 本段distance_mm仍表示沿当前目标方向的已走估算距离，供OLED显示。 */
static void Runmap_ReadDistance(const StepcontrolPositionBatch *batch, float imu_yaw_deg)
{
    const RunmapWaypoint *point;
    if (batch->number == odometry_batch) return;
    float previous_x = odometry.x_mm;
    float previous_y = odometry.y_mm;
    uint32_t elapsed_ms = batch->completed_tick - odometry_tick;
    /* 单批反馈时效与两次完整四轮批次间隔分别判断。 */
    odometry_speed_valid = odometry_batch != 0U && elapsed_ms > 0U &&
                           elapsed_ms <= 3U * RUNMAP_POSITION_FRESH_MS;
    odometry_tick = batch->completed_tick;
    odometry_batch = batch->number;
    ChassisOdometry_Update(&odometry, batch->position, imu_yaw_deg,
                           CHASSIS_WHEEL_DIAMETER_MM, CHASSIS_ENCODER_COUNTS_PER_TURN);
    if (odometry_speed_valid && route.arm_coordinated)
    {
        float dx = odometry.x_mm - previous_x;
        float dy = odometry.y_mm - previous_y;
        odometry_speed_mm_s = sqrtf(dx * dx + dy * dy) * 1000.0f / (float)elapsed_ms;
    }
    taskENTER_CRITICAL();
    route.x_mm = odometry.x_mm;
    route.y_mm = odometry.y_mm;
    route.heading_deg = odometry.heading_deg;
    taskEXIT_CRITICAL();
    if (!distance_tracking) return;
    point = &waypoints[route.step_index];
    route.distance_mm = (odometry.x_mm - leg_start_x_mm) * point->travel_x +
                        (odometry.y_mm - leg_start_y_mm) * point->travel_y;
    if (route.state != RUNMAP_FORWARD)
    {
        route.final_mm = route.distance_mm;
        route.final_target_mm = route.target_mm;
        route.final_valid = 1U;
    }
}

/* 发车和每次转弯后共用同一入口，不能沿用上一段的批次号/待发时间。 */
static void Runmap_WaitForOrigin(void)
{
    StepcontrolPositionBatch batch;
    distance_tracking = 0U;
    origin_wait_tick = HAL_GetTick();
    last_batch = Stepcontrol_GetPositionBatch(&batch) == HAL_OK ? batch.number : 0U;
    route.distance_mm = 0.0f;
    route.speed_rpm = 0.0f;
    route.state = RUNMAP_WAIT;
    TrapezoidProfile_Reset(&move_profile, HAL_GetTick()); // 新段重置速度，不沿用上段规划
}

static void Runmap_Stop(void);

/* 新段只在这里读参数表并校验；跑完所有段后待机。 */
static void Runmap_LoadLeg(void)
{
    if (route.step_index >= active_route_count)
    {
        route.state = RUNMAP_DONE;
        route.arm_coordinated = 0U;
        route.speed_rpm = 0.0f;
        distance_tracking = 0U;
        return;
    }
    active_leg = active_route[route.step_index]; // 锁存当前路线段
    float distance_mm = waypoints[route.step_index].distance_mm;
    float speed_rpm = active_leg.speed_rpm;
    if (distance_mm != distance_mm || fabsf(distance_mm) > FLT_MAX ||
        speed_rpm != speed_rpm || speed_rpm <= 0.0f || speed_rpm > FLT_MAX)
    {
        Runmap_Stop();
        return;
    }
    move_profile_config.arrival_mm =
        (active_leg.point == RUNMAP_POINT_CENTER || active_leg.point == RUNMAP_POINT_START1 ||
         active_leg.point == RUNMAP_POINT_START2 || active_leg.point == RUNMAP_POINT_PROC ||
         active_leg.point == RUNMAP_POINT_BUF || active_leg.point == RUNMAP_POINT_RAW ||
         active_leg.point == RUNMAP_POINT_PROC_ROUTE2)
        ? RUNMAP_PRECISE_ARRIVAL_MM : RUNMAP_ARRIVAL_MM;
    after_planned_turn = 0U;
    pose_corrections = 0U;
    correction_active = 0U;
    approach_active = 0U;
    align_centerline = waypoints[route.step_index].follows_centerline; // 仅进入中轴路段时对齐一次
    route.drive_phase = RUNMAP_DRIVE_NORMAL;
    route.axis = active_leg.axis;
    route.goal_x_mm = waypoints[route.step_index].goal.x_mm;
    route.goal_y_mm = waypoints[route.step_index].goal.y_mm;
    route.goal_heading_deg = waypoints[route.step_index].goal.heading_deg;
    Runmap_WaitForOrigin();
}

/* 调用者已核对反馈来源，这里统一建立本段计程和航向控制。 */
static void Runmap_BeginStraight(RunmapAxis axis, float distance_mm, float speed_rpm,
                                  const StepcontrolPositionBatch *batch, float imu_yaw_deg)
{
    if (!planned_yaw_valid)
    {
        if (HeadingHold_Start(imu_yaw_deg) != HAL_OK) return;
        planned_yaw_deg = imu_yaw_deg;
        planned_yaw_valid = 1U;
        /* 每次发车只在首段建立一次地图原点；其余路段继续沿用同一位姿。 */
        ChassisOdometry_Reset(&odometry, start_x_mm, start_y_mm,
                              waypoints[0].goal.heading_deg,
                              imu_yaw_deg, batch->position);
        odometry_batch = batch->number;
        taskENTER_CRITICAL();
        route.x_mm = odometry.x_mm;
        route.y_mm = odometry.y_mm;
        route.heading_deg = odometry.heading_deg;
        route.pose_valid = 1U;
        taskEXIT_CRITICAL();
    }
    else
    {
        planned_yaw_deg = ChassisOdometry_ImuTarget(&odometry, route.goal_heading_deg);
        if (HeadingHold_Start(planned_yaw_deg) != HAL_OK) return;
    }
    leg_start_x_mm = odometry.x_mm;
    leg_start_y_mm = odometry.y_mm;
    last_batch = batch->number;
    route.axis = axis;
    move_sign = distance_mm >= 0.0f ? 1.0f : -1.0f;
    /* 同一坐标的原地动作只补停车偏差，采用原有收尾速度。 */
    move_max_rpm = speed_rpm;
    if (distance_mm == 0.0f && move_profile_config.approach_rpm > 0.0f)
        move_max_rpm = fminf(speed_rpm, move_profile_config.approach_rpm);
    route.target_mm = fabsf(distance_mm);
    route.distance_mm = 0.0f;
    route.target_yaw_deg = planned_yaw_deg; // 前进/横移均保持地图计划角，而不是重新接受转后残差
    route.speed_rpm = 0.0f;
    route.state = RUNMAP_FORWARD;
    distance_tracking = 1U;
    TrapezoidProfile_Reset(&move_profile, HAL_GetTick());
}

/* 退出航向控制并给四轮零速，短暂保留计程以记录减速滑行。 */
static void Runmap_Stop(void)
{
    stop_retry = HeadingHold_Stop() != HAL_OK;
    Run = 0;
    route.speed_rpm = 0.0f;
    route.state = RUNMAP_STOPPED;
    route.arm_stop_confirmed = 0U;
    settle_batch = 0U;
    settle_samples = 0U;
    pause_tick = HAL_GetTick();
    pause_wait_ms = RUNMAP_POST_TURN_PAUSE_MS; // 与动作过渡共用等待值，支持0且不比较无符号常量>=0
    TrapezoidProfile_Reset(&move_profile, HAL_GetTick());
    if (distance_tracking)
    {
        route.final_mm = route.distance_mm;
        route.final_target_mm = route.target_mm;
        route.final_valid = 1U;
    }
}

/* 达到停车门槛后先停轮，确认新反馈稳定才推进动作。 */
static void Runmap_BeginSettle(void)
{
    stop_retry = HeadingHold_Stop() != HAL_OK;
    route.speed_rpm = 0.0f;
    route.state = RUNMAP_SETTLE;
    settle_batch = 0U;
    settle_angle_sequence = 0U;
    settle_samples = 0U;
    pause_tick = HAL_GetTick();
    TrapezoidProfile_Reset(&move_profile, HAL_GetTick());
    if (distance_tracking)
    {
        route.final_mm = route.distance_mm;
        route.final_target_mm = route.target_mm;
        route.final_valid = 1U;
    }
}

/* 停留时间到后，执行本行转弯或进入下一段。 */
static void Runmap_ContinueAfterPause(void)
{
    distance_tracking = 0U;
    Run = 0;
    if (active_leg.turn_deg == 0.0f)
    {
        route.step_index++;
        Runmap_LoadLeg();
        return;
    }
    after_planned_turn = 1U;
    pose_corrections = 0U;
    route.goal_heading_deg = Runmap_Wrap(waypoints[route.step_index].goal.heading_deg -
                                       active_leg.turn_deg);
    if (workstation_aligned)
    {
        route.goal_x_mm = odometry.x_mm;
        route.goal_y_mm = odometry.y_mm;
        workstation_aligned = 0U;
    }
    planned_yaw_deg = ChassisOdometry_ImuTarget(&odometry, route.goal_heading_deg);
    route.target_yaw_deg = planned_yaw_deg;
    previous_turn_error_deg = 0.0f;
    route.state = RUNMAP_TURN;
}

/* 停稳后检查同一个地图目标。超差时补角或低速补位，工位停留从复核通过开始。 */
static void Runmap_CheckSettled(const StepcontrolPositionBatch *batch, const IMUFeedback *imu,
                                uint32_t now, uint8_t feedback_fresh)
{
    float dx, dy, yaw_error;
    float yaw_tolerance = after_planned_turn ? RUNMAP_TURN_FINAL_YAW_DEG : RUNMAP_SETTLE_YAW_DEG;
    const uint32_t min_observe_ms = RUNMAP_POST_TURN_PAUSE_MS;
    if (!feedback_fresh)
    {
        settle_batch = 0U;
        settle_samples = 0U;
        return;
    }
    if (batch->number == settle_batch || imu->angle_sequence == settle_angle_sequence ||
        (int32_t)(batch->started_tick - pause_tick) <= 0 ||
        (int32_t)(imu->angle_tick_ms - pause_tick) <= 0)
        return;

    if (settle_batch != 0U)
    {
        float xy_dt = (float)(uint32_t)(batch->completed_tick - settle_position_tick) * 0.001f;
        float yaw_dt = (float)(uint32_t)(imu->angle_tick_ms - settle_angle_tick) * 0.001f;
        float yaw_step = fabsf(Runmap_Wrap(route.heading_deg - settle_pose.heading_deg));
        float xy_limit = RUNMAP_SETTLE_MAX_MM_S * xy_dt;
        dx = odometry.x_mm - settle_pose.x_mm;
        dy = odometry.y_mm - settle_pose.y_mm;
        if (xy_dt > 0.0f && yaw_dt > 0.0f && dx * dx + dy * dy <= xy_limit * xy_limit &&
            yaw_step <= RUNMAP_SETTLE_MAX_DEG_S * yaw_dt &&
            (!imu->rate_sequence || (int32_t)(imu->rate_tick_ms - pause_tick) <= 0 ||
             (uint32_t)(now - imu->rate_tick_ms) > HEADING_HOLD_IMU_TIMEOUT_MS ||
             fabsf(imu->rate_deg_s) <= RUNMAP_SETTLE_MAX_DEG_S))
        {
            if (settle_samples < RUNMAP_SETTLE_SAMPLES) settle_samples++;
        }
        else settle_samples = 0U;
    }
    settle_pose = (ChassisPose){odometry.x_mm, odometry.y_mm, route.heading_deg};
    settle_batch = batch->number;
    settle_position_tick = batch->completed_tick;
    settle_angle_sequence = imu->angle_sequence;
    settle_angle_tick = imu->angle_tick_ms;
    if (settle_samples < RUNMAP_SETTLE_SAMPLES || now - pause_tick < min_observe_ms)
        return;

    dx = route.goal_x_mm - odometry.x_mm;
    dy = route.goal_y_mm - odometry.y_mm;
    yaw_error = Runmap_Wrap(planned_yaw_deg - imu->yaw_deg);
    if (fabsf(yaw_error) > yaw_tolerance ||
        dx * dx + dy * dy > move_profile_config.arrival_mm * move_profile_config.arrival_mm)
    {
        if (pose_corrections >= RUNMAP_SETTLE_MAX_CORRECTIONS)
        {
            Runmap_Stop();
            return;
        }
        pose_corrections++;
        if (fabsf(yaw_error) > yaw_tolerance)
        {
            Run = 0;
            if (after_planned_turn)
            {
                trim_ccw = yaw_error > 0.0f;
                trim_start_tick = now;
                route.state = RUNMAP_TURN_TRIM;
            }
            else
            {
                previous_turn_error_deg = 0.0f;
                route.state = RUNMAP_TURN;
            }
        }
        else if (HeadingHold_Start(planned_yaw_deg) == HAL_OK)
        {
            correction_active = 1U;
            route.drive_phase = RUNMAP_DRIVE_APPROACH;
            route.state = RUNMAP_FORWARD;
            TrapezoidProfile_Reset(&move_profile, now);
        }
        else Runmap_Stop();
        return;
    }
    if (after_planned_turn)
    {
        uint8_t reuse_settled_batch = active_leg.hold_ms == 0U;
        route.last_turn_error_deg = yaw_error;
        route.step_index++;
        Runmap_LoadLeg();
        /* 零停留的转弯刚用此批次通过停稳复核，可直接建立下一段起点。 */
        if (reuse_settled_batch && route.state == RUNMAP_WAIT)
            Runmap_BeginStraight(active_leg.axis, waypoints[route.step_index].distance_mm,
                                 active_leg.speed_rpm, batch, imu->yaw_deg);
        return;
    }
    route.completed_legs++;
    /* 起点1回程也经过同一坐标，用路线标记区分扫码与回程拐点。 */
    if (route.arm_coordinated && strcmp(active_leg.label, "QR") == 0)
    {
        route.state = RUNMAP_QR_WAIT;
        return;
    }
    if (route.arm_coordinated && Runmap_IsWorkstation(&active_leg))
    {
        workstation_aligned = 0U;
        route.arm_prepare = 1U;
        route.state = RUNMAP_ARM_WAIT;
        return;
    }
    if (active_leg.hold_ms == 0U)
    {
        Runmap_ContinueAfterPause();
        return;
    }
    pause_wait_ms = active_leg.hold_ms;
    pause_tick = now;
    route.state = RUNMAP_PAUSE;
}

/* 低速补角到达容差、越过目标或单次时限到达后，重新停轮并采样。 */
static void Runmap_TrimTurn(const IMUFeedback *imu, uint32_t now, uint8_t angle_fresh)
{
    float error = Runmap_Wrap(planned_yaw_deg - imu->yaw_deg);
    if (!angle_fresh)
        Runmap_Stop();
    else if (fabsf(error) <= RUNMAP_TURN_FINAL_YAW_DEG ||
             (error > 0.0f) != trim_ccw || now - trim_start_tick >= RUNMAP_TURN_TRIM_MAX_MS)
        Runmap_BeginSettle();
    else if (Motor_TrimHeading(trim_ccw) != HAL_OK)
        Runmap_Stop();
}

/* 仅限运行速度修正，避免地图横向P输出超过配置上限。 */
static float Runmap_Clamp(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

/* 每20ms以全局目标点为准推进，不再把上一段的实际停车点当成新地图原点。 */
static void Runmap_RunToPoint(const StepcontrolPositionBatch *batch, uint8_t position_fresh,
                             float imu_yaw_deg, uint8_t angle_fresh)
{
    const RunmapWaypoint *point = &waypoints[route.step_index];
    RunmapAxis axis = active_leg.axis;
    float distance_mm = point->distance_mm, speed_rpm = active_leg.speed_rpm;
    float remaining, speed, forward_error, left_error, range, forward_rpm, left_rpm;
    float cross_limit, correction, cross_error, slow_rpm;
    if (route.state == RUNMAP_WAIT)
    {
        /* 普通起步仍要求进入WAIT之后才发起的完整四轮查询。 */
        if (position_fresh && angle_fresh && batch->number != last_batch &&
            (int32_t)(batch->started_tick - origin_wait_tick) > 0)
            Runmap_BeginStraight(axis, distance_mm, speed_rpm, batch, imu_yaw_deg);
        return;
    }
    if (route.state != RUNMAP_FORWARD) return;
    route.arm_prepare = 0U;
    if (!angle_fresh)
    {
        Runmap_Stop();
        return;
    }
    /* 反馈暂旧则零速等待；恢复时仍用本段原点，不重置距离和航向目标。 */
    if (!position_fresh)
    {
        if (route.drive_phase != RUNMAP_DRIVE_FEEDBACK_WAIT)
        {
            route.drive_phase = RUNMAP_DRIVE_FEEDBACK_WAIT;
            route.feedback_waits++;
            route.speed_rpm = 0.0f;
            if (HeadingHold_UpdateForward(0.0f) != HAL_OK) Runmap_Stop();
        }
        return;
    }
    if (route.drive_phase == RUNMAP_DRIVE_FEEDBACK_WAIT)
        TrapezoidProfile_Reset(&move_profile, HAL_GetTick());

    ChassisOdometry_TargetError(&odometry, point->goal.x_mm, point->goal.y_mm,
                                route.goal_heading_deg, &forward_error, &left_error);
    remaining = move_sign * (axis == RUNMAP_LONGITUDINAL ? forward_error : left_error);
    range = sqrtf(forward_error * forward_error + left_error * left_error);
    /* 同点行也复查X/Y，避免转弯挪了车心仍开始工位停留。 */
    if (range <= move_profile_config.arrival_mm)
    {
        Runmap_BeginSettle();
        return;
    }
    cross_error = axis == RUNMAP_LONGITUDINAL ? left_error : forward_error;
    slow_rpm = move_profile_config.approach_rpm > 0.0f ?
               fminf(move_max_rpm, move_profile_config.approach_rpm) : move_max_rpm;
    if (fabsf(cross_error) <= RUNMAP_PRECISE_ARRIVAL_MM || correction_active)
        align_centerline = 0U;
    /* 所有路段按本段到位容差的两倍切入低速收尾，同点补位直接收尾。 */
    if (remaining <= 2.0f * move_profile_config.arrival_mm || distance_mm == 0.0f)
        approach_active = 1U;
    if (align_centerline)
    {
        /* 主轴起步前横向贴合十字轴线，进入后仍由横偏环连续修正。 */
        route.drive_phase = RUNMAP_DRIVE_ALIGN;
        speed = TrapezoidProfile_Update(&move_profile, &move_profile_config,
                                        fabsf(cross_error), slow_rpm,
                                        CHASSIS_WHEEL_DIAMETER_MM, HAL_GetTick());
        correction = copysignf(speed, cross_error);
        forward_rpm = axis == RUNMAP_LONGITUDINAL ? 0.0f : correction;
        left_rpm = axis == RUNMAP_LATERAL ? 0.0f : correction;
    }
    else if (!approach_active && !correction_active)
    {
        route.drive_phase = RUNMAP_DRIVE_NORMAL;
        /* 主轴沿计划轴线加减速，另一轴持续用P纠偏；两轴速度一起下发。 */
        speed = TrapezoidProfile_Update(&move_profile, &move_profile_config, remaining,
                                        move_max_rpm, CHASSIS_WHEEL_DIAMETER_MM, HAL_GetTick());
        cross_limit = fminf(RUNMAP_XY_MAX_RPM, speed * 0.5f);
        correction = RUNMAP_XY_KP_RPM_PER_MM *
                     (axis == RUNMAP_LONGITUDINAL ? left_error : forward_error);
        correction = Runmap_Clamp(correction, cross_limit);
        forward_rpm = axis == RUNMAP_LONGITUDINAL ? speed * move_sign : correction;
        left_rpm = axis == RUNMAP_LATERAL ? speed * move_sign : correction;
    }
    else
    {
        /* 一旦切入末端就保持低速目标，避免距离改用二维误差后又提高速度。 */
        route.drive_phase = RUNMAP_DRIVE_APPROACH;
        speed = TrapezoidProfile_Update(&move_profile, &move_profile_config, range,
                                        slow_rpm, CHASSIS_WHEEL_DIAMETER_MM, HAL_GetTick());
        forward_rpm = speed * forward_error / range;
        left_rpm = speed * left_error / range;
        if (axis == RUNMAP_LONGITUDINAL)
            left_rpm = Runmap_Clamp(left_rpm, RUNMAP_XY_MAX_RPM);
        else forward_rpm = Runmap_Clamp(forward_rpm, RUNMAP_XY_MAX_RPM);
    }
    if (align_centerline)
        route.speed_rpm = axis == RUNMAP_LONGITUDINAL ? left_rpm : forward_rpm;
    else
        route.speed_rpm = axis == RUNMAP_LONGITUDINAL ? forward_rpm : left_rpm;
    /* 上面的纠偏量在计划航向坐标下，发轮速前转为当前车体坐标。 */
    ChassisOdometry_ToBody(route.goal_heading_deg,
                          ChassisOdometry_MapHeading(&odometry, imu_yaw_deg),
                          &forward_rpm, &left_rpm);
    if (HeadingHold_UpdatePlanar(forward_rpm, left_rpm) != HAL_OK)
        Runmap_Stop();
    else if (route.arm_coordinated && Runmap_IsWorkstation(&active_leg) &&
        route.drive_phase == RUNMAP_DRIVE_APPROACH && !correction_active &&
        odometry_speed_valid && odometry_speed_mm_s <= RUNMAP_ARM_PREPARE_MAX_MM_S &&
        fabsf(Runmap_Wrap(planned_yaw_deg - imu_yaw_deg)) <= RUNMAP_SETTLE_YAW_DEG)
        route.arm_prepare = 1U;
    return;
}

/**
 * @brief 每20ms推进路线，只有本任务控制电机。
 * @note 串口屏停止后再启动会从第1段开始，先将车摆回所选起点，车头朝地图下方。
 */
void Runmap_Update(void)
{
    uint8_t request;
    RunmapRouteId request_route;
    uint32_t now;
    StepcontrolPositionBatch batch;
    IMUFeedback imu;
    uint8_t position_fresh, angle_fresh;
    taskENTER_CRITICAL();
    request = command;
    request_route = requested_route_id;
    command = 0U;
    taskEXIT_CRITICAL();

    /* 本周期的位姿和到点判断共用同一份位置批次和HWT101角度。 */
    IMU_GetFeedback(&imu);
    position_fresh = Stepcontrol_GetPositionBatch(&batch) == HAL_OK;
    now = HAL_GetTick();
    position_fresh = position_fresh && (uint32_t)(now - batch.started_tick) <= RUNMAP_POSITION_FRESH_MS;
    angle_fresh = IMU_AngleValid && imu.angle_sequence &&
                  (uint32_t)(now - imu.angle_tick_ms) <= HEADING_HOLD_IMU_TIMEOUT_MS;
    if (odometry.valid && angle_fresh)
    {
        if (position_fresh) Runmap_ReadDistance(&batch, imu.yaw_deg);
        /* OLED航向用最新HWT101角度，位置仍只在四轮新批次到齐时更新。 */
        taskENTER_CRITICAL();
        route.heading_deg = ChassisOdometry_MapHeading(&odometry, imu.yaw_deg);
        taskEXIT_CRITICAL();
    }
    if (nudge.phase)
    {
        Runmap_PollNudge(now, request == 2U);
        if (request == 2U && route.arm_coordinated)
            Runmap_RequestStop();
        return;
    }
    if (request == 2U)
    {
        uint8_t already_stationary = route.state == RUNMAP_READY || route.state == RUNMAP_DONE ||
                                     route.state == RUNMAP_ARM_WAIT || route.state == RUNMAP_QR_WAIT;
        Runmap_Stop();
        if (route.arm_coordinated && already_stationary && !stop_retry)
            route.arm_stop_confirmed = 1U;
        return;
    }
    /* 零速失败后按原任务周期补发，不忙等、不限总等待时间。
     * 成功前不发新的运动指令；成功后重新计算停留间隔，避免工位暂停被补发耗掉。
     * 补发期间拒绝发车，已停止的路线须在串口屏重新选择。
     */
    if (stop_retry)
    {
        stop_retry = Motor_Stop() != HAL_OK;
        pause_tick = HAL_GetTick();
        return;
    }
    if (request == 5U && route.arm_coordinated && route.state == RUNMAP_QR_WAIT)
    {
        Runmap_ContinueAfterPause();
        return;
    }
    if (request == 4U && route.arm_coordinated &&
        (route.state == RUNMAP_ARM_WAIT ||
         (route.state == RUNMAP_STOPPED && route.arm_stop_confirmed)))
    {
        route.arm_prepare = 0U;
        if (route.state == RUNMAP_ARM_WAIT)
        {
            route.arm_station++;
            Runmap_ContinueAfterPause();
            workstation_aligned = 0U;
        }
        else
        {
            route.arm_coordinated = 0U;
            route.state = RUNMAP_DONE;
        }
        return;
    }
    if ((request == 1U || request == 3U) && (route.state == RUNMAP_READY || route.state == RUNMAP_STOPPED ||
                          route.state == RUNMAP_DONE))
    {
        route.arm_coordinated = request == 3U;
        route.arm_station = route.arm_coordinated ? 1U : 0U;
        route.arm_prepare = 0U;
        route.arm_stop_confirmed = 0U;
        route.route_id = request_route;
        active_route = request_route == RUNMAP_ROUTE_START1 ? runmap_route_start1 : runmap_route;
        active_route_count = request_route == RUNMAP_ROUTE_START1 ? runmap_route_start1_count : runmap_route_count;
        route.step_index = 0U;
        Runmap_BuildWaypoints(request_route); // 同一路线的目标坐标仅在发车时建立一次
        odometry.valid = 0U;
        odometry_batch = 0U;
        odometry_speed_valid = 0U;
        route.pose_valid = 0U;
        route.final_valid = 0U;
        planned_yaw_valid=0U; // 重新摆回起点并发车时建立新参考；不在每次转弯后归零
        route.completed_legs = 0U;
        route.feedback_waits = 0U;
        route.last_turn_error_deg = 0.0f;
        Runmap_LoadLeg();
    }

    switch (route.state)
    {
    case RUNMAP_WAIT:
    case RUNMAP_FORWARD:
        Runmap_RunToPoint(&batch, position_fresh, imu.yaw_deg, angle_fresh);
        break;
    case RUNMAP_SETTLE:
        Runmap_CheckSettled(&batch, &imu, now, position_fresh && angle_fresh);
        break;
    case RUNMAP_PAUSE:
        if ((uint32_t)(HAL_GetTick() - pause_tick) >= pause_wait_ms)
            Runmap_ContinueAfterPause();
        break;
    case RUNMAP_TURN:
    {
        float error = Runmap_Wrap(planned_yaw_deg - imu.yaw_deg);
        /* 角差变号且未跨越±180°边界，表示车头已经转过目标。 */
        uint8_t crossed_target = previous_turn_error_deg * error < 0.0f &&
                                 fabsf(error - previous_turn_error_deg) < 180.0f;
        if (angle_fresh && (fabsf(error) <= RUNMAP_SETTLE_YAW_DEG || crossed_target))
            Runmap_BeginSettle();
        else
        {
            previous_turn_error_deg = angle_fresh ? error : 0.0f;
            int turn_result = Motor_TurnTo(planned_yaw_deg);
            if (turn_result < 0) Runmap_Stop();
            else if (turn_result == 1) Runmap_BeginSettle();
        }
        break;
    }
    case RUNMAP_TURN_TRIM:
        Runmap_TrimTurn(&imu, now, angle_fresh);
        break;
    case RUNMAP_QR_WAIT:
    case RUNMAP_ARM_WAIT:
        /* 到站已通过原位置、朝向和停稳复核；等待对应的放行消息。 */
        break;
    case RUNMAP_STOPPED:
        /* 起步里程计尚未建立时，本轮还没有发送运动指令。零速发送完成即可确认取消。 */
        if (route.arm_coordinated && !odometry.valid)
            route.arm_stop_confirmed = 1U;
        if (route.arm_coordinated && position_fresh && angle_fresh && odometry.valid &&
            batch.number != settle_batch && (int32_t)(batch.started_tick - pause_tick) > 0)
        {
            float dx = odometry.x_mm - settle_pose.x_mm;
            float dy = odometry.y_mm - settle_pose.y_mm;
            float dt = (float)(uint32_t)(batch.completed_tick - settle_position_tick) * 0.001f;
            float limit = RUNMAP_SETTLE_MAX_MM_S * dt;
            if (settle_batch != 0U && dt > 0.0f && dx * dx + dy * dy <= limit * limit &&
                fabsf(Runmap_Wrap(route.heading_deg - settle_pose.heading_deg)) <=
                RUNMAP_SETTLE_MAX_DEG_S * dt)
            {
                if (settle_samples < RUNMAP_SETTLE_SAMPLES) settle_samples++;
            }
            else settle_samples = 0U;
            settle_pose = (ChassisPose){odometry.x_mm, odometry.y_mm, route.heading_deg};
            settle_batch = batch.number;
            settle_position_tick = batch.completed_tick;
            route.arm_stop_confirmed = settle_samples >= RUNMAP_SETTLE_SAMPLES;
        }
        if ((uint32_t)(HAL_GetTick() - pause_tick) >= pause_wait_ms) distance_tracking = 0U;
        break;
    default: // READY/DONE待机，不自动发车，也没有整段运动超时条件
        break;
    }
}

/* 只读快照：实时distance_mm可在Watch看，OLED只显示停车后的final_mm。 */
void Runmap_GetStatus(RunmapStatus *status)
{
    if (status == NULL) return;
    taskENTER_CRITICAL();
    *status = route;
    status->route_count = active_route_count;
    taskEXIT_CRITICAL();
}

/* 正式运动任务入口，保留20ms周期和超期让出CPU的处理，不另建测试任务。 */
void Runmap_task(void *pvParameters)
{
    TickType_t last = xTaskGetTickCount();
    (void)pvParameters;
    PID_Ctrl_Init();
    for (;;)
    {
        Runmap_Update();
        if ((xTaskGetTickCount() - last) >= pdMS_TO_TICKS(RUNMAP_CONTROL_PERIOD_MS))
        {
            runmap_overrun_count++;
            last = xTaskGetTickCount();
        }
        vTaskDelayUntil(&last, pdMS_TO_TICKS(RUNMAP_CONTROL_PERIOD_MS));
    }
}

#if ROSE_DEBUG_OLED
/* 只限制显示字段，不更改控制数值，超出字段显示---，避免截断或换行。 */
static void Runmap_Format(char *text, size_t size, float value, unsigned width,
                          unsigned decimals, float maximum)
{
    if (value != value || fabsf(value) > maximum)
        snprintf(text, size, "%*s", (int)width, "---");
    else snprintf(text, size, "%+*.*f", (int)width, (int)decimals, value);
}

/* 待机专用IMU观察页，只由OLED任务调用；频率取实际解码的新角度帧，不假定设定已生效。
 * 6x12字模五行，每行最长20字符，含负数、999Hz和最大帧龄也不换行。
 */
static void Runmap_RenderImuReady(void)
{
    static uint32_t sample_tick, sample_sequence, frequency;
    IMUFeedback imu;
    uint32_t now, elapsed, age;
    char line[24], value[12];
    IMU_GetFeedback(&imu);
    now = HAL_GetTick();
    elapsed = now - sample_tick;
    if (elapsed >= 1000U)
    {
        frequency = (uint32_t)((imu.angle_sequence - sample_sequence) * 1000.0f / elapsed);
        if (frequency > 999U) frequency = 999U;
        sample_sequence = imu.angle_sequence;
        sample_tick = now;
    }
    switch (IMU_GetBootCalState())
    {
    case IMU_BOOT_WAIT_ARM: OLED_show_line(0U, "IMU WAIT ARM"); break;
    case IMU_BOOT_WAIT: OLED_show_line(0U, "IMU WAIT STILL"); break;
    case IMU_BOOT_COLLECT: OLED_show_line(0U, "IMU CAL"); break;
    case IMU_BOOT_VERIFY: OLED_show_line(0U, "IMU CHECK"); break;
    case IMU_BOOT_FAILED: OLED_show_line(0U, "IMU ERR"); break;
    default: OLED_show_line(0U, imu.angle_sequence ? "HWT101 READY" : "HWT101 NO DATA"); break;
    }
    if (imu.angle_sequence)
    {
        Runmap_Format(value, sizeof(value), imu.yaw_deg, 7U, 2U, 180.0f);
        snprintf(line, sizeof(line), "A:%s DEG", value);
    }
    else snprintf(line, sizeof(line), "A:--- DEG");
    OLED_show_line(1U, line);
    if (imu.rate_sequence)
    {
        Runmap_Format(value, sizeof(value), imu.rate_deg_s, 7U, 1U, 2000.0f);
        snprintf(line, sizeof(line), "W:%s DEG/S", value);
    }
    else snprintf(line, sizeof(line), "W:--- DEG/S");
    OLED_show_line(2U, line);
    if (imu.angle_sequence)
    {
        age = now - imu.angle_tick_ms;
        if (age > 9999U) age = 9999U;
        snprintf(line, sizeof(line), "F:%3luHz AGE:%4lums", (unsigned long)frequency, (unsigned long)age);
    }
    else snprintf(line, sizeof(line), "F:  0Hz AGE:----ms");
    OLED_show_line(3U, line);
    snprintf(line, sizeof(line), "S:%lu", (unsigned long)imu.angle_sequence);
    OLED_show_line(4U, line);
}

/* 128x64、6x12字模：五行各不超过21字符；X/Y与H均为融合估算，不是地面真值。 */
void Runmap_OLED_Render(void)
{
    RunmapStatus s;
    char line[32], a[12], b[12];
    char speed_label = 'V';
    unsigned step, start_zone;
    float range = 0.0f, display_rpm;
    const char *name;
    Runmap_GetStatus(&s);
    if (s.state == RUNMAP_READY)
    {
        Runmap_RenderImuReady();
        return;
    }
    start_zone = s.route_id == RUNMAP_ROUTE_START1 ? 1U : 2U;
    name = s.state == RUNMAP_QR_WAIT ? "QR" : s.state == RUNMAP_ARM_WAIT ? "ARM" :
           s.state == RUNMAP_READY ? "READY" : s.state == RUNMAP_WAIT ? "WAIT" :
           s.state == RUNMAP_FORWARD ? "FWD" : s.state == RUNMAP_PAUSE ? "PAUSE" :
           s.state == RUNMAP_TURN ? "TURN" : s.state == RUNMAP_DONE ? "DONE" :
           s.state == RUNMAP_SETTLE ? "SETTL" : s.state == RUNMAP_TURN_TRIM ? "TRIM" : "STOP";
    if (s.state == RUNMAP_PAUSE) name = active_leg.label;
    if (s.state == RUNMAP_FORWARD && s.axis == RUNMAP_LATERAL)
        name = s.speed_rpm < 0.0f ? "RIGHT" : "LEFT";
    else if (s.state == RUNMAP_FORWARD && s.speed_rpm < 0.0f) name = "BACK";
    if (s.state == RUNMAP_FORWARD)
    {
        if (s.drive_phase == RUNMAP_DRIVE_FEEDBACK_WAIT) name = "FB";
        else if (s.drive_phase == RUNMAP_DRIVE_ALIGN) name = "AXIS";
        else if (s.drive_phase == RUNMAP_DRIVE_APPROACH) name = "SLOW";
    }
    /* 转弯时显示旋转输出，避免把平移速度0误看成四轮已经停转。 */
    display_rpm = s.speed_rpm;
    if (s.state == RUNMAP_TURN)
    {
        speed_label = 'U';
        display_rpm = 0.0f;
        if (Run) display_rpm = imu_pid.out;
    }
    else if (s.state == RUNMAP_TURN_TRIM)
    {
        speed_label = 'U';
        display_rpm = RUNMAP_TURN_TRIM_RPM;
        if (trim_ccw) display_rpm = -display_rpm;
    }
    Runmap_Format(a, sizeof(a), display_rpm, 6U, 1U, 999.9f);
    if (s.state != RUNMAP_READY)
    {
        step = s.step_index < s.route_count ? s.step_index + 1U : s.route_count;
        snprintf(line, sizeof(line), "%u:%02u %.5s %c:%s", start_zone, step, name, speed_label, a);
    }
    else snprintf(line, sizeof(line), "%u:%s V:%s", start_zone, name, a);
    OLED_show_line(0U, line);
    if (s.pose_valid)
    {
        Runmap_Format(a, sizeof(a), s.x_mm, 6U, 0U, 9999.0f);
        Runmap_Format(b, sizeof(b), s.y_mm, 6U, 0U, 9999.0f);
    }
    else { snprintf(a, sizeof(a), "%6s", "---"); snprintf(b, sizeof(b), "%6s", "---"); }
    snprintf(line, sizeof(line), "X:%s Y:%s", a, b); OLED_show_line(1U, line);
    Runmap_Format(a, sizeof(a), s.goal_x_mm, 6U, 0U, 9999.0f);
    Runmap_Format(b, sizeof(b), s.goal_y_mm, 6U, 0U, 9999.0f);
    snprintf(line, sizeof(line), "GX:%s GY:%s", a, b);
    OLED_show_line(2U, line);
    if (s.pose_valid) Runmap_Format(a, sizeof(a), s.heading_deg, 6U, 1U, 180.0f);
    else snprintf(a, sizeof(a), "%6s", "---");
    Runmap_Format(b, sizeof(b), s.goal_heading_deg, 6U, 1U, 180.0f);
    snprintf(line, sizeof(line), "H:%s T:%s", a, b); OLED_show_line(3U, line);
    if (s.pose_valid)
    {
        float dx = s.goal_x_mm - s.x_mm, dy = s.goal_y_mm - s.y_mm;
        range = sqrtf(dx * dx + dy * dy);
        Runmap_Format(a, sizeof(a), Runmap_Wrap(s.goal_heading_deg - s.heading_deg), 6U, 1U, 180.0f);
    }
    else snprintf(a, sizeof(a), "%6s", "---");
    if (s.final_valid && s.state != RUNMAP_FORWARD && s.state != RUNMAP_TURN)
    {
        Runmap_Format(b, sizeof(b), s.final_mm, 6U, 0U, 99999.0f);
        snprintf(line, sizeof(line), "E:%s DF:%s", a, b);
    }
    else
    {
        if (s.pose_valid) Runmap_Format(b, sizeof(b), range, 6U, 0U, 9999.0f);
        else snprintf(b, sizeof(b), "%6s", "---");
        snprintf(line, sizeof(line), "E:%s D:%s", a, b);
    }
    OLED_show_line(4U, line);
}
#endif
