#include "Arm_link_task.h"
#include "Runmap_task.h"
#include "arm_chassis_link.h"
#include "imu_feedback.h"
#include "IMU_boot_cal.h"

static LinkRx arm_rx;
static LinkDecoder decoder;
static uint32_t task_id;
static uint8_t idle_seen, route_started, completed;
/* 通信任务写，IMU任务只读。先保存心跳时刻，再发布就绪标志。 */
static volatile uint32_t arm_idle_tick;
static volatile uint8_t arm_idle_current;
static volatile uint32_t setup_still_tick;
static volatile uint8_t setup_still_seen;

uint8_t ChassisArmLink_IsArmReady(void)
{
    uint32_t now = HAL_GetTick();
    return (arm_idle_current && now - arm_idle_tick <= LINK_FRESH_MS) ||
           (setup_still_seen && now - setup_still_tick <= LINK_FRESH_MS);
}

/* ID=0的空闲帧通知机械臂刷新串口屏。工作中的工位号仍用原含义。 */
static uint8_t ChassisArmLink_ImuStage(IMUBootCalState state)
{
    switch (state)
    {
    case IMU_BOOT_WAIT_ARM: return LINK_IMU_WAIT_ARM;
    case IMU_BOOT_COLLECT: return LINK_IMU_CAL;
    case IMU_BOOT_VERIFY: return LINK_IMU_CHECK;
    case IMU_BOOT_READY: return LINK_IMU_OK;
    case IMU_BOOT_FAILED: return LINK_IMU_ERR;
    default: return LINK_IMU_WAIT;
    }
}

void ChassisArmLink_Rx(uint8_t *buffer, uint16_t size)
{
    Link_Push(&arm_rx, buffer, size);
}

/* 收到相同任务号的重发只响应已有进度，绝不再次发车。 */
static void ChassisArmLink_Receive(uint8_t type, uint32_t id, uint8_t station, const RunmapStatus *status)
{
    if (type == LINK_SETUP_STILL && id == 0U)
    {
        /* 空闲校准可等待台架机械臂归位，正式发车仍只接受 LINK_IDLE。 */
        setup_still_tick = HAL_GetTick();
        setup_still_seen = 1U;
        return;
    }
    if (type == LINK_DRIVE_START)
    {
        if (station == 0U && (!task_id || completed) && setup_still_seen &&
            HAL_GetTick() - setup_still_tick <= LINK_FRESH_MS)
            Runmap_StartDrive(id, 0U);
        else if (station != 0U && task_id && !completed &&
                 status->state == RUNMAP_ARM_WAIT && status->arm_station == station)
            Runmap_StartDrive(id, station);
        return;
    }
    if (type == LINK_DRIVE_SPEED)
    {
        Runmap_SetDriveSpeed(station, (int8_t)id, (int8_t)(id >> 8), (int8_t)(id >> 16));
        return;
    }
    if (type == LINK_DRIVE_FINISH)
    {
        Runmap_FinishDrive(id);
        return;
    }
    if (type == LINK_SETUP_MOVE)
    {
        if ((!task_id || completed) && setup_still_seen &&
            HAL_GetTick() - setup_still_tick <= LINK_FRESH_MS)
            Runmap_RequestNudge(id, station & 0x0FU, station >> 4);
        return;
    }
    if (type == LINK_SETUP_STOP)
    {
        Runmap_StopNudge(id);
        return;
    }
    if (id == 0U && (type == LINK_IDLE || type == LINK_NOT_READY))
    {
        if (type == LINK_IDLE)
        {
            arm_idle_tick = HAL_GetTick();
            arm_idle_current = 1U;
            if (!task_id || completed) idle_seen = 1U;
        }
        else
            arm_idle_current = 0U;
        return;
    }
    if ((type == LINK_START || type == LINK_START_ROUTE1) &&
        id != 0U && id != task_id && idle_seen && (!task_id || completed))
    {
        RunmapRouteId route_id = RUNMAP_ROUTE_START2;
        if (type == LINK_START_ROUTE1) route_id = RUNMAP_ROUTE_START1;
        if (!Runmap_RequestArmStart(route_id)) return;

        task_id = id;
        idle_seen = 0U;
        route_started = 0U;
        completed = 0U;
        return;
    }
    /* STOP可能比首个START先到。记住取消号，避免后到的旧START发车。 */
    if (type == LINK_STOP && id != 0U && id != task_id && (!task_id || completed) &&
        (status->state == RUNMAP_READY || status->state == RUNMAP_DONE))
    {
        task_id = id;
        idle_seen = 0U;
        route_started = 0U;
        completed = 1U;
        return;
    }
    if (id == 0U || id != task_id || completed) return;
    if (type == LINK_STOP && status->state != RUNMAP_STOPPED)
        Runmap_RequestStop();
    /* 只在扫码等待状态接收工位0放行，重复报文不能跳过后续路段。 */
    if (type == LINK_QR_READY && station == 0U && status->state == RUNMAP_QR_WAIT)
        Runmap_RequestQrFinish();
    if (type == LINK_TRAVEL_READY && station == status->arm_station)
        Runmap_RequestArmFinish();
}

void ChassisArmLink_Task(void *argument)
{
    uint32_t last_tx = HAL_GetTick() - LINK_PERIOD_MS;
    (void)argument;
    for (;;)
    {
        RunmapStatus status;
        uint8_t byte, type, station;
        uint32_t id;
        Runmap_GetStatus(&status);
        if (task_id && status.arm_coordinated) route_started = 1U;
        if (route_started && !status.arm_coordinated && status.state == RUNMAP_DONE) completed = 1U;
        while (Link_Pop(&arm_rx, &byte))
            if (Link_Decode(&decoder, byte, &type, &id, &station))
                ChassisArmLink_Receive(type, id, station, &status);

        if (HAL_GetTick() - last_tx >= LINK_PERIOD_MS)
        {
            IMUBootCalState imu_state = IMU_GetBootCalState();
            last_tx = HAL_GetTick();
            id = task_id;
            if (completed && !idle_seen) type = LINK_DONE;
            else if (!task_id || completed)
            {
                id = 0U;
                type = LINK_NOT_READY;
                if (imu_state == IMU_BOOT_READY && idle_seen &&
                    (status.state == RUNMAP_READY || status.state == RUNMAP_DONE ||
                                  status.state == RUNMAP_STOPPED))
                    type = LINK_IDLE;
            }
            else if (status.state == RUNMAP_QR_WAIT) type = LINK_QR_WAIT;
            else if (status.state == RUNMAP_ARM_WAIT) type = LINK_PARKED;
            else if (status.state == RUNMAP_STOPPED && status.arm_stop_confirmed) type = LINK_STOPPED;
            else if (status.arm_coordinated && status.state == RUNMAP_FORWARD && status.arm_prepare &&
                     status.drive_phase == RUNMAP_DRIVE_APPROACH) type = LINK_PREPARE;
            else if (route_started) type = LINK_ACTIVE;
            else
            {
                id = 0U;
                type = LINK_NOT_READY;
            }
            station = status.arm_station;
            if (id == 0U) station = ChassisArmLink_ImuStage(imu_state);
            else if (type == LINK_QR_WAIT) station = 0U;
            Link_Send(&huart1, type, id, station);
            uint8_t setup_result;
            uint32_t setup_id = Runmap_NudgeStatus(&setup_result);
            if (setup_id) Link_Send(&huart1, LINK_SETUP_STATUS, setup_id, setup_result);
            if (((!task_id || completed) && Runmap_CanNudge()) ||
                (task_id && !completed && status.state == RUNMAP_ARM_WAIT))
                Link_Send(&huart1, LINK_SETUP_READY, setup_id, 2U);
            if (id == 0U && station >= LINK_IMU_CHECK && station <= LINK_IMU_ERR)
            {
                /* 单独发显示数据，保留原空闲握手和任务工位字段；链路重连后会收到同一结果。 */
                uint32_t span_mdeg = IMU_GetBootSpanMdeg();
                if (span_mdeg <= LINK_IMU_SPAN_MAX_MDEG)
                    Link_Send(&huart1, LINK_IMU_SPAN, span_mdeg, station);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10U));
    }
}
