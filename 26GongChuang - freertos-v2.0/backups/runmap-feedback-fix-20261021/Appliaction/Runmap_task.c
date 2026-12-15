/**
 * @file Runmap_task.c
 * @brief 正式跑图入口：前进到点 -> 原Motor_Turn(-90) -> 循环。
 * @note 直行用速度模式+编码器计程+原航向环，不加横向环或运动超时。
 */
#include "Runmap_task.h"
#include "Stepcontrol_task.h"
#include <limits.h>

/* 原F3的300000计数按80mm/51200计数每圈换算为1472.62mm，先只改这三个运行参数。 */
float runmap_distance_mm = 800.0f; // 每段前进目标距离，可先改短距离试车
float runmap_speed_rpm = 70.0f;      // 成功航向测试的速度，现航向接口上限100RPM
float runmap_turn_deg = -90.0f;     // 不改变原转弯参数及正负号含义
/* 到点动作本身的参数，不是额外的运动超时/故障限制。 */
static const float slowdown_mm = 150.0f; // 剩余150mm内按距离降低速度
static const float approach_rpm = 10.0f; // 末段低速，避免速度无限趋近0而到不了点
static const float arrival_mm = 5.0f;   // 剩余<=5mm发零速，不代表对地精度保证
static const uint32_t pause_ms = 200U;  // 停车后短暂等待再换动作，不是运动超时

volatile uint32_t runmap_overrun_count = 0U;
static RunmapStatus route; // 静态区默认清零，state=RUNMAP_READY
static volatile uint8_t command; // 1开始，2停止，只有本任务消费请求
static RunmapState after_pause;
static int32_t start_position[4];
static uint32_t last_batch, pause_tick;
static uint8_t distance_tracking;

/* 按键只投递请求，不在高优先级按键任务中等待CAN。 */
void Runmap_RequestStart(void)
{
    taskENTER_CRITICAL();
    if (command != 2U) command = 1U;
    taskEXIT_CRITICAL();
}

/* STOP优先，避免同周期KEY1覆盖停轮请求。 */
void Runmap_RequestStop(void)
{
    taskENTER_CRITICAL();
    command = 2U;
    taskEXIT_CRITICAL();
}

/* 角差统一到正负180度，只用于目标和显示，不改变原角度环。 */
static float Runmap_Wrap(float angle)
{
    while (angle > 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

/* 正确处理int32编码器回绕，一段位移小于半个计数范围。 */
static int64_t Runmap_CountDelta(int32_t now, int32_t origin)
{
    int64_t delta = (int64_t)now - origin;
    if (delta > INT32_MAX) delta -= 4294967296LL;
    else if (delta < INT32_MIN) delta += 4294967296LL;
    return delta;
}

/* 新四轮批次才计程：前进时ID1/2反馈负、ID3/4正，四轮平均抵消理想旋转分量。 */
static void Runmap_ReadDistance(void)
{
    StepcontrolPositionBatch batch;
    const int8_t sign[4] = {-1, -1, +1, +1};
    int64_t counts = 0;
    uint8_t i;
    if (!distance_tracking || Stepcontrol_GetPositionBatch(&batch) != HAL_OK ||
        batch.number == last_batch) return;
    last_batch = batch.number;
    for (i = 0U; i < 4U; i++)
        counts += sign[i] * Runmap_CountDelta(batch.position[i], start_position[i]);
    route.distance_mm = (float)counts * (3.1415926536f * 80.0f / (51200.0f * 4.0f));
    if (route.state != RUNMAP_FORWARD)
    {
        route.final_mm = route.distance_mm;
        route.final_target_mm = route.target_mm;
        route.final_valid = 1U;
    }
}

/* 每段只锁定一次位置和航向，等一批新反馈建立原点，不使用运动等待超时。 */
static void Runmap_BeginStraight(void)
{
    StepcontrolPositionBatch batch;
    if (Stepcontrol_GetPositionBatch(&batch) != HAL_OK || batch.number == last_batch) return;
    if (HeadingHold_StartCurrent() != HAL_OK) return;
    memcpy(start_position, batch.position, sizeof(start_position));
    last_batch = batch.number;
    route.target_mm = runmap_distance_mm;
    route.distance_mm = 0.0f;
    route.target_yaw_deg = Xreadangle.Yaw;
    route.speed_rpm = 0.0f;
    route.state = RUNMAP_FORWARD;
    distance_tracking = 1U;
}

/* 退出航向控制并给四轮零速，短暂保留计程以记录减速滑行。 */
static void Runmap_Stop(void)
{
    HeadingHold_Stop();
    Run = 0;
    route.speed_rpm = 0.0f;
    route.state = RUNMAP_STOPPED;
    pause_tick = HAL_GetTick();
    if (distance_tracking)
    {
        route.final_mm = route.distance_mm;
        route.final_target_mm = route.target_mm;
        route.final_valid = 1U;
    }
}

/* 到点停一下再转弯，转完停一下再直行，后续工位动作可在相应分支扩展。 */
static void Runmap_BeginPause(RunmapState next)
{
    HeadingHold_Stop();
    route.speed_rpm = 0.0f;
    route.state = RUNMAP_PAUSE;
    after_pause = next;
    pause_tick = HAL_GetTick();
    if (distance_tracking)
    {
        route.final_mm = route.distance_mm;
        route.final_target_mm = route.target_mm;
        route.final_valid = 1U;
    }
}

/**
 * @brief 每20ms推进一步，将来的点位/动作顺序在本函数编排。
 * @note 分支很快返回，不用while等待到点，同一周期只有一个状态发运动指令。
 */
void Runmap_Update(void)
{
    uint8_t request;
    float remaining, speed;
    StepcontrolPositionBatch batch;
    taskENTER_CRITICAL();
    request = command;
    command = 0U;
    taskEXIT_CRITICAL();

    Runmap_ReadDistance();
    if (request == 2U) { Runmap_Stop(); return; }
    if (request == 1U && (route.state == RUNMAP_READY || route.state == RUNMAP_STOPPED))
    {
        /* KEY2后再KEY1从当前位置重走一段，不续接中断的转弯。 */
        distance_tracking = 0U;
        if (Stepcontrol_GetPositionBatch(&batch) == HAL_OK) last_batch = batch.number;
        route.state = RUNMAP_WAIT;
    }

    switch (route.state)
    {
    case RUNMAP_WAIT:
        Runmap_BeginStraight();
        break;
    case RUNMAP_FORWARD:
        remaining = route.target_mm - route.distance_mm;
        if (remaining <= arrival_mm)
        {
            route.completed_legs++;
            Runmap_BeginPause(RUNMAP_TURN); // 到达点位，以后需要的工位动作可从这里插入
            break;
        }
        speed = runmap_speed_rpm;
        if (remaining < slowdown_mm)
        {
            speed *= remaining / slowdown_mm;
            if (speed < approach_rpm) speed = approach_rpm;
            if (speed > runmap_speed_rpm) speed = runmap_speed_rpm;
        }
        route.speed_rpm = speed;
        if (HeadingHold_UpdateForward(speed) != HAL_OK) Runmap_Stop();
        break;
    case RUNMAP_PAUSE:
        if ((uint32_t)(HAL_GetTick() - pause_tick) >= pause_ms)
        {
            distance_tracking = 0U;
            Run = 0;
            if (after_pause == RUNMAP_TURN)
                route.target_yaw_deg = Runmap_Wrap(Xreadangle.Yaw - runmap_turn_deg);
            route.state = after_pause;
        }
        break;
    case RUNMAP_TURN:
        /* 不改原角度环和-90参数，转完后重新锁定下一段航向及编码器原点。 */
        if (Motor_Turn(runmap_turn_deg)) Runmap_BeginPause(RUNMAP_WAIT);
        break;
    case RUNMAP_STOPPED:
        if ((uint32_t)(HAL_GetTick() - pause_tick) >= pause_ms) distance_tracking = 0U;
        break;
    default: // READY上电待机，不自动发车，也没有运动超时条件
        break;
    }
}

/* 只读快照：实时distance_mm可在Watch看，OLED只显示停车后的final_mm。 */
void Runmap_GetStatus(RunmapStatus *status)
{
    if (status == NULL) return;
    taskENTER_CRITICAL();
    *status = route;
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
        if ((xTaskGetTickCount() - last) >= pdMS_TO_TICKS(20U))
        {
            runmap_overrun_count++;
            last = xTaskGetTickCount();
        }
        vTaskDelayUntil(&last, pdMS_TO_TICKS(20U));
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

/* 128x64、6x12字模，五行最长18字符；DF为上一段停车估算距离，不是实时距离。 */
void Runmap_OLED_Render(void)
{
    RunmapStatus s;
    char line[32], a[12], b[12];
    float actual = Xreadangle.Yaw, target, correction = 0.0f, right = 0.0f, left = 0.0f;
    const char *name;
    Runmap_GetStatus(&s);
    name = s.state == RUNMAP_READY ? "READY" : s.state == RUNMAP_WAIT ? "WAIT" :
           s.state == RUNMAP_FORWARD ? "FWD" : s.state == RUNMAP_PAUSE ? "PAUSE" :
           s.state == RUNMAP_TURN ? "TURN" : "STOP";
    target = (s.state == RUNMAP_READY || s.state == RUNMAP_WAIT) ? actual : s.target_yaw_deg;
    if (s.state == RUNMAP_FORWARD)
    {
        correction = HeadingHold_GetCorrection();
        HeadingHold_GetWheelTargets(&right, &left);
    }
    else if (s.state == RUNMAP_TURN)
    {
        correction = imu_pid.out;
        right = -correction; left = correction; // 原转弯方向分配，推动整车前进为正
    }
    Runmap_Format(a, sizeof(a), s.speed_rpm, 6U, 1U, 999.9f);
    snprintf(line, sizeof(line), "%s V:%s", name, a); OLED_show_line(0U, line);
    Runmap_Format(a, sizeof(a), target, 6U, 1U, 999.9f);
    Runmap_Format(b, sizeof(b), actual, 6U, 1U, 999.9f);
    snprintf(line, sizeof(line), "T:%s A:%s", a, b); OLED_show_line(1U, line);
    Runmap_Format(a, sizeof(a), Runmap_Wrap(target - actual), 6U, 1U, 999.9f);
    Runmap_Format(b, sizeof(b), correction, 6U, 1U, 999.9f);
    snprintf(line, sizeof(line), "E:%s U:%s", a, b); OLED_show_line(2U, line);
    if (s.final_valid) Runmap_Format(a, sizeof(a), s.final_mm, 6U, 0U, 99999.0f);
    else snprintf(a, sizeof(a), "%6s", "---");
    Runmap_Format(b, sizeof(b), s.final_valid ? s.final_target_mm : runmap_distance_mm, 6U, 0U, 99999.0f);
    snprintf(line, sizeof(line), "DF:%s/%smm", a, b); OLED_show_line(3U, line);
    Runmap_Format(a, sizeof(a), right, 6U, 1U, 999.9f);
    Runmap_Format(b, sizeof(b), left, 6U, 1U, 999.9f);
    snprintf(line, sizeof(line), "R:%s L:%s", a, b); OLED_show_line(4U, line);
}
#endif
