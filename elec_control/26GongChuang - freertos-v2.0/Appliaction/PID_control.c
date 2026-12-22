/**
 * @file    PID_control.c
 * @brief   PID控制层：原地转弯角度环，以及前后/横移共用的平移航向保持环
 */
 
#include "PID_control.h"
#include "imu_feedback.h"
#include <float.h>
static uint8_t HeadingHold_ImuFresh(void); // 转弯与平移共用同一个角度数据有效性判断

pid_type_def imu_pid;                      	 // 角度环 PID 结构体
float imu_params[3] = {TURN_KP, 0.0f, TURN_KD}; // 原地转弯用PD，I固定为0
pid_type_def heading_hold_pid;                // 前后/横移共用同一个航向PID，与原地转弯角度环分开
/* 实测顺时针角度减小；负Kp配合下方四轮速度分配形成航向负反馈。 */
/* 地图直行与横移统一使用这一组参数；修改它会同时影响两种运动，不另设横移参数。 */
float heading_hold_params[3] = {HEADING_HOLD_KP, 0.0f, HEADING_HOLD_KD}; // 直行和横移共用PD
float Yaw_now = 0;                           // 当前偏航角（每周期从 HWT101 读取更新）


static uint8_t pid_init_done = 0;         // 标记 PID 是否已初始化（只初始化一次）
void PID_Ctrl_Init()
{
    /* 仅初始化一次：避免重复调用把积分项清零 */
    if (!pid_init_done)
    {
        /* 复用通用PID，两个底盘控制环的积分输出固定为0。 */
        PID_init(&imu_pid, PID_POSITION, imu_params, TURN_MAX_RPM, 0.0f);
        PID_init(&heading_hold_pid, PID_POSITION, heading_hold_params,
                 HEADING_HOLD_MAX_TURN_RPM, 0.0f);
        pid_init_done = 1;
    }
}



int Run = 0;							  // 转弯状态机标志：0 = 空闲，可发起新转弯；1 = 正在转弯 
/**
 * @brief  麦轮原地转弯（角度环闭环），用法详见 PID_control.h
 * @param  Turn_angle 旋转度数 -180° ~ +180°
 * @retval 0 = 转弯中；1 = 角差到位且已发送零速；-1 = 数据失效/发送失败
 * @note 兼容相对转角调用；地图统一使用下方Motor_TurnTo固定目标接口。
 */
int Motor_Turn(float Turn_angle)
{
    static float relative_target;
    if (Turn_angle!=Turn_angle || fabsf(Turn_angle)>180.0f)
    { Run=0; Motor_Stop(); return -1; } // 相对角必须有限，避免非法数进入角度折返循环
    if (!Run)
    {
        relative_target=Xreadangle.Yaw-Turn_angle;
        while (relative_target>180.0f) relative_target-=360.0f;
        while (relative_target< -180.0f) relative_target+=360.0f;
    }
    return Motor_TurnTo(relative_target);
}

/* 固定目标+原角度PID；仅在未到位且输出过小时，按角差方向补到最小转弯轮速。 */
int Motor_TurnTo(float target_yaw_deg)
{
    static float target;
    IMUFeedback feedback;
    float error;
    int finish = 0;
    uint32_t now;
    IMU_GetFeedback(&feedback);
    now=HAL_GetTick(); // 先取快照再读当前时刻，避免任务切换后新帧时间比now还大
    /* 只需要有效已解码角度；角速度仍可观察，但不参与转弯开始或结束判定。 */
    if (!HeadingHold_ImuFresh() || !feedback.angle_sequence ||
        (uint32_t)(now-feedback.angle_tick_ms)>HEADING_HOLD_IMU_TIMEOUT_MS ||
        target_yaw_deg!=target_yaw_deg || fabsf(target_yaw_deg)>180.0f)
    {
        Run=0; PID_clear(&imu_pid); Motor_Stop(); return -1;
    }
    PID_Ctrl_Init();
    Yaw_now=feedback.yaw_deg;
    if (!Run) target = target_yaw_deg;
    error = target - Yaw_now;
    if (error > 180.0f) error -= 360.0f;
    else if (error < -180.0f) error += 360.0f;
    if (!Run)
    {
        PID_clear(&imu_pid);
        /* 首拍误差作为D项的初始样本，目标跳变和上一次转弯残差不产生微分冲击。 */
        imu_pid.error[0] = error;
        Run = 1;
    }
    /* 以0和最短角差计算，输出上限仍由原PID的TURN_MAX_RPM限制。 */
    PID_calc(&imu_pid,0.0f,error);
    if (fabsf(error)<=RUNMAP_SETTLE_YAW_DEG)
    {
        imu_pid.out=0.0f; // 到位优先：最小轮速不能把停车时的0又抬高
        finish=1;
    }
    else if (fabsf(imu_pid.out)<TURN_MIN_RPM)
    {
        /* 当前适配：负输出逆时针、正输出顺时针；小输出（含0）朝减小角差的方向补角。
         * TURN_MIN_RPM须在0~TURN_MAX_RPM内；0表示停用此补偿，不新增时间/次数参数。 */
        imu_pid.out=error>0.0f ? -TURN_MIN_RPM : TURN_MIN_RPM;
    }
    if ((finish ? Motor_Stop() : Motor_RotateAtRpm(imu_pid.out)) != HAL_OK)
    {
        Run=0;
        PID_clear(&imu_pid);
        Motor_Stop();
        return -1; // 不推进下一段；Runmap处理零速发送失败后的补发
    }
    return finish;
}

/**
 * @brief  按角度环输出驱动 4 个麦轮原地旋转（左右侧对转）
 * @param  out 有符号输出：>0 时右侧(01/02)正转、左侧(03/04)反转，
 *             实际转向与符号的对应关系以实测为准
 * 
 * 原地旋转的轮子分配：右侧(01/02) 与 左侧(03/04) 对转。
 * 使用已验证的X型轮组分配，不改对角配对；本次不处理旋转中心平移。
 */
HAL_StatusTypeDef Motor_RotateAtRpm(float out)
{
    fp32 speed = fabsf(out);
    HAL_StatusTypeDef status;

    u8 dir_right = (out >= 0) ? 0 : 1;       // 右侧电机方向
    u8 dir_left  = (out >= 0) ? 0 : 1;       // 左侧电机方向

    /* 注意：每条命令内部有 2ms 延时，4 条共约 8ms；
       调用 Motor_Turn 的任务周期建议 ≥ 10ms */
	
    status = StepMotor_SpeedMode_Run(MOTOR_FR, dir_right, 1, speed); // 01 右上
    if (status == HAL_OK) status = StepMotor_SpeedMode_Run(MOTOR_RR, dir_right, 1, speed);
    if (status == HAL_OK) status = StepMotor_SpeedMode_Run(MOTOR_RL, dir_left,  1, speed);
    if (status == HAL_OK) status = StepMotor_SpeedMode_Run(MOTOR_FL, dir_left,  1, speed);
    return status; // 任一轮失败后不再继续发送本组非零速度
}

/* 使用与主转弯相同的轮组映射，补角轮速独立于角度PID。 */
HAL_StatusTypeDef Motor_TrimHeading(uint8_t ccw)
{
    return Motor_RotateAtRpm(ccw ? -RUNMAP_TURN_TRIM_RPM : RUNMAP_TURN_TRIM_RPM);
}

/* 四轮零速都尝试发送，任一轮失败就返回失败；不要因前一轮失败漏发其余轮。 */
HAL_StatusTypeDef Motor_Stop(void)
{
    HAL_StatusTypeDef result = HAL_OK, status;
    u8 addr;
    for (addr = MOTOR_FR; addr <= MOTOR_FL; addr++)
    {
        status = StepMotor_SpeedMode_Run(addr, 0, 4, 0);
        if (status != HAL_OK) result = status;
    }
    return result; // 仅代表四条指令发送结果，不是驱动器执行确认或物理静止证明
}

/* 前后/横移共用同一份航向状态；每段开始重新锁定目标并清除历史误差。 */
static uint8_t heading_hold_active = 0U;
static float heading_hold_target_deg = 0.0f;
static float heading_hold_error_deg = 0.0f;
static float heading_hold_correction_rpm = 0.0f; // 最终差速修正量，供OLED读取
static float heading_hold_right_rpm = 0.0f; // 右侧ID1/2下发目标RPM，不是反馈实测值
static float heading_hold_left_rpm = 0.0f;  // 左侧ID3/4下发目标RPM，不是反馈实测值
static float heading_hold_planar_wheels[4]; // 基础横移/倒退时的四轮有符号目标，供调试

/**
 * @brief  检查HWT101是否持续提供有效角度，避免断线时沿用旧角度继续行驶
 */
static uint8_t HeadingHold_ImuFresh(void)
{
    return (IMU_AngleValid != 0U &&
            (uint32_t)(HAL_GetTick() - IMU_LastAngleTick) <= HEADING_HOLD_IMU_TIMEOUT_MS);
}

/**
 * @brief  锁定目标航向并清除本控制器的历史误差
 * @param  target_yaw_deg HWT101坐标系中的目标角度，范围-180°~180°
 */
HAL_StatusTypeDef HeadingHold_Start(float target_yaw_deg)
{
    if (target_yaw_deg != target_yaw_deg ||
        target_yaw_deg < -180.0f || target_yaw_deg > 180.0f ||
        HeadingHold_ImuFresh() == 0U)
        return HAL_ERROR;

    PID_Ctrl_Init();                 // 与原角度环统一初始化，且只初始化一次
    PID_clear(&heading_hold_pid);   // 新路段只清历史误差，不重新创建PID
    heading_hold_target_deg = target_yaw_deg;
    heading_hold_error_deg = 0.0f;
    heading_hold_correction_rpm = 0.0f;
    heading_hold_active = 1U;
    return HAL_OK;
}

/**
 * @brief  锁定当前朝向；仅在准备开始一段直行时调用一次
 */
HAL_StatusTypeDef HeadingHold_StartCurrent(void)
{
    if (HeadingHold_ImuFresh() == 0U)
        return HAL_ERROR;
    return HeadingHold_Start(Xreadangle.Yaw);
}

/**
 * @brief  前进速度与航向修正合成，供后续速度模式直行任务周期调用
 * @note   实测前进方向为ID1/2方向1、ID3/4方向0；HWT101顺时针减小、逆时针增大。
 *         目标角大于当前角时，负Kp产生负修正量：右侧加速、左侧减速，逆时针纠偏。
 */
HAL_StatusTypeDef HeadingHold_UpdateForward(float forward_rpm)
{
    float yaw;
    float correction;
    float correction_limit;
    float right_rpm;
    float left_rpm;
    HAL_StatusTypeDef status;

    if (heading_hold_active == 0U)
        return HAL_ERROR;

    /* 基础RPM由跑图决定；这里只拒绝NaN、无穷大及错误方向，不另设运行速度上限。 */
    if (forward_rpm != forward_rpm || forward_rpm < 0.0f ||
        forward_rpm > FLT_MAX || HeadingHold_ImuFresh() == 0U)
    {
        HeadingHold_Stop(); // 参数或IMU异常时停止，不继续使用过期数据
        return HAL_ERROR;
    }

    if (forward_rpm == 0.0f)
    {
        heading_hold_correction_rpm = 0.0f;
        heading_hold_right_rpm = heading_hold_left_rpm = 0.0f;
        memset(heading_hold_planar_wheels, 0, sizeof(heading_hold_planar_wheels));
        return Motor_Stop(); // 零速发送失败也必须上报，不能伪装成成功
    }

    yaw = Xreadangle.Yaw;
    heading_hold_error_deg = heading_hold_target_deg - yaw;
    if (heading_hold_error_deg > 180.0f) heading_hold_error_deg -= 360.0f;
    else if (heading_hold_error_deg < -180.0f) heading_hold_error_deg += 360.0f;

    /* 合并限幅：取固定上限与基础转速一半中的较小值，仅由PID内部限幅一次。 */
    correction_limit = forward_rpm * HEADING_HOLD_CORRECTION_RATIO;
    if (correction_limit > HEADING_HOLD_MAX_TURN_RPM)
        correction_limit = HEADING_HOLD_MAX_TURN_RPM;
    heading_hold_pid.max_out = correction_limit;

    /* 调用独立PID；小角度死区内不修正。 */
    correction = PID_calc(&heading_hold_pid, 0.0f, heading_hold_error_deg);
    if (fabsf(heading_hold_error_deg) <= HEADING_HOLD_DEADBAND_DEG)
        correction = 0.0f;

    heading_hold_correction_rpm = correction; // 显示实际采用值，不是限幅前的PID输出
    right_rpm = forward_rpm - correction;
    left_rpm = forward_rpm + correction;

    /* F1速度模式每20ms刷新四轮；任一帧入队失败即尝试停轮并退出本段。 */
    status = StepMotor_SpeedMode_Run(MOTOR_FR, 1U, 3U, right_rpm);
    if (status == HAL_OK) status = StepMotor_SpeedMode_Run(MOTOR_RR, 1U, 3U, right_rpm);
    if (status == HAL_OK) status = StepMotor_SpeedMode_Run(MOTOR_RL, 0U, 3U, left_rpm);
    if (status == HAL_OK) status = StepMotor_SpeedMode_Run(MOTOR_FL, 0U, 3U, left_rpm);
    if (status != HAL_OK)
        HeadingHold_Stop(); // CAN发送失败时软件停轮仍可能失败，硬件急停必须保留
    else
    {
        /* 仅在四条指令均入队后更新显示快照，不代表驱动器已执行。 */
        taskENTER_CRITICAL();
        heading_hold_right_rpm = right_rpm;
        heading_hold_left_rpm = left_rpm;
        taskEXIT_CRITICAL();
    }
    return status;
}

/**
 * @brief  结束当前平移的航向控制并发送四轮零速；不修改原地转弯状态机
 */
HAL_StatusTypeDef HeadingHold_Stop(void)
{
    heading_hold_active = 0U;
    heading_hold_error_deg = 0.0f;
    heading_hold_correction_rpm = 0.0f;
    heading_hold_right_rpm = heading_hold_left_rpm = 0.0f;
    memset(heading_hold_planar_wheels, 0, sizeof(heading_hold_planar_wheels));
    PID_clear(&heading_hold_pid);
    return Motor_Stop();
}

/**
 * @brief  提供最近一次航向误差供调试显示；正值表示需要逆时针修正
 */
float HeadingHold_GetError(void)
{
    return heading_hold_error_deg;
}

/* 返回限幅后的修正量U：右侧=基础速度-U，左侧=基础速度+U；U正为顺时针，负为逆时针。 */
float HeadingHold_GetCorrection(void)
{
    return heading_hold_correction_rpm;
}

/**
 * @brief  成对读取左右侧目标转速，单位RPM；停车后为0，不是实测轮速。
 */
void HeadingHold_GetWheelTargets(float *right_rpm, float *left_rpm)
{
    taskENTER_CRITICAL();
    *right_rpm = heading_hold_right_rpm;
    *left_rpm = heading_hold_left_rpm;
    taskEXIT_CRITICAL();
}

/* 航向控制和台架短步共用四轮分配。此函数只投递当前周期的速度。 */
static HAL_StatusTypeDef Motor_SendPlanar(float forward_rpm, float left_rpm, float correction,
                                          float wheel[4])
{
    wheel[0] = forward_rpm + left_rpm - correction;
    wheel[1] = forward_rpm - left_rpm - correction;
    wheel[2] = forward_rpm + left_rpm + correction;
    wheel[3] = forward_rpm - left_rpm + correction;
    for (uint8_t i = 0U; i < 4U; i++)
    {
        uint8_t dir = wheel[i] >= 0.0f ? (i < 2U ? 1U : 0U) : (i < 2U ? 0U : 1U);
        HAL_StatusTypeDef sent = StepMotor_SpeedMode_Run((u8)(i + 1U), dir, 3U, fabsf(wheel[i]));
        if (sent != HAL_OK) return sent;
    }
    return HAL_OK;
}

HAL_StatusTypeDef Motor_MovePlanar(float forward_rpm, float left_rpm)
{
    return Motor_MovePlanarWithYaw(forward_rpm, left_rpm, 0.0f);
}

HAL_StatusTypeDef Motor_MovePlanarWithYaw(float forward_rpm, float left_rpm, float ccw_rpm)
{
    float wheel[4];
    return Motor_SendPlanar(forward_rpm, left_rpm, -ccw_rpm, wheel);
}

/**
 * @brief 车体基础平移与原航向PID合成；仅Runmap运动任务调用。
 * @note ID1右前、2右后、3左后、4左前；已确认左横移方向码为1/0/0/1。
 *       统一轮速：1=F+S-U，2=F-S-U，3=F+S+U，4=F-S+U。
 *       地图横移传入(0, S)，复用heading_hold_pid/heading_hold_params，不另启转弯控制。
 *       本函数仅合成轮速；地图横向位置修正在Runmap_task.c计算，不需要轮距参数。
 */
HAL_StatusTypeDef HeadingHold_UpdatePlanar(float forward_rpm, float left_rpm)
{
    float magnitude, correction, limit, wheel[4];
    if (left_rpm == 0.0f && forward_rpm >= 0.0f)
        return HeadingHold_UpdateForward(forward_rpm); // 已验证的正向直行完全走原实现
    magnitude = fabsf(forward_rpm) + fabsf(left_rpm);
    /* FLT_MAX只用于排除无穷大/浮点溢出，不是可调的电机速度限幅。 */
    if (!heading_hold_active || forward_rpm != forward_rpm || left_rpm != left_rpm ||
        magnitude > FLT_MAX || !HeadingHold_ImuFresh())
    {
        HeadingHold_Stop();
        return HAL_ERROR;
    }
    heading_hold_error_deg = heading_hold_target_deg - Xreadangle.Yaw;
    if (heading_hold_error_deg > 180.0f) heading_hold_error_deg -= 360.0f;
    else if (heading_hold_error_deg < -180.0f) heading_hold_error_deg += 360.0f;
    limit = magnitude * HEADING_HOLD_CORRECTION_RATIO;
    if (limit > HEADING_HOLD_MAX_TURN_RPM) limit = HEADING_HOLD_MAX_TURN_RPM;
    heading_hold_pid.max_out = limit;
    correction = PID_calc(&heading_hold_pid, 0.0f, heading_hold_error_deg);
    if (fabsf(heading_hold_error_deg) <= HEADING_HOLD_DEADBAND_DEG) correction = 0.0f;
    HAL_StatusTypeDef result = Motor_SendPlanar(forward_rpm, left_rpm, correction, wheel);
    if (result != HAL_OK)
    {
        HeadingHold_Stop();
        return result;
    }
    taskENTER_CRITICAL();
    heading_hold_correction_rpm = correction;
    heading_hold_right_rpm = (wheel[0] + wheel[1]) * 0.5f;
    heading_hold_left_rpm = (wheel[2] + wheel[3]) * 0.5f;
    memcpy(heading_hold_planar_wheels, wheel, sizeof(wheel));
    taskEXIT_CRITICAL();
    return HAL_OK;
}

/* 只用于基础横移/倒退显示；正向直行仍用原GetWheelTargets读取左右目标。 */
void HeadingHold_GetPlanarWheels(float wheel_rpm[4])
{
    if (wheel_rpm == NULL) return;
    taskENTER_CRITICAL();
    memcpy(wheel_rpm, heading_hold_planar_wheels, sizeof(heading_hold_planar_wheels));
    taskEXIT_CRITICAL();
}
