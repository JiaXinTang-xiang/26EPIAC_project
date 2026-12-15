/**
 * @file    PID_control.c
 * @brief   PID 控制层实现：原地转弯角度环及独立的直行航向保持环
 */
 
#include "PID_control.h"

pid_type_def imu_pid;                      	 // 角度环 PID 结构体
float imu_params[3] = {-1.0f, 0.0f, -10.0f}; // PID 参数 {Kp, Ki, Kd}
pid_type_def heading_hold_pid;                // 直行航向环 PID 结构体，与原地转弯角度环分开
/* 实测顺时针角度减小；负Kp配合下方差速分配形成负反馈，初版只用P项。 */
float heading_hold_params[3] = {-2.0f, 0.0f, 10.0f}; // {Kp, Ki, Kd}；增大|Kp|加强纠偏，出现摆动则减小
float Yaw_now = 0;                           // 当前偏航角（每周期从 JY62 读取更新）


static uint8_t pid_init_done = 0;         // 标记 PID 是否已初始化（只初始化一次）
void PID_Ctrl_Init()
{
    /* 仅初始化一次：避免重复调用把积分项清零 */
    if (!pid_init_done)
    {
        /* 两个PID统一初始化：最后一个参数为积分限幅，0会把积分项限制为0。 */
        PID_init(&imu_pid, PID_POSITION, imu_params, 50, 0);
        PID_init(&heading_hold_pid, PID_POSITION, heading_hold_params,HEADING_HOLD_MAX_TURN_RPM, 0);
        pid_init_done = 1;
    }
}



int Run = 0;							  // 转弯状态机标志：0 = 空闲，可发起新转弯；1 = 正在转弯 
/**
 * @brief  麦轮原地转弯（角度环闭环），用法详见 PID_control.h
 * @param  Turn_angle 旋转度数 -180° ~ +180°
 * @retval 0 = 转弯中；1 = 本次转弯完成
 */
int Motor_Turn(float Turn_angle)
{
	static float error;   // 当前角度误差（已做 ±180° 归一）
	static float target;  // 锁存的目标角度
	static int   finish;  // 本次转弯是否完成

    Yaw_now = Xreadangle.Yaw;   // 从 JY62 读当前偏航角（前提：JY62_Read_Task 在运行）

	/* 第一次进入：锁存本次转弯的目标角度；之后重复调用不会重新锁存 */
	if(!Run){
		target = Yaw_now - Turn_angle;
		Run = 1;
		finish = 0;
	}

    /* 计算目标角度与当前角度的最短路径误差（处理 180°/-180° 跳变） */
    error = target - Yaw_now;

    if (error > 180.0f)   error -= 360.0f;
    else if (error < -180.0f)  error += 360.0f;

    target = Yaw_now + error;   

    PID_calc(&imu_pid, Yaw_now, target);

    /* 误差 ≤ 0.5° 判定完成：输出清零、停车 */
    if(fabsf(error) <= 0.5f){
        imu_pid.out = 0;
		finish = 1;
    }

    Motor_Turn_Drive(imu_pid.out);
	return finish;
}

/**
 * @brief  按角度环输出驱动 4 个麦轮原地旋转（左右侧对转）
 * @param  out 有符号输出：>0 时右侧(01/02)正转、左侧(03/04)反转，
 *             实际转向与符号的对应关系以实测为准
 * 
 * 原地旋转的轮子分配：右侧(01/02) 与 左侧(03/04) 对转。
 * 若实测转不动或明显打滑，可改成对角配对试试（01+03 一组、02+04 一组）
 */
static void Motor_Turn_Drive(fp32 out)
{
    fp32 speed = fabsf(out);
    if (speed > 200.0f) speed = 200.0f;   	 // 速度上限 0~2000

    u8 dir_right = (out >= 0) ? 0 : 1;       // 右侧电机方向
    u8 dir_left  = (out >= 0) ? 0 : 1;       // 左侧电机方向

    /* 注意：每条命令内部有 2ms 延时，4 条共约 8ms；
       调用 Motor_Turn 的任务周期建议 ≥ 10ms */
	
    StepMotor_SpeedMode_Run(MOTOR_FR, dir_right, 1, speed);   // 01 右上
    StepMotor_SpeedMode_Run(MOTOR_RR, dir_right, 1, speed);   // 02 右下
    StepMotor_SpeedMode_Run(MOTOR_RL, dir_left,  1, speed);   // 03 左下
    StepMotor_SpeedMode_Run(MOTOR_FL, dir_left,  1, speed);   // 04 左上
}

void Motor_Stop()
{
    StepMotor_SpeedMode_Run(MOTOR_FR, 0, 4, 0);   // 01 右上
    StepMotor_SpeedMode_Run(MOTOR_RR, 0, 4, 0);   // 02 右下
    StepMotor_SpeedMode_Run(MOTOR_RL, 0, 4, 0);   // 03 左下
    StepMotor_SpeedMode_Run(MOTOR_FL, 0, 4, 0);   // 04 左上
}

/* 航向PID已与原角度环一起初始化；这里只保存本路段的运行状态。 */
static uint8_t heading_hold_active = 0U;
static float heading_hold_target_deg = 0.0f;
static float heading_hold_error_deg = 0.0f;
static float heading_hold_correction_rpm = 0.0f; // 最终差速修正量，供OLED读取
static float heading_hold_right_rpm = 0.0f; // 右侧ID1/2下发目标RPM，不是反馈实测值
static float heading_hold_left_rpm = 0.0f;  // 左侧ID3/4下发目标RPM，不是反馈实测值

/**
 * @brief  检查JY62是否持续提供有效角度，避免断线时沿用旧角度继续行驶
 */
static uint8_t HeadingHold_ImuFresh(void)
{
    return (JY62_AngleValid != 0U &&
            (uint32_t)(HAL_GetTick() - JY62_LastAngleTick) <= HEADING_HOLD_IMU_TIMEOUT_MS);
}

/**
 * @brief  锁定目标航向并清除本控制器的历史误差
 * @param  target_yaw_deg JY62坐标系中的目标角度，范围-180°~180°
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
 * @note   实测前进方向为ID1/2方向1、ID3/4方向0；JY62顺时针减小、逆时针增大。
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

    if (forward_rpm != forward_rpm || forward_rpm < 0.0f ||
        forward_rpm > HEADING_HOLD_MAX_FORWARD_RPM || HeadingHold_ImuFresh() == 0U)
    {
        HeadingHold_Stop(); // 参数或IMU异常时停止，不继续使用过期数据
        return HAL_ERROR;
    }

    if (forward_rpm == 0.0f)
    {
        heading_hold_correction_rpm = 0.0f;
        heading_hold_right_rpm = heading_hold_left_rpm = 0.0f;
        Motor_Stop();
        return HAL_OK;
    }

    yaw = Xreadangle.Yaw;
    heading_hold_error_deg = heading_hold_target_deg - yaw;
    if (heading_hold_error_deg > 180.0f) heading_hold_error_deg -= 360.0f;
    else if (heading_hold_error_deg < -180.0f) heading_hold_error_deg += 360.0f;

    /* 合并限幅：取固定上限与基础转速一半中的较小值，仅由PID内部限幅一次。 */
    correction_limit = forward_rpm * 0.5f;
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
 * @brief  结束直行航向控制并发送四轮零速；不修改原地转弯状态机
 */
void HeadingHold_Stop(void)
{
    heading_hold_active = 0U;
    heading_hold_error_deg = 0.0f;
    heading_hold_correction_rpm = 0.0f;
    heading_hold_right_rpm = heading_hold_left_rpm = 0.0f;
    PID_clear(&heading_hold_pid);
    Motor_Stop();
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
