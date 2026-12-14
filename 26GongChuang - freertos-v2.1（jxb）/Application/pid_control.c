/**
 * @file    pid_control.c
 * @brief   PID 控制层实现 —— 目前只有麦轮原地转弯角度环
 */
 
#include "pid_control.h"

pid_type_def imu_pid;                      	 // 角度环 PID 结构体
float imu_params[3] = {-1.0f, 0.0f, -10.0f}; // PID 参数 {Kp, Ki, Kd}
float Yaw_now = 0;                           // 当前偏航角（每周期从 JY62 读取更新）


static uint8_t pid_init_done = 0;         // 标记 PID 是否已初始化（只初始化一次）
void PID_Ctrl_Init()
{
    /* 仅初始化一次：避免重复调用把积分项清零 */
    if (!pid_init_done)
    {
        /* 参数：1.PID结构体 2.位置式PID 3.{Kp,Ki,Kd} 4.输出限幅(±50) 5.积分限幅(0=不限) */
        PID_init(&imu_pid, PID_POSITION, imu_params, 50, 0);
		
	
		
        pid_init_done = 1;
    }
}











int Run = 0;							  // 转弯状态机标志：0 = 空闲，可发起新转弯；1 = 正在转弯 
/**
 * @brief  麦轮原地转弯（角度环闭环），用法详见 pid_control.h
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



