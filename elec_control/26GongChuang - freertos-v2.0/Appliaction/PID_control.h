/**
 * @file    PID_control.h
 * @brief   PID 控制层 —— 后续所有 PID 相关的底层控制代码都写在这里
 *
 * 麦轮电机地址（俯视图）：
 *   04 左上        01 右上
 *   03 左下        02 右下
 *
 */
 
#ifndef PID_CONTROL_H
#define PID_CONTROL_H

#include "bsp.h"
#include "pid.h"
#include "chassis_config.h" // 通用参数只在此头文件改；本文件保留控制接口

/* 麦轮电机地址（对应 stepmotor 的 addr 参数） */
#define MOTOR_FR 0x01   // 右上
#define MOTOR_RR 0x02   // 右下
#define MOTOR_RL 0x03   // 左下
#define MOTOR_FL 0x04   // 左上

extern int Run;
extern pid_type_def imu_pid;
extern float imu_params[3];
extern pid_type_def heading_hold_pid;     // 地图前后/横移共用的航向环，与原地角度环分开
extern float heading_hold_params[3];     // 共用{Kp, Ki, Kd}，初值来自chassis_config.h，同时影响直行与横移
extern float Yaw_now;

void PID_Ctrl_Init(void);
HAL_StatusTypeDef Motor_Stop(void); // 四轮均尝试发零速，返回发送结果；不代表实测静止
/**
 * @brief  麦轮原地转弯（角度环闭环）
 * @param  Turn_angle 旋转度数 -180° ~ +180°（正负与实际转向的对应关系以实测为准）
 * @retval 0 = 转弯中；1 = |角差|<=RUNMAP_SETTLE_YAW_DEG且零速发送成功；-1 = 数据失效/CAN失败
 *
 * @用法
 *   Run = 0;                                          	  // 发起新转弯前先清标志
 *   int result = Motor_Turn(90); // 周期调用，不能while忙等
 *   if (result < 0) { ... }      // 停止当前路线，处理未成功发送的零速
 *   else if (result == 1) { ... }// 完成后再推进下一动作
 *
 */
int Motor_Turn(float Turn_angle);

/** 地图固定目标接口：target_yaw_deg是HWT101坐标系绝对角度[-180,180]，不是相对转角。
 * 路线在起步时记录一次HWT101航向，再按地图转角推算目标；不要每个拐角重新读当前角作基准。
 * 每个新转弯前置Run=0，随后每20ms调用同一个目标；返回0进行中、1角差到位、-1失败。
 * 角度PD输出上限为TURN_MAX_RPM；未到位的小输出按角差方向补到TURN_MIN_RPM。
 * 首次停车共用RUNMAP_SETTLE_YAW_DEG，到位优先发0；这些参数均在chassis_config.h修改。
 * 返回1仅表示角差到位并发送零速；没有脉冲、停稳等待或次数判定，不等于物理已静止。
 * 例如目标依次为90、180、-90、0，即使上一弯实际少转0.3度，下一目标也不随之偏移。
 */
int Motor_TurnTo(float target_yaw_deg);
/* 转弯停稳后的低速补角，非零ccw为逆时针。由运动任务周期调用并负责停轮。
 * 例：Motor_TrimHeading(error_deg > 0.0f)，返回四轮发送结果。 */
HAL_StatusTypeDef Motor_TrimHeading(uint8_t ccw);
/* 发原地转向轮速，RPM 正值顺时针，负值逆时针。由运动任务负责后续停轮。
 * 例：Motor_RotateAtRpm(-RUNMAP_NUDGE_ROTATION_RPM) 做一次台架左转。 */
HAL_StatusTypeDef Motor_RotateAtRpm(float rpm);
/* 台架短步直接发平移轮速，单位RPM，前进/左移为正。仅运动任务调用并负责停轮。
 * 例：Motor_MovePlanar(0.0f, RUNMAP_NUDGE_TRANSLATION_RPM) 向左短移。 */
HAL_StatusTypeDef Motor_MovePlanar(float forward_rpm, float left_rpm);
/* 同周期合成平移和转向轮速。前、左、逆时针为正，单位RPM。
 * 例：Motor_MovePlanarWithYaw(3.0f, 0.0f, 2.0f) 边前移边左转。 */
HAL_StatusTypeDef Motor_MovePlanarWithYaw(float forward_rpm, float left_rpm, float ccw_rpm);

/**
 * @brief  锁定绝对目标航向（当前实测HWT101顺时针减小、逆时针增大），开始新的直行航向控制段
 * @note   与Motor_Turn()分开使用，不能与原跑图的位置模式同时下发电机指令。
 */
HAL_StatusTypeDef HeadingHold_Start(float target_yaw_deg);

/* 以当前车头朝向作为目标航向，适合首次低速直行标定。 */
HAL_StatusTypeDef HeadingHold_StartCurrent(void);

/**
 * @brief  每20ms调用一次：根据航向误差修正左右轮转速并发送CAN速度指令
 * @param  forward_rpm 非负前进基础RPM，0表示请求停轮；不处理横移/倒车。
 *         各段最大基础RPM只在Runmap_task.c的runmap_route[]第三项设置，本层不重复限速。
 *         航向修正会叠加到基础RPM上，最终某侧轮速可能高于本段基础RPM。
 * @retval HAL_OK 已将四轮速度指令送入CAN发送队列；其余值表示无法继续控制
 */
HAL_StatusTypeDef HeadingHold_UpdateForward(float forward_rpm);

/* 基础平移：前进为正、后退为负；左横移为正、右横移为负。不是横向位置纠偏环。
 * 正向直行直接复用原HeadingHold_UpdateForward，横移用同一航向PID及参数。
 * 基础速度由跑图规划器传入，不再在PID层设置另一套基础速度上限。
 * 地图横移调用HeadingHold_UpdatePlanar(0.0f, 有符号横移RPM)，不同时调用Motor_Turn。 */
HAL_StatusTypeDef HeadingHold_UpdatePlanar(float forward_rpm, float left_rpm);
void HeadingHold_GetPlanarWheels(float wheel_rpm[4]); // ID1~4，统一推动整车前进为正

/* 停止航向控制并向四轮发送零速；软件停轮不能代替硬件急停。 */
HAL_StatusTypeDef HeadingHold_Stop(void); // 返回四轮零速发送结果，由运动任务处理失败

/* 读取上一次航向误差，单位为度，正值表示需要逆时针修正。 */
float HeadingHold_GetError(void);

/* 最终单侧差速修正量U，单位RPM；正值对应顺时针修正，停车后为0。 */
float HeadingHold_GetCorrection(void);

/* OLED调试用：右侧ID1/2、左侧ID3/4的下发目标RPM，两指针均须有效；非实测值。 */
void HeadingHold_GetWheelTargets(float *right_rpm, float *left_rpm);

#endif
