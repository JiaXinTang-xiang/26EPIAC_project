/**
 * @file    stepmotor.h
 * @brief   CAN 步进电机驱动模块（由原 can_stepmotor 模块更名而来）
 * @note    本模块只负责"跟电机对话"：组帧、发命令、解析应答并缓存，
 *          不含任何业务逻辑；业务控制请写在 StepperFeedback_Task 里。
 *
 * ======================== 模块使用说明 ========================
 * 【前提】
 *   - 电机挂在 CAN 总线（hcan1）上，每台电机一个地址：1 ~ STEP_MOTOR_MAX_ADDR
 *   - 接收链路已接好，无需再管：
 *     CAN 中断 -> StepMotor_Callback(communication_task.c) -> StepperFeedback_Receive(stepper_feedback_task.c)
 *              -> StepMotor_ParseReply() 自动解析应答并缓存
 *
 * 【控制电机（发命令）】阻塞约 2ms，不要在中断里调用
 *   StepMotor_SpeedMode_Run(0x01, 0, 100, 60.f);       // 1号电机 速度 60 正转
 *   StepMotor_SpeedMode_Run(0x01, 1, 100, 60.f);       // 1号电机 速度 60 反转
 *   StepMotor_SpeedMode_Run(0x01, 0, 100, 0.f);        // 1号电机停（速度=0）
 *   StepMotor_PositionMode_Run(0x01, 0, 100, 60, 51200); // 1号电机以100的加速度，60的速度转一整圈后停
 *
 * 【读电机反馈（发请求 + 读缓存，异步两步走）】
 *   StepMotor_ReadSpeed_Request(0x01);     // 第1步：向电机要转速（发完立即返回）
 *   vTaskDelay(20);                        // 等应答到达（回调自动解析缓存）
 *   int16_t rpm = 0;
 *   if (StepMotor_GetSpeed(0x01, &rpm) == HAL_OK)   // 第2步：读缓存
 *       printf("motor1 rpm = %d\n", rpm);
 *   // 读位置同理：ReadPosition_Request + GetPosition
 *   // 也可每周期只发 1 台电机的请求、轮询 4 台，见 stepper_feedback_task.c
 *
 * 【返回值速查】
 *   HAL_OK    成功（Get 函数里表示拿到了有效数据）
 *   HAL_BUSY  CAN 邮箱忙/还没收到过应答（Get 函数里最常见，再等等即可）
 *   HAL_ERROR 参数非法（比如 addr 不在 1~4）或发送失败
 *   HAL_TIMEOUT 只有阻塞版 StepMotor_ReadSpeed 会返回
 *
 * 【协议帧格式】帧头 0xC5、帧尾 0x5C；校验和 = 中间所有字节累加取低 8 位
 *   速度命令帧（CAN ID 0x00001001）:
 *     C5 addr F1 dir acc speed[4]         chk 5C    speed 为 float，大端
 *   位置命令帧（CAN ID 0x00001002）:
 *     C5 addr F3 dir acc speed[2] pos[4]  chk 5C    speed 为 u16、pos 为 u32，大端
 *   读请求帧（CAN ID 0x00001009）:
 *     C5 addr cmd chk 5C    cmd = 0x29（读速度）/ 0x2A（读位置）
 *   读速度应答（单帧 8 字节）:
 *     C5 addr 29 01 speed[2] chk 5C    speed 为 int16，大端，单位 rpm
 *   读位置应答（10 字节，拆成 8 + 2 两帧）:
 *     第 1 帧: C5 addr 2A 01 pos[4]    第 2 帧: chk 5C    pos 为 int32，大端
 *
 * 【单位/范围】
 *   加速度：0 ~ 400
 *   速度：0 ~ 2000（读回转速为 int16，正 = 正转）
 *   位置：步数，51200 = 1 圈
 *   方向：dir = 0 正转(CW) / 1 反转(CCW)
 * ============================================================
 */
#ifndef __STEPMOTOR_H__
#define __STEPMOTOR_H__

#include <stdint.h>          // uint8_t、uint16_t 等
#include "can_driver.h"      // CAN_Message_t、HAL_StatusTypeDef
#include "bsp.h"             // u8/u16/u32、fp32 等基础类型

#pragma pack(push, 1)

/* 大端字节序转换工具：借用联合体把数值拆成字节数组，
 * 避免自己写移位（注意：小端芯片上 bytes[3] 才是最高字节） */
typedef union {
    fp32 f_val;              // float 输入
    u32  u32_val;            // 同一段内存按 u32 看
    u8   bytes[4];           // 同一段内存按字节看
} Converter_Float;

typedef union {
    u16  u16_val;
    u8   bytes[2];
} Converter_U16;

typedef union {
    u32  u32_val;
    u8   bytes[4];
} Converter_U32;


/* ---- 速度模式命令帧：共 11 字节 ---- */
typedef struct {
    uint8_t  header;         // 帧头，固定 0xC5
    uint8_t  addr;           // 电机地址 1~4
    uint8_t  mode;           // 模式：0xF1 = 速度模式
    uint8_t  dir;            // 方向：0=正转(CW)，1=反转(CCW)
    uint8_t  acceleration;   // 加速度
    uint8_t  speed[4];       // 目标速度（float 转大端字节序），范围 0~2000
    uint8_t  checksum;       // 校验和 = 前面 9 字节(header~speed)累加取低 8 位
    uint8_t  end;            // 帧尾，固定 0x5C
} StepMotor_SpeedFrame;

/* ---- 位置模式命令帧：共 13 字节 ---- */
typedef struct {
    uint8_t  header;         // 帧头，固定 0xC5
    uint8_t  addr;           // 电机地址 1~4
    uint8_t  mode;           // 模式：0xF3 = 位置模式
    uint8_t  dir;            // 方向：0=正转(CW)，1=反转(CCW)
    uint8_t  acceleration;   // 加速度
    uint8_t  speed[2];       // 目标速度（u16 大端），范围 0~2000
    uint8_t  position[4];    // 目标位置（u32 大端），单位步数，51200=1圈
    uint8_t  checksum;       // 校验和 = 前面 11 字节(header~position)累加取低 8 位
    uint8_t  end;            // 帧尾，固定 0x5C
} StepMotor_PositionFrame;

/* ---- 电机反馈缓存槽：只由接收回调(StepMotor_ParseReply)更新，
 *        业务任务只读（用 Get 接口读） ---- */
typedef struct {
    volatile uint8_t  valid;      // 1 = 收到过该电机的有效速度应答
    volatile int16_t  rpm;        // 最新转速（rpm，有符号，正=正转）

    volatile uint8_t  pos_valid;  // 1 = 收到过该电机的有效位置应答
    volatile int32_t  pos;        // 最新实时位置（步数，51200 = 1 圈）
} StepMotorReadSlot;


/* ---- 读实时数据请求帧：共 5 字节 ---- */
typedef struct {
    uint8_t header;        // 0xC5
    uint8_t addr;          // 电机地址
    uint8_t cmd;           // 0x29=读速度 / 0x2A=读位置
    uint8_t checksum;      // = header + addr + cmd 的低 8 位
    uint8_t end;           // 0x5C
} StepMotor_ReadRequest;

/* ---- 读速度应答帧：单帧 8 字节 ---- */
typedef struct {
    uint8_t header;        // 0xC5
    uint8_t addr;          // 电机地址
    uint8_t cmd;           // 0x29
    uint8_t result;        // 0x01 = 成功
    uint8_t speed[2];      // int16 转速（rpm），大端
    uint8_t checksum;      // = 前 6 字节累加取低 8 位
    uint8_t end;           // 0x5C
} StepMotor_ReadSpeedReply;



typedef struct{
  uint8_t header;  
  uint8_t addr;  
  uint8_t cmd;  
  uint8_t XW;  
  uint8_t dir;  
  uint8_t speed[4];
  uint8_t current[2];
  uint8_t checksum;      // = 前 6 字节累加取低 8 位
  uint8_t end;      


}StepMotor_sethoming;


#pragma pack(pop)

/* 支持的电机地址范围：1 ~ STEP_MOTOR_MAX_ADDR */
#define STEP_MOTOR_MAX_ADDR 4

/* 只控制回零状态的查询频率，不改变回零速度、电流或驱动器自身的超时时间。 */
#define STEP_MOTOR_HOMING_QUERY_INTERVAL_MS 100U

/* 独立测试工程的启动选择：0 为上电待机，1 为原上电自动回零。
 * 两台都出现到头不停，回零参数核实前保持 0；此开关不控制驱动器自身的上电回零。 */
#define STEP_MOTOR_STARTUP_HOME_ENABLE 0U

/* 驱动器 0x96 应答中的状态值；是否收到过有效应答，由 Get 接口的返回值区分。 */
typedef enum {
    STEP_MOTOR_HOMING_IDLE = 0,
    STEP_MOTOR_HOMING_RUNNING = 1,
    STEP_MOTOR_HOMING_COMPLETED = 2,
    STEP_MOTOR_HOMING_FAILED = 3
} StepMotorHomingState;

/* 0x94 读取到的驱动器真实参数，不用主控准备发送的数值代替。
 * reply_count 为有效应答计数，业务代码可据此确认读到的是设置后的新反馈。 */
typedef struct {
    int32_t left_limit;
    int32_t right_limit;
    uint32_t timeout_ms;
    uint32_t reply_count;
    uint32_t last_update_ms;
    uint16_t current_ma;
    uint8_t auto_home;
    uint8_t homing_status;
    uint8_t limits_enabled;
    uint8_t valid;
} StepMotorHomeParams;

/* ===================== 控制命令 ===================== */

/**
 * @brief  速度模式：让 addr 号电机按给定转速一直转（不会自己停）
 * @param  addr         电机地址：1 ~ 4
 * @param  dir          方向：0 = 正转(CW)，1 = 反转(CCW)
 * @param  Acceleration 加速度：0 ~ 400，越大加减速越快（具体档位以电机手册为准）
 * @param  Speed        目标速度（float，支持小数），范围 0 ~ 2000
 * @retval HAL_OK 发送成功；HAL_BUSY CAN 邮箱忙；HAL_ERROR 发送失败
 *
 * @用法
 *   StepMotor_SpeedMode_Run(0x01, 0, 100, 60.f);   // 1号电机 速度 60 正转
 *   StepMotor_SpeedMode_Run(0x01, 1, 100, 60.f);   // 1号电机 速度 60 反转
 *   StepMotor_SpeedMode_Run(0x01, 0, 100, 0.f);    // 1号电机停（速度给 0）
 *
 * @注意
 *   - 发完这条命令电机就会一直转，直到收到下一条命令（想停就发 Speed=0）
 *   - 函数内部发完有 2ms 延时（阻塞），不要在中断/高实时任务里调用
 */
HAL_StatusTypeDef StepMotor_SpeedMode_Run(u8 addr, u8 dir, u8 Acceleration, fp32 Speed);

/**
 * @brief  相对位置模式：从当前位置按指定方向走给定增量，到位后停止
 * @param  addr         电机地址：1 ~ 4
 * @param  dir          方向：0 = 正转(CW)，1 = 反转(CCW)
 * @param  Acceleration 加速度：0 ~ 400
 * @param  Speed        运行速度，范围 0 ~ 2000（整数）
 * @param  Position     目标位置，单位步数（51200 = 1 圈）
 * @retval HAL_OK 发送成功；HAL_BUSY CAN 邮箱忙；HAL_ERROR 发送失败
 *
 * @用法
 *   StepMotor_PositionMode_Run(0x01, 0, 100, 60, 51200);
 *   // 1号电机从当前位置正转一整圈
 *   StepMotor_PositionMode_Run(0x02, 1, 100, 30, 25600);
 *   // 2号电机从当前位置反转半圈
 *
 * @注意
 *   - Position 是本次位置增量；需要到固定坐标时使用 0xF2 绝对位置接口
 *   - 函数内部发完有 2ms 延时（阻塞），不要在中断/高实时任务里调用
 */
HAL_StatusTypeDef StepMotor_PositionMode_Run(u8 addr, u8 dir, u8 Acceleration, u16 Speed, u32 Position);

/* 0xF2 绝对位置模式：dir 决定目标正负，Position 是目标位置的绝对值。
 * dir=1、Position=70000 表示到 -70000；Position=0 表示返回本次清零位置。
 * 51200 个位置计数对应电机轴一圈，不能直接当作机构移动毫米数。 */
HAL_StatusTypeDef StepMotor_AbPositionMode_AbRun(u8 addr, u8 dir, u8 Acceleration, u16 Speed, u32 Position);

/* ===================== 非阻塞读取（推荐） =====================
 * 用法：先发 Request（立刻返回，不等待），过几个任务周期后用 Get 读缓存。
 * 应答由 CAN 接收回调 -> StepperFeedback_Receive -> StepMotor_ParseReply 解析写入缓存。 */

/**
 * @brief  向 addr 号电机发"读转速"命令（非阻塞，发完立即返回，不等应答）
 * @param  addr 电机地址：1 ~ 4
 * @retval HAL_OK 发送成功；HAL_BUSY CAN 邮箱忙（没发出去，下个周期再试）；HAL_ERROR 地址非法
 *
 * @用法
 *   StepMotor_ReadSpeed_Request(0x01);   // 向 1号电机要转速
 *   vTaskDelay(20);                      // 等应答到达（回调会自动解析缓存）
 *   int16_t rpm = 0;
 *   if (StepMotor_GetSpeed(0x01, &rpm) == HAL_OK)
 *       printf("motor1 rpm = %d\n", rpm);
 *
 * @注意
 *   - 请求和应答是异步的：本函数只负责"问"，答案稍后用 Get 函数取
 *   - 应答解析是自动的（接收回调链路已接好），不要手动解析
 */
HAL_StatusTypeDef StepMotor_ReadSpeed_Request(u8 addr);

/**
 * @brief  向 addr 号电机发"读位置"命令（非阻塞，发完立即返回，不等应答）
 * @param  addr 电机地址：1 ~ 4
 * @retval HAL_OK 发送成功；HAL_BUSY CAN 邮箱忙（没发出去，下个周期再试）；HAL_ERROR 地址非法
 *
 * @用法
 *   StepMotor_ReadPosition_Request(0x01);   // 向 1号电机要位置
 *   vTaskDelay(20);
 *   int32_t pos = 0;
 *   if (StepMotor_GetPosition(0x01, &pos) == HAL_OK)
 *       printf("motor1 pos = %d\n", (int)pos);
 *
 * @注意 同 StepMotor_ReadSpeed_Request：只发不问，答案用 Get 取
 */
HAL_StatusTypeDef StepMotor_ReadPosition_Request(u8 addr);

/**
 * @brief  读某台电机缓存的最新转速
 * @param  addr      电机地址：1 ~ 4
 * @param  speed_rpm 输出：转速（rpm，int16 有符号，正 = 正转）
 * @retval HAL_OK    拿到有效数据（speed_rpm 被更新）
 * @retval HAL_BUSY  这台电机还没收到过应答（speed_rpm 保持原值，通常还是 0）
 * @retval HAL_ERROR 地址非法
 *
 * @用法
 *   int16_t rpm = 0;
 *   HAL_StatusTypeDef st = StepMotor_GetSpeed(0x01, &rpm);
 *   if (st == HAL_OK)        { ... }   // 此时 rpm 可用
 *   else if (st == HAL_BUSY) { ... }   // 还没收到应答，过几个周期再读
 *
 * @注意 缓存只由接收回调更新，本函数只读不改，可在任务里高频调用
 */
HAL_StatusTypeDef StepMotor_GetSpeed(u8 addr, int16_t *speed_rpm);

/**
 * @brief  读某台电机缓存的最新位置
 * @param  addr     电机地址：1 ~ 4
 * @param  position 输出：位置（步数，int32，51200 = 1 圈）
 * @retval HAL_OK    拿到有效数据（position 被更新）
 * @retval HAL_BUSY  这台电机还没收到过应答（position 保持原值）
 * @retval HAL_ERROR 地址非法
 *
 * @用法
 *   int32_t pos = 0;
 *   if (StepMotor_GetPosition(0x01, &pos) == HAL_OK)
 *       printf("motor1 pos = %d\n", (int)pos);
 *
 * @注意 同 StepMotor_GetSpeed：只读缓存，可高频调用
 */
HAL_StatusTypeDef StepMotor_GetPosition(u8 addr, int32_t *position);

/* 联动保护使用的反馈快照；时间戳用于确认应答发生在本次运动指令之后。 */
typedef struct {
    int32_t position;
    int16_t speed_rpm;
    uint32_t position_tick_ms;
    uint32_t speed_tick_ms;
} StepMotorMotionFeedback;

/* 两种反馈都必须有效且不超过 300ms，否则返回 HAL_BUSY。
 * 原有 GetPosition/GetSpeed 接口保留；联动判断使用本接口，避免把旧缓存当作到位。 */
HAL_StatusTypeDef StepMotor_GetMotionFeedback(uint8_t addr, StepMotorMotionFeedback *feedback);

/**
 * @brief  CAN 接收回调专用：解析电机应答帧，并按帧内地址缓存到对应电机槽位
 * @param  msg 一条完整的扩展帧 CAN 消息
 * @note   内部会校验帧头/功能码/结果/校验和，非法帧直接丢弃
 *
 * @用法：不用你手动调用！
 *   接收链路已接好：CAN 中断 -> StepMotor_Callback(communication_task.c)
 *   -> StepperFeedback_Receive(stepper_feedback_task.c) -> 本函数。
 *   你只需要在任务里"先 Request、后 Get"。
 */
void StepMotor_ParseReply(const CAN_Message_t *msg);

/* ===================== 阻塞读取（尽量别用） ===================== */

/**
 * @brief  阻塞版读转速：发请求 + 原地等应答，最多等 10ms
 * @param  addr      电机地址：1 ~ 4
 * @param  speed_rpm 输出：转速（rpm）
 * @retval HAL_OK 成功；HAL_TIMEOUT 10ms 内没等到应答；HAL_ERROR 地址非法或发送失败
 *
 * @用法
 *   int16_t rpm = 0;
 *   if (StepMotor_ReadSpeed(0x01, &rpm) == HAL_OK)
 *       printf("rpm = %d\n", rpm);
 *
 * @注意
 *   - 等待期间会临时关闭 CAN 接收中断，这期间其它 CAN 帧会收不到
 *   - 任务里想读多台电机，请改用非阻塞的 Request + Get 组合（见上面）
 */
HAL_StatusTypeDef StepMotor_ReadSpeed(u8 addr, int16_t *speed_rpm);






/* 发送 0x91，开始按原参数回零；HAL_OK 只表示发送已提交，不代表已经回零完成。 */
HAL_StatusTypeDef Homing(uint8_t add,uint8_t Smode, uint8_t Dir ,uint32_t speed ,uint16_t Scur);

/**
 * @brief  发送 0x93，要求指定电机退出回零；不是重新找零点
 * @retval HAL_OK 仅表示提交发送，不代表已确认电机停止
 * @note   退出后需要通过转速、状态反馈和实物观察确认停稳。
 */
/* 使用官方0xFC立即停止命令，不切换到零速运行模式；停稳仍须由新反馈确认。 */
HAL_StatusTypeDef StepMotor_StopNow(uint8_t addr);
/* 解除电机输出；只用于水平伸缩轴失败退出，不能代替升降轴的承重保持。 */
HAL_StatusTypeDef StepMotor_Disable(uint8_t addr);
HAL_StatusTypeDef StepMotor_AbortHoming(uint8_t addr);

HAL_StatusTypeDef Set_Zero_Homing(uint8_t addr);
/* 初始化阶段使用：先查询并确认停稳，再清零一次，最后核对本次清零应答与新位置。
 * 只使用速度、位置查询和清零，不修改左右限位、限位开关、驱动器上电回零或永久参数。
 * HAL_OK才表示清零应答成功且新位置在±64计数内；其余结果不能当作零点建立成功。 */
HAL_StatusTypeDef StepMotor_ZeroAndConfirm(uint8_t addr, uint32_t timeout_ms);
/* 仅供本次短程回零验证：设置最大力矩电流和驱动器自身超时，不保存掉电参数。
 * 两项都必须收到真实应答，并回读超时，才能发送运动命令。不是修改行程限位。 */
HAL_StatusTypeDef StepMotor_SetTorqueLimit(uint8_t addr, uint16_t current_ma);
HAL_StatusTypeDef StepMotor_SetHomeTimeout(uint8_t addr, uint32_t timeout_ms);


HAL_StatusTypeDef Open_Or_Off_Limit(uint8_t addr,uint8_t state);

/**
 * @brief  发送 0x96，只查询回零状态，不会重新启动电机回零
 * @retval HAL_OK 已提交查询；HAL_BUSY 发送邮箱忙；其余为发送错误
 * @note   应答由原来的 CAN 接收回调校验、按电机地址缓存。
 */
HAL_StatusTypeDef StepMotor_ReadHoming_Request(uint8_t addr);

/* 只查询驱动器参数；不会启动回零或保存参数。 */
HAL_StatusTypeDef StepMotor_ReadHomeParams_Request(uint8_t addr);

/* 读取完整且校验通过的缓存；尚无反馈或复制时发生更新，返回 HAL_BUSY。 */
HAL_StatusTypeDef StepMotor_GetHomeParams(uint8_t addr, StepMotorHomeParams *params);

/* 配置指令的真实执行应答。计数用于区分新旧应答，数值用于核对限位或开关。 */
typedef struct {
    uint32_t reply_count;
    int32_t value;
    uint8_t result;
} StepMotorSetupReply;

/* 支持退出回零、清零、左右限位及限位开关；没有应答返回 HAL_BUSY。 */
HAL_StatusTypeDef StepMotor_GetSetupReply(uint8_t addr, uint8_t command, StepMotorSetupReply *reply);

/**
 * @brief  读取缓存的回零状态，状态含义见 StepMotorHomingState
 * @retval HAL_OK 有有效应答；HAL_BUSY 尚无应答；HAL_ERROR 参数非法
 * @note   没有应答时不修改输出，不能把它当作“空闲”或“回零完成”。
 */
HAL_StatusTypeDef StepMotor_GetHomingStatus(uint8_t addr, uint8_t *status);
/* 有效回零应答累计次数，用于检查新反馈和通信是否仍在更新。 */
uint32_t StepMotor_GetHomingReplyCount(uint8_t addr);

/**
 * @brief  在初始化阶段等待回零；调用前先用 Homing() 启动回零
 * @param  addr       电机地址：1 ~ STEP_MOTOR_MAX_ADDR
 * @param  timeout_ms 主控最长等待时间，单位毫秒，不修改驱动器的超时参数
 * @retval HAL_OK 收到本次等待期间的有效“回零完成”应答
 * @retval HAL_ERROR 驱动器报告回零失败、参数非法或发送错误
 * @retval HAL_TIMEOUT 等待超时或 CAN 发送超时
 * @note   定期查询 0x96，保留 CAN 接收中断，不丢弃另一台电机的反馈。
 *         旧缓存中的“完成”不能作为本次等待成功的依据。
 *         本函数阻塞等待，只在调度器启动前使用；任务中使用 Request/Get 接口。
 *         只有返回 HAL_OK，业务代码才可继续清零和设置限位。
 */
HAL_StatusTypeDef StepMotor_HomingWait(uint8_t addr, uint32_t timeout_ms);

/**
 * @brief  设置左限位原点位置（功能码 0x90）
 * @param  addr    电机地址：1 ~ 4
 * @param  origin  回零零点位置（int32_t，步数，51200 = 1 圈），大端发送
 * @retval HAL_OK 发送成功；HAL_BUSY CAN 邮箱忙；HAL_ERROR 发送失败
 * @用法  StepMotor_SetLeftLimitOrigin(0x01, 51200);
 * @注意  发完有 2ms 延时，不要在中断里调用
 */
HAL_StatusTypeDef StepMotor_SetLeftLimitOrigin(uint8_t addr, int32_t origin);

/**
 * @brief  设置右限位原点位置（功能码 0x98）
 * @param  addr    电机地址：1 ~ 4
 * @param  origin  回零零点位置（int32_t，步数，51200 = 1 圈），大端发送
 * @retval HAL_OK 发送成功；HAL_BUSY CAN 邮箱忙；HAL_ERROR 发送失败
 * @用法  StepMotor_SetRightLimitOrigin(0x01, 51200);
 * @注意  发完有 2ms 延时，不要在中断里调用
 */
HAL_StatusTypeDef StepMotor_SetRightLimitOrigin(uint8_t addr, int32_t origin);






/* ===================== 调试辅助 ===================== */

/**
 * @brief  调试辅助：把 HAL 状态枚举转成字符串，方便串口打印
 * @用法
 *   printf("ret = %s\n", HAL_Status2Str(StepMotor_SpeedMode_Run(0x01, 0, 100, 60.f)));
 */
const char* HAL_Status2Str(HAL_StatusTypeDef status);

/* 回零测试的只读诊断：电压和电流分别保留接收时刻，过期值不能当作实时值。 */
typedef struct {
    uint32_t voltage_mv;
    int16_t current_ma;
    uint32_t voltage_tick_ms;
    uint32_t current_tick_ms;
    uint8_t voltage_valid;
    uint8_t current_valid;
    uint8_t software_version;
    uint8_t hardware_version;
    uint8_t version_valid;
} StepMotorDiagnostics;
HAL_StatusTypeDef StepMotor_ReadDiagnostics_Request(uint8_t addr, uint8_t command);
HAL_StatusTypeDef StepMotor_GetDiagnostics(uint8_t addr, StepMotorDiagnostics *value);

/* 系统参数和工作模式只读快照；不发送运动目标，不清除驱动器状态。
 * 每组接收计数和时间分别保留，模式或目标可能尚未收到，不能用初始0代替有效值。 */
typedef struct {
    int32_t target_position;
    int32_t actual_position;
    int32_t position_error;
    int32_t rpm;
    int32_t current_ma;
    uint32_t voltage_mv;
    uint32_t enable_state;
    uint32_t arrived;
    uint32_t clogged;
    uint32_t frame_tick_ms;
    uint32_t frame_count;
    uint32_t run_mode;
    uint32_t mode_tick_ms;
    uint32_t mode_count;
} StepMotorSystemSnapshot;
HAL_StatusTypeDef StepMotor_GetSystemSnapshot(uint8_t addr, StepMotorSystemSnapshot *value);

#endif // __STEPMOTOR_H__

