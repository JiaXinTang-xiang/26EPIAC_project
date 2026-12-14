/**
 * @file    stepmotor.h
 * @brief   CAN 步进电机驱动模块（由原 can_stepmotor 模块更名而来）
 * @note    本模块只负责"跟电机对话"：组帧、发命令、解析应答并缓存，
 *          不含任何业务逻辑；业务控制请写在 Stepcontrol_task 里。
 *
 * ======================== 模块使用说明 ========================
 * 【前提】
 *   - 电机挂在 CAN 总线（hcan1）上，每台电机一个地址：1 ~ STEP_MOTOR_MAX_ADDR
 *   - 接收链路已接好，无需再管：
 *     CAN 中断 -> StepMotor_Callback(Stepcontrol_task.c) -> Stepcontrol_RxHandle(Stepcontrol_task.c)
 *              -> StepMotor_ParseReply() 自动解析应答并缓存
 *
 * 【控制电机（发命令）】任务内调用；发送等待与发后2ms延时均让出CPU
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
 *   // 也可每周期只发 1 台电机的请求、轮询 4 台，见 Stepcontrol_task.c
 *
 * 【返回值速查】
 *   HAL_OK    成功（Get 函数里表示拿到了有效数据）
 *   HAL_BUSY  CAN 邮箱忙/还没收到过应答（Get 函数里最常见，再等等即可）
 *   HAL_ERROR 参数非法（比如 addr 不在 1~4）或发送失败
 *   HAL_TIMEOUT 等待发送完成或读取应答超时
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
    volatile uint32_t pos_sequence; // 每个完整位置应答递增，区分新反馈和旧缓存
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

#pragma pack(pop)

/* 任务读取的一致快照，不改变CAN线上协议。 */
typedef struct {
    int32_t position;
    uint32_t sequence;
} StepMotorPositionSample;

/* 支持的电机地址范围：1 ~ STEP_MOTOR_MAX_ADDR */
#define STEP_MOTOR_MAX_ADDR 4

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
 *   - 发送等待和发后2ms延时会让出CPU，只在任务内调用
 */
HAL_StatusTypeDef StepMotor_SpeedMode_Run(u8 addr, u8 dir, u8 Acceleration, fp32 Speed);

/**
 * @brief  位置模式：让 addr 号电机转到指定位置，到位后自己停
 * @param  addr         电机地址：1 ~ 4
 * @param  dir          方向：0 = 正转(CW)，1 = 反转(CCW)
 * @param  Acceleration 加速度：0 ~ 400
 * @param  Speed        运行速度，范围 0 ~ 2000（整数）
 * @param  Position     目标位置，单位步数（51200 = 1 圈）
 * @retval HAL_OK 发送成功；HAL_BUSY CAN 邮箱忙；HAL_ERROR 发送失败
 *
 * @用法
 *   StepMotor_PositionMode_Run(0x01, 0, 100, 60, 51200);
 *   // 1号电机以速度 60 正转一整圈，停在位置 51200
 *   StepMotor_PositionMode_Run(0x02, 1, 100, 30, 48000);
 *   // 2号电机以速度 30 反转半圈，停在位置 48000
 *
 * @注意
 *   - Position 是绝对位置（相对电机零点），不是"再转多少步"的增量
 *   - 发送等待和发后2ms延时会让出CPU，只在任务内调用
 */
HAL_StatusTypeDef StepMotor_PositionMode_Run(u8 addr, u8 dir, u8 Acceleration, u16 Speed, u32 Position);

/* ===================== 异步读取（不等待电机应答） =====================
 * 用法：先发Request，再用Get读缓存。发送权忙时返回BUSY，下一周期重试。
 * 已取得发送权时会让出CPU等待协议间隔和发送完成；不在中断内调用。
 * 应答由 CAN 接收回调 -> Stepcontrol_RxHandle -> StepMotor_ParseReply 解析写入缓存。 */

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
/* 收到完整位置应答才更新序号；控制任务通过序号确认是本次查询的新数据。 */
HAL_StatusTypeDef StepMotor_GetPositionSample(u8 addr, StepMotorPositionSample *sample);

/**
 * @brief  CAN 接收回调专用：解析电机应答帧，并按帧内地址缓存到对应电机槽位
 * @param  msg 一条完整的扩展帧 CAN 消息
 * @note   内部会校验帧头/功能码/结果/校验和，非法帧直接丢弃
 *
 * @用法：不用你手动调用！
 *   接收链路已接好：CAN 中断 -> StepMotor_Callback(Stepcontrol_task.c)
 *   -> Stepcontrol_RxHandle(Stepcontrol_task.c) -> 本函数。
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

/* ===================== 调试辅助 ===================== */

/**
 * @brief  调试辅助：把 HAL 状态枚举转成字符串，方便串口打印
 * @用法
 *   printf("ret = %s\n", HAL_Status2Str(StepMotor_SpeedMode_Run(0x01, 0, 100, 60.f)));
 */
const char* HAL_Status2Str(HAL_StatusTypeDef status);

#endif // __STEPMOTOR_H__
