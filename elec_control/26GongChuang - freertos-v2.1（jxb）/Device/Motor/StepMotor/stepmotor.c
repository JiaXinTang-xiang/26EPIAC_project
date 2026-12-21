#include "stepmotor.h"
#include "arm_config.h" /* 机械臂清零确认的容差与停稳参数。 */
#include "bsp.h"

extern CAN_HandleTypeDef hcan1;   // CubeMX 生成的 CAN1 句柄


/**
 * @brief  速度模式：让 addr 号电机按给定转速一直转
 * @param  addr         电机地址 1~4
 * @param  dir          方向 0=正转 / 1=反转
 * @param  Acceleration 加速度 0~400
 * @param  Speed        目标速度（float，可小数），范围 0~2000
 * @retval HAL_OK 发送成功；HAL_BUSY CAN 邮箱忙；HAL_ERROR 发送失败
 *
 * @用法
 *   StepMotor_SpeedMode_Run(0x01, 0, 100, 60.f);  // 1号电机 速度 60 正转
 *   StepMotor_SpeedMode_Run(0x01, 1, 100, 60.f);  // 1号电机 速度 60 反转
 *   StepMotor_SpeedMode_Run(0x01, 0, 100, 0.f);   // 1号电机停（速度给 0）
 *
 * @注意 发完这条命令电机会一直转，直到收到下一条命令；
 *       函数内部发完有 2ms 延时，不要在中断里调用
 */
HAL_StatusTypeDef StepMotor_SpeedMode_Run(u8 addr, u8 dir, u8 Acceleration, fp32 Speed)
{
    StepMotor_SpeedFrame frame;

    HAL_StatusTypeDef ret;

    /* float 转速按大端序（高字节在前）拆成 4 字节放进帧里 */
    Converter_Float cv;
    cv.f_val = Speed;

    frame.header       = 0xC5;
    frame.addr         = addr;
    frame.mode         = 0xf1;   // 速度模式
    frame.dir          = dir & 0x01;
    frame.acceleration = Acceleration;
    frame.speed[0]     = cv.bytes[3];
    frame.speed[1]     = cv.bytes[2];
    frame.speed[2]     = cv.bytes[1];
    frame.speed[3]     = cv.bytes[0];
    frame.end          = 0x5C;

    /* 校验和 = header ~ speed 共 9 字节累加取低 8 位（不含校验位和帧尾） */
    frame.checksum = 0;
    uint8_t *p = (uint8_t *)&frame;
    for (int i = 0; i < 9; i++) {
        frame.checksum += p[i];
    }

    ret = CAN_Driver_SendExtendedData(0x00001001, (uint8_t *)&frame, sizeof(frame), 10);
    HAL_Delay(2);   // 发完延时 2ms，给总线/电机留处理时间，避免连续指令丢帧
    return ret;
}


/**
 * @brief  相对位置模式：从当前位置按指定方向走给定增量，到位后停止
 * @param  addr         电机地址 1~4
 * @param  dir          方向 0=正转 / 1=反转
 * @param  Acceleration 加速度 0~400
 * @param  Speed        运行速度（0~2000 整数）
 * @param  Position     目标位置（步数，51200 = 1 圈）
 * @retval HAL_OK 发送成功；HAL_BUSY CAN 邮箱忙；HAL_ERROR 发送失败
 *
 * @用法
 *   StepMotor_PositionMode_Run(0x01, 0, 100, 60, 51200);
 *   // 1号电机从当前位置正转一整圈
 *   StepMotor_PositionMode_Run(0x02, 1, 100, 30, 25600);
 *   // 2号电机从当前位置反转半圈
 *
 * @注意 Position 是本次位置增量；需要到固定坐标时使用 0xF2 绝对位置接口；
 *       函数内部发完有 2ms 延时，不要在中断里调用
 */
HAL_StatusTypeDef StepMotor_PositionMode_Run(u8 addr, u8 dir, u8 Acceleration, u16 Speed, u32 Position)
{
    StepMotor_PositionFrame frame;

    /* 转速 u16、位置 u32 都按大端序拆字节 */
    Converter_U16 cv_speed;
    cv_speed.u16_val = Speed;

    Converter_U32 cv_pos;
    cv_pos.u32_val = Position;

    HAL_StatusTypeDef ret;

    frame.header       = 0xC5;
    frame.addr         = addr;
    frame.mode         = 0xf3;   // 位置模式
    frame.dir          = dir & 0x01;
    frame.acceleration = Acceleration;
    frame.speed[0]     = cv_speed.bytes[1];
    frame.speed[1]     = cv_speed.bytes[0];
    frame.position[0]  = cv_pos.bytes[3];
    frame.position[1]  = cv_pos.bytes[2];
    frame.position[2]  = cv_pos.bytes[1];
    frame.position[3]  = cv_pos.bytes[0];
    frame.end          = 0x5C;

    /* 校验和 = header ~ position 共 11 字节累加取低 8 位 */
    frame.checksum = 0;
    uint8_t *p = (uint8_t *)&frame;
    for (int i = 0; i < 11; i++) {
        frame.checksum += p[i];
    }

    ret = CAN_Driver_SendExtendedData(0x00001002, (uint8_t *)&frame, sizeof(frame), 10);
    HAL_Delay(2);
    return ret;
}




HAL_StatusTypeDef StepMotor_AbPositionMode_AbRun(u8 addr, u8 dir, u8 Acceleration, u16 Speed, u32 Position)
{
    StepMotor_PositionFrame frame;
	
    Converter_U16 cv_speed;
    cv_speed.u16_val = Speed;
    Converter_U32 cv_pos;
    cv_pos.u32_val = Position;

    HAL_StatusTypeDef ret;

    frame.header       = 0xC5;
    frame.addr         = addr;
    frame.mode         = 0xf2;   // 位置模式
    frame.dir          = dir & 0x01;
    frame.acceleration = Acceleration;
    frame.speed[0]     = cv_speed.bytes[1];
    frame.speed[1]     = cv_speed.bytes[0];
    frame.position[0]  = cv_pos.bytes[3];
    frame.position[1]  = cv_pos.bytes[2];
    frame.position[2]  = cv_pos.bytes[1];
    frame.position[3]  = cv_pos.bytes[0];
    frame.end          = 0x5C;

    /* 校验和 = header ~ position 共 11 字节累加取低 8 位 */
    frame.checksum = 0;
    uint8_t *p = (uint8_t *)&frame;
    for (int i = 0; i < 11; i++) {
        frame.checksum += p[i];
    }

    ret = CAN_Driver_SendExtendedData(0x00001002, (uint8_t *)&frame, sizeof(frame), 10);
    HAL_Delay(2);
    return ret;
}












/* ===================== 应答缓存区（内部使用） ===================== */

/* 每台电机一个槽位（下标 = 地址 - 1），由接收回调解析后更新 */
static StepMotorReadSlot g_read_slots[STEP_MOTOR_MAX_ADDR];
static volatile StepMotorDiagnostics g_diagnostics[STEP_MOTOR_MAX_ADDR];
static volatile uint32_t g_diagnostics_sequence[STEP_MOTOR_MAX_ADDR];
/* 0x31长46字节、0x32长37字节。当前查询由单个任务顺序发出，接收侧仍检查ID、长度、时限和校验。 */
static volatile StepMotorSystemSnapshot g_system_snapshot[STEP_MOTOR_MAX_ADDR];
static volatile uint32_t g_system_sequence[STEP_MOTOR_MAX_ADDR];
static uint8_t g_system_frame[64];
/* 保留模式报文原始字节，便于区分固件长度差异和驱动器明确拒绝查询。 */
volatile uint8_t g_mode_raw[64];
volatile uint32_t g_mode_raw_len;
static uint8_t g_system_frame_len;
static uint8_t g_system_frame_expected;
static uint32_t g_system_frame_id;
static uint32_t g_system_frame_tick;
/* 独立保存接收时间，不改变原来反馈槽位和接口的布局。 */
static volatile uint32_t g_motion_sequence[STEP_MOTOR_MAX_ADDR];
static volatile uint32_t g_position_tick_ms[STEP_MOTOR_MAX_ADDR];
static volatile uint32_t g_speed_tick_ms[STEP_MOTOR_MAX_ADDR];

/* 中断更新反馈，初始化代码只读。计数用于区分旧缓存和本次等待的新应答。
 * 调试时可查看 g_homing_feedback[0/1]，分别对应 1、2 号电机。
 * valid 为 0 表示尚无有效应答，此时 status 的初始值没有业务意义。 */
typedef struct {
    volatile uint8_t valid;
    volatile uint8_t status;
    volatile uint32_t reply_count;
} StepMotorHomingFeedback;

static StepMotorHomingFeedback g_homing_feedback[STEP_MOTOR_MAX_ADDR];

static volatile StepMotorHomeParams g_home_params[STEP_MOTOR_MAX_ADDR];
/* 保存设置指令的真实应答，不把 CAN 入队成功误当作驱动器接受。 */
typedef struct {
    int32_t left_value;
    int32_t right_value;
    uint32_t left_count;
    uint32_t right_count;
    uint32_t enable_count;
    uint8_t left_result;
    uint8_t right_result;
    uint8_t enable_result;
    uint8_t enabled;
    int32_t torque_value;
    int32_t timeout_value;
    uint32_t torque_count;
    uint32_t timeout_count;
    uint8_t torque_result;
    uint8_t timeout_result;
    uint32_t abort_count;
    uint32_t zero_count;
    uint8_t abort_result;
    uint8_t zero_result;
} StepMotorLimitAck;
static volatile StepMotorLimitAck g_limit_ack[STEP_MOTOR_MAX_ADDR];
/* 参数应答为 23 字节，按 8 + 8 + 7 接收；残包不用于更新业务缓存。 */
static uint8_t g_home_params_buf[23];
static uint8_t g_home_params_len = 0;
static void StepMotor_HomeParamsReply_Store(void);

/* 位置与左右限位设置应答都是 10 字节，拆成 8+2 两帧，公用拼装缓冲：
 *   g_pos_len = 0   空闲
 *   g_pos_len = 8   已收到第 1 帧(8 字节)，等第 2 帧(校验和+帧尾 2 字节)
 *   g_pos_len = 10  拼装完成，待 StepMotor_PosReply_Store() 校验入库 */
static uint8_t g_pos_buf[10];
static uint8_t g_pos_len = 0;

static void StepMotor_PosReply_Store(void);


/* ===================== 非阻塞读取：Request（发请求） ===================== */

/**
 * @brief  向 addr 号电机发"读转速"命令（非阻塞，发完立即返回，不等应答）
 * @param  addr 电机地址 1~4
 * @retval HAL_OK 发送成功；HAL_BUSY CAN 邮箱忙（没发出去，下个周期再试）；HAL_ERROR 地址非法
 *
 * @用法
 *   StepMotor_ReadSpeed_Request(0x01);   // 向 1号电机要转速
 *   vTaskDelay(20);                      // 等应答到达（回调自动解析缓存）
 *   int16_t rpm = 0;
 *   if (StepMotor_GetSpeed(0x01, &rpm) == HAL_OK)
 *       printf("motor1 rpm = %d\n", rpm);
 *
 * @注意 本函数只负责"问"，答案稍后用 StepMotor_GetSpeed 取
 */
HAL_StatusTypeDef StepMotor_ReadSpeed_Request(u8 addr)
{
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR)
        return HAL_ERROR;

    /* CAN 邮箱全忙就跳过（不阻塞任务），等下个周期再发 */
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0)
        return HAL_BUSY;

    StepMotor_ReadRequest req;
    req.header   = 0xC5;
    req.addr     = addr;
    req.cmd      = 0x29;    // 0x29 = 读速度
    req.end      = 0x5C;
    req.checksum = (uint8_t)(req.header + req.addr + req.cmd);

    return CAN_Driver_SendExtendedData(0x00001009,
                                (uint8_t *)&req, sizeof(req), 10);
}


/**
 * @brief  向 addr 号电机发"读位置"命令（非阻塞，发完立即返回，不等应答）
 * @param  addr 电机地址 1~4
 * @retval HAL_OK 发送成功；HAL_BUSY CAN 邮箱忙（没发出去，下个周期再试）；HAL_ERROR 地址非法
 *
 * @用法
 *   StepMotor_ReadPosition_Request(0x01);   // 向 1号电机要位置
 *   vTaskDelay(20);
 *   int32_t pos = 0;
 *   if (StepMotor_GetPosition(0x01, &pos) == HAL_OK)
 *       printf("motor1 pos = %d\n", (int)pos);
 */
HAL_StatusTypeDef StepMotor_ReadPosition_Request(u8 addr)
{
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR)
        return HAL_ERROR;

    /* CAN 邮箱全忙就跳过（不阻塞） */
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0)
        return HAL_BUSY;

    StepMotor_ReadRequest req;
    req.header   = 0xC5;
    req.addr     = addr;
    req.cmd      = 0x2A;    // 0x2A = 读位置
    req.end      = 0x5C;
    req.checksum = (uint8_t)(req.header + req.addr + req.cmd);

    /* 注意：读位置请求与读速度请求共用一个 CAN ID 0x00001009，
       靠帧内 cmd 字节区分；若电机手册要求不同 ID，在这里改 */
    return CAN_Driver_SendExtendedData(0x00001009,
                                (uint8_t *)&req, sizeof(req), 10);
}


/* ===================== 非阻塞读取：Get（读缓存） ===================== */

/**
 * @brief  读某台电机缓存的最新转速
 * @param  addr      电机地址 1~4
 * @param  speed_rpm 输出：转速（rpm，int16 有符号，正 = 正转）
 * @retval HAL_OK    拿到有效数据（speed_rpm 被更新）
 * @retval HAL_BUSY  这台电机还没收到过应答（speed_rpm 保持原值）
 * @retval HAL_ERROR 地址非法
 *
 * @用法
 *   int16_t rpm = 0;
 *   if (StepMotor_GetSpeed(0x01, &rpm) == HAL_OK)
 *       printf("motor1 rpm = %d\n", rpm);
 *
 * @注意 缓存只由接收回调更新，本函数只读不改，可放心高频调用
 */
HAL_StatusTypeDef StepMotor_GetSpeed(u8 addr, int16_t *speed_rpm)
{
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR)
        return HAL_ERROR;

    StepMotorReadSlot *s = &g_read_slots[addr - 1];
    if (!s->valid)
        return HAL_BUSY;

    if (speed_rpm) *speed_rpm = s->rpm;
    return HAL_OK;
}


/**
 * @brief  读某台电机缓存的最新位置
 * @param  addr     电机地址 1~4
 * @param  position 输出：位置（步数，51200 = 1 圈）
 * @retval HAL_OK    拿到有效数据（position 被更新）
 * @retval HAL_BUSY  这台电机还没收到过应答（position 保持原值）
 * @retval HAL_ERROR 地址非法
 *
 * @用法
 *   int32_t pos = 0;
 *   if (StepMotor_GetPosition(0x01, &pos) == HAL_OK)
 *       printf("motor1 pos = %d\n", (int)pos);
 */
HAL_StatusTypeDef StepMotor_GetPosition(u8 addr, int32_t *position)
{
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR)
        return HAL_ERROR;

    StepMotorReadSlot *s = &g_read_slots[addr - 1];
    if (!s->pos_valid)
        return HAL_BUSY;

    if (position) *position = s->pos;
    return HAL_OK;
}


HAL_StatusTypeDef StepMotor_GetMotionFeedback(uint8_t addr, StepMotorMotionFeedback *feedback)
{
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR || feedback == NULL)
        return HAL_ERROR;
    uint8_t index = (uint8_t)(addr - 1);
    /* 读取途中收到 CAN 应答时重读，避免把一次缓存更新当成反馈丢失。 */
    for (uint8_t attempt = 0; attempt < 3U; ++attempt)
    {
        uint32_t before = g_motion_sequence[index];
        if (before & 1U) continue;
        uint8_t valid = g_read_slots[index].valid && g_read_slots[index].pos_valid;
        StepMotorMotionFeedback snapshot;
        snapshot.position = g_read_slots[index].pos;
        snapshot.speed_rpm = g_read_slots[index].rpm;
        snapshot.position_tick_ms = g_position_tick_ms[index];
        snapshot.speed_tick_ms = g_speed_tick_ms[index];
        if (before != g_motion_sequence[index]) continue;
        uint32_t now = HAL_GetTick();
        if (!valid || now - snapshot.position_tick_ms > 300U || now - snapshot.speed_tick_ms > 300U)
            return HAL_BUSY;
        *feedback = snapshot;
        return HAL_OK;
    }
    return HAL_BUSY;
}

/* ===================== 应答解析（接收回调专用，不用手动调用） ===================== */

/**
 * @brief  解析电机应答帧并缓存（按帧内 addr 存到对应槽位）
 * @param  msg 一条完整的扩展帧 CAN 消息
 *
 * @用法：不用你手动调用！接收链路已接好：
 *   CAN 中断 -> StepMotor_Callback(communication_task.c) -> StepperFeedback_Receive -> 本函数
 *   你只需在任务里"先 Request、后 Get"
 *
 * @注意 支持以下应答：
 *       读速度 0x29：单帧 8 字节，直接解析；
 *       读位置 0x2A：10 字节拆成 8+2 两帧，需要拼装。
 *       回零状态 0x96：单帧 7 字节，按电机地址分别缓存。
 *       回零参数 0x94：23 字节拆成 8+8+7，缓存真实限位供核对。
 *       限位设置 0x90、0x98、0x99：单独记录结果，不改写实际位置缓存。
 *       帧头/地址/功能码/结果/校验和任一不合法都会静默丢弃
 */
static uint32_t StepMotor_ReadBigEndian32(const uint8_t *bytes)
{
    return ((uint32_t)bytes[0] << 24) | ((uint32_t)bytes[1] << 16) |
           ((uint32_t)bytes[2] << 8) | bytes[3];
}

/* 返回1表示本包属于系统快照，已处理；返回0才交给原有应答解析。
 * 原来的位置、限位等缓存和接口保持不变，快照不改写运动控制状态。 */
static uint8_t StepMotor_ParseSystemSnapshot(const CAN_Message_t *msg)
{
    uint32_t now = HAL_GetTick();
    uint8_t has_header = msg->dlc >= 6 && msg->data[0] == 0xC5 &&
        msg->data[1] >= 1 && msg->data[1] <= STEP_MOTOR_MAX_ADDR &&
        ((msg->data[2] >= 0x20 && msg->data[2] <= 0x32) ||
         msg->data[2] == 0x64 || (msg->data[2] >= 0x90 && msg->data[2] <= 0x99) ||
         msg->data[2] >= 0xF8);
    if (has_header && (msg->data[2] == 0x31 || msg->data[2] == 0x32))
    {
        g_system_frame_len = 0;
        if (msg->data[2] == 0x32) { for (uint8_t i = 0; i < msg->dlc; i++) g_mode_raw[i] = msg->data[i]; g_mode_raw_len = msg->dlc; }
        if (msg->dlc != 8 || msg->data[3] != 1) return 1;
        for (uint8_t i = 0; i < 8; i++) g_system_frame[i] = msg->data[i];
        if (msg->data[2] == 0x31) g_system_frame_expected = 46;
        else g_system_frame_expected = 0; /* 驱动参数尾部字段可能随固件扩展，模式字段固定，按完整校验帧接收。 */
        g_system_frame_len = 8;
        g_system_frame_id = msg->id;
        g_system_frame_tick = now;
        g_home_params_len = 0;
        g_pos_len = 0;
        return 1;
    }
    if (g_system_frame_len == 0) return 0;
    if (now - g_system_frame_tick > 50U || msg->id != g_system_frame_id || has_header)
    {
        g_system_frame_len = 0;
        return 0;
    }
    uint8_t remaining = (uint8_t)(g_system_frame_expected - g_system_frame_len);
    uint8_t expected = remaining;
    if (g_system_frame_expected == 0) expected = msg->dlc;
    if (expected > 8) expected = 8;
    if (msg->dlc != expected || expected == 0 || g_system_frame_len + expected > sizeof(g_system_frame))
    {
        g_system_frame_len = 0;
        return 0;
    }
    for (uint8_t i = 0; i < expected; i++)
        g_system_frame[g_system_frame_len + i] = msg->data[i];
    g_system_frame_len += expected;
    if (g_system_frame[2] == 0x32) { for (uint8_t i = 0; i < g_system_frame_len; i++) g_mode_raw[i] = g_system_frame[i]; g_mode_raw_len = g_system_frame_len; }
    if (g_system_frame_expected != 0 && g_system_frame_len != g_system_frame_expected) return 1;
    if (g_system_frame_expected == 0)
    {
        if (g_system_frame_len < 37 || g_system_frame[g_system_frame_len - 1] != 0x5C)
        {
            if (msg->dlc < 8) g_system_frame_len = 0;
            return 1;
        }
    }
    uint8_t length = g_system_frame_len;
    g_system_frame_len = 0;
    uint8_t sum = 0;
    for (uint8_t i = 0; i < length - 2; i++) sum += g_system_frame[i];
    if (sum != g_system_frame[length - 2] || g_system_frame[length - 1] != 0x5C) return 1;

    uint8_t index = (uint8_t)(g_system_frame[1] - 1);
    Converter_Float voltage;
    if (g_system_frame[2] == 0x31)
    {
        voltage.bytes[0] = g_system_frame[7];
        voltage.bytes[1] = g_system_frame[6];
        voltage.bytes[2] = g_system_frame[5];
        voltage.bytes[3] = g_system_frame[4];
        if (!(voltage.f_val >= 0.0f && voltage.f_val <= 100.0f)) return 1;
    }
    g_system_sequence[index]++;
    if (g_system_frame[2] == 0x31)
    {
        g_system_snapshot[index].voltage_mv = (uint32_t)(voltage.f_val * 1000.0f + 0.5f);
        g_system_snapshot[index].current_ma = (int16_t)(((uint16_t)g_system_frame[8] << 8) | g_system_frame[9]);
        g_system_snapshot[index].rpm = (int16_t)(((uint16_t)g_system_frame[22] << 8) | g_system_frame[23]);
        g_system_snapshot[index].target_position = (int32_t)StepMotor_ReadBigEndian32(&g_system_frame[24]);
        g_system_snapshot[index].actual_position = (int32_t)StepMotor_ReadBigEndian32(&g_system_frame[28]);
        g_system_snapshot[index].position_error = (int32_t)StepMotor_ReadBigEndian32(&g_system_frame[32]);
        g_system_snapshot[index].enable_state = g_system_frame[40];
        g_system_snapshot[index].arrived = g_system_frame[41];
        g_system_snapshot[index].clogged = g_system_frame[42];
        g_system_snapshot[index].frame_tick_ms = now;
        g_system_snapshot[index].frame_count++;
    }
    else
    {
        g_system_snapshot[index].run_mode = g_system_frame[4];
        g_system_snapshot[index].mode_tick_ms = now;
        g_system_snapshot[index].mode_count++;
    }
    g_system_sequence[index]++;
    return 1;
}

void StepMotor_ParseReply(const CAN_Message_t *msg)
{
    if (msg == NULL || !msg->is_extended || msg->is_remote || msg->dlc > 8)
        return;

    if (StepMotor_ParseSystemSnapshot(msg)) return;

    if (g_home_params_len != 0)
    {
        uint8_t remaining = (uint8_t)(23 - g_home_params_len);
        uint8_t expected_length = remaining;
        if (expected_length > 8)
            expected_length = 8;

        /* 新应答到来时丢弃残包，避免把别的电机或功能码混入参数。 */
        uint8_t new_reply = 0;
        if (msg->dlc >= 6 && msg->data[0] == 0xC5 &&
            msg->data[1] >= 1 && msg->data[1] <= STEP_MOTOR_MAX_ADDR)
        {
            if (msg->data[2] == 0x64 || msg->data[2] == 0x95 || msg->data[2] == 0x20 || msg->data[2] == 0x23 || msg->data[2] == 0x24 ||
                msg->data[2] == 0x29 || msg->data[2] == 0x2A ||
                msg->data[2] == 0x94 || msg->data[2] == 0x96 ||
                msg->data[2] == 0x90 || msg->data[2] == 0x98 || msg->data[2] == 0x99 ||
                msg->data[2] == 0x93 || msg->data[2] == 0xF8)
                new_reply = 1;
        }

        if (!new_reply && msg->dlc == expected_length)
        {
            for (uint8_t i = 0; i < msg->dlc; i++)
                g_home_params_buf[g_home_params_len + i] = msg->data[i];
            g_home_params_len += msg->dlc;
            if (g_home_params_len == 23)
            {
                StepMotor_HomeParamsReply_Store();
                g_home_params_len = 0;
            }
            return;
        }
        g_home_params_len = 0;
    }

    /* ---- 第 1 步：处理位置或限位应答的第 2 帧（校验和 + 帧尾） ---- */
    if (g_pos_len == 8)   // 上次已收到 8 字节的第 1 帧，正在等第 2 帧
    {
        if (msg->dlc == 2)
        {
            /* 校验和也可能等于 0xC5，应按长度识别续帧，不能只看第一个字节。 */
            g_pos_buf[8] = msg->data[0];
            g_pos_buf[9] = msg->data[1];
            g_pos_len = 10;
            StepMotor_PosReply_Store();
            return;
        }

        /* 收到新的完整应答，丢弃残缺位置包，再正常解析新应答。 */
        g_pos_len = 0;
    }

    /* ---- 第 2 步：新帧合法性初筛 ---- */
    if (msg->dlc < 6 || msg->data[0] != 0xC5)   // 帧头不对或太短，丢弃
        return;

    uint8_t addr = msg->data[1];
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR) // 地址越界，丢弃
        return;

    /* ---- 第 3 步：按功能码分派 ---- */
    /* 设置被拒绝时可能只有6字节错误应答，不能把明确拒绝当成完全没回复。 */
    if ((msg->data[2] == 0x64 || msg->data[2] == 0x95) && msg->dlc == 6)
    {
        uint8_t sum = (uint8_t)(msg->data[0] + msg->data[1] + msg->data[2] + msg->data[3]);
        if (msg->data[4] != sum || msg->data[5] != 0x5C) return;
        if (msg->data[2] == 0x64)
        {
            g_limit_ack[addr - 1].torque_result = msg->data[3];
            g_limit_ack[addr - 1].torque_value = 0;
            g_limit_ack[addr - 1].torque_count++;
        }
        else
        {
            g_limit_ack[addr - 1].timeout_result = msg->data[3];
            g_limit_ack[addr - 1].timeout_value = 0;
            g_limit_ack[addr - 1].timeout_count++;
        }
        return;
    }

    if (msg->data[2] == 0x64)
    {
        if (msg->dlc != 8 || msg->data[7] != 0x5C) return;
        uint8_t sum = 0;
        for (uint8_t i = 0; i < 6; i++) sum += msg->data[i];
        if (sum != msg->data[6]) return;
        g_limit_ack[addr - 1].torque_value = ((uint16_t)msg->data[4] << 8) | msg->data[5];
        g_limit_ack[addr - 1].torque_result = msg->data[3];
        g_limit_ack[addr - 1].torque_count++;
        return;
    }

    if ((msg->data[2] == 0x93 || msg->data[2] == 0xF8) && msg->dlc == 6)
    {
        uint8_t checksum = (uint8_t)(msg->data[0] + msg->data[1] + msg->data[2] + msg->data[3]);
        if (msg->data[4] != checksum || msg->data[5] != 0x5C)
            return;
        if (msg->data[2] == 0x93)
        {
            g_limit_ack[addr - 1].abort_result = msg->data[3];
            g_limit_ack[addr - 1].abort_count++;
        }
        else
        {
            g_limit_ack[addr - 1].zero_result = msg->data[3];
            g_limit_ack[addr - 1].zero_count++;
        }
        return;
    }
    if ((msg->data[2] == 0x90 || msg->data[2] == 0x98) && msg->dlc == 6)
    {
        uint8_t checksum = (uint8_t)(msg->data[0] + msg->data[1] + msg->data[2] + msg->data[3]);
        if (msg->data[4] != checksum || msg->data[5] != 0x5C)
            return;
        if (msg->data[2] == 0x90)
        {
            g_limit_ack[addr - 1].left_result = msg->data[3];
            g_limit_ack[addr - 1].left_count++;
        }
        else
        {
            g_limit_ack[addr - 1].right_result = msg->data[3];
            g_limit_ack[addr - 1].right_count++;
        }
        return;
    }

    if (msg->data[2] == 0x99)
    {
        if (msg->dlc != 7 || msg->data[6] != 0x5C)
            return;
        uint8_t checksum = 0;
        for (uint8_t i = 0; i < 5; i++) checksum += msg->data[i];
        if (msg->data[5] != checksum)
            return;
        g_limit_ack[addr - 1].enable_result = msg->data[3];
        g_limit_ack[addr - 1].enabled = msg->data[4];
        g_limit_ack[addr - 1].enable_count++;
        return;
    }

    if ((msg->data[2] == 0x90 || msg->data[2] == 0x98 || msg->data[2] == 0x95) && msg->dlc == 8)
    {
        for (uint8_t i = 0; i < 8; i++) g_pos_buf[i] = msg->data[i];
        g_pos_len = 8;
        return;
    }
    if (msg->data[2] == 0x94)
    {
        if (msg->dlc != 8 || msg->data[3] != 1)
            return;
        for (uint8_t i = 0; i < 8; i++)
            g_home_params_buf[i] = msg->data[i];
        g_home_params_len = 8;
        return;
    }

    if (msg->data[2] == 0x96)
    {
        /* 只接受完整的成功应答，避免错误帧被误判为回零完成。 */
        if (msg->dlc != 7 || msg->data[3] != 0x01 || msg->data[6] != 0x5C)
            return;

        if (msg->data[4] > STEP_MOTOR_HOMING_FAILED)
            return;

        uint8_t sum = 0;
        for (uint8_t i = 0; i < 5; i++)
            sum += msg->data[i];

        if (msg->data[5] != sum)
            return;

        StepMotorHomingFeedback *feedback = &g_homing_feedback[addr - 1];
        feedback->status = msg->data[4];
        feedback->valid = 1;
        feedback->reply_count++;
        return;
    }

    if (msg->data[2] == 0x20)
    {
        /* 软件、硬件版本查询只读，不触发回零或修改驱动器参数。 */
        if (msg->dlc != 8 || msg->data[3] != 1 || msg->data[7] != 0x5C) return;
        uint8_t sum = 0;
        for (uint8_t i = 0; i < 6; i++) sum += msg->data[i];
        if (sum != msg->data[6]) return;
        uint8_t index = addr - 1;
        g_diagnostics_sequence[index]++;
        g_diagnostics[index].software_version = msg->data[4];
        g_diagnostics[index].hardware_version = msg->data[5];
        g_diagnostics[index].version_valid = 1;
        g_diagnostics_sequence[index]++;
        return;
    }
    if (msg->data[2] == 0x23)
    {
        if (msg->dlc != 8 || msg->data[3] != 1 || msg->data[7] != 0x5C) return;
        uint8_t sum = 0;
        for (uint8_t i = 0; i < 6; i++) sum += msg->data[i];
        if (sum != msg->data[6]) return;
        uint8_t index = addr - 1;
        g_diagnostics_sequence[index]++;
        g_diagnostics[index].current_ma = (int16_t)(((uint16_t)msg->data[4] << 8) | msg->data[5]);
        g_diagnostics[index].current_tick_ms = HAL_GetTick();
        g_diagnostics[index].current_valid = 1;
        g_diagnostics_sequence[index]++;
        return;
    }

    if (msg->data[2] == 0x29)
    {
        /* 0x29 = 读速度应答，帧格式: C5 addr 29 01 speedH speedL checksum 5C */
        if (msg->dlc != 8 || msg->data[3] != 0x01 || msg->data[7] != 0x5C)
            return;

        /* 校验和 = 前 6 字节（帧头+地址+功能码+结果+速度）累加取低 8 位 */
        uint8_t sum = 0;
        for (uint8_t i = 0; i < 6; i++)
            sum += msg->data[i];
        if (msg->data[6] != sum)
            return;                 // 校验失败，丢弃

        /* 解析转速（int16 大端，有符号，正=正转）并标记该槽位有效 */
        StepMotorReadSlot *s = &g_read_slots[addr - 1];
        g_motion_sequence[addr - 1]++;
        s->rpm   = (int16_t)((msg->data[4] << 8) | msg->data[5]);
        s->valid = 1;
        g_speed_tick_ms[addr - 1] = HAL_GetTick();
        g_motion_sequence[addr - 1]++;
    }
    else if (msg->data[2] == 0x2A || msg->data[2] == 0x24)
    {
        /* 0x2A = 读位置应答第 1 帧: C5 addr 2A 01 pos[0..3]，共 8 字节 */
        if (msg->dlc < 8 || msg->data[3] != 0x01)
            return;

        /* 先把 8 字节存起来，等下一帧把 checksum + 5C 补上（见第 1 步） */
        for (uint8_t i = 0; i < 8; i++)
            g_pos_buf[i] = msg->data[i];
        g_pos_len = 8;
    }
}

/* 位置应答两帧拼装完成后：校验 + 入库（内部函数） */
static void StepMotor_PosReply_Store(void)
{
    /* 帧尾必须是 0x5C */
    if (g_pos_buf[9] != 0x5C)
    {
        g_pos_len = 0;
        return;
    }

    uint8_t addr = g_pos_buf[1];
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR)
    {
        g_pos_len = 0;
        return;
    }

    /* 校验和 = 前 8 字节（帧头+地址+功能码+结果+位置4字节）累加取低 8 位 */
    uint8_t sum = 0;
    for (uint8_t i = 0; i < 8; i++)
        sum += g_pos_buf[i];
    if (g_pos_buf[8] != sum)
    {
        g_pos_len = 0;
        return;
    }

    int32_t value = (int32_t)(((uint32_t)g_pos_buf[4] << 24)
                     | ((uint32_t)g_pos_buf[5] << 16)
                     | ((uint32_t)g_pos_buf[6] << 8)
                     |  (uint32_t)g_pos_buf[7]);
    if (g_pos_buf[2] == 0x24)
    {
        /* 按协议的大端浮点电压解码；非法值不覆盖上一份有效读数。 */
        Converter_Float decoded;
        decoded.bytes[0] = g_pos_buf[7];
        decoded.bytes[1] = g_pos_buf[6];
        decoded.bytes[2] = g_pos_buf[5];
        decoded.bytes[3] = g_pos_buf[4];
        if (decoded.f_val >= 0.0f && decoded.f_val <= 60.0f)
        {
            uint8_t index = addr - 1;
            g_diagnostics_sequence[index]++;
            g_diagnostics[index].voltage_mv = (uint32_t)(decoded.f_val * 1000.0f + 0.5f);
            g_diagnostics[index].voltage_tick_ms = HAL_GetTick();
            g_diagnostics[index].voltage_valid = 1;
            g_diagnostics_sequence[index]++;
        }
    }
    else if (g_pos_buf[2] == 0x95)
    {
        g_limit_ack[addr - 1].timeout_value = value;
        g_limit_ack[addr - 1].timeout_result = g_pos_buf[3];
        g_limit_ack[addr - 1].timeout_count++;
    }
    else if (g_pos_buf[2] == 0x90)
    {
        g_limit_ack[addr - 1].left_value = value;
        g_limit_ack[addr - 1].left_result = g_pos_buf[3];
        g_limit_ack[addr - 1].left_count++;
    }
    else if (g_pos_buf[2] == 0x98)
    {
        g_limit_ack[addr - 1].right_value = value;
        g_limit_ack[addr - 1].right_result = g_pos_buf[3];
        g_limit_ack[addr - 1].right_count++;
    }
    else
    {
        StepMotorReadSlot *s = &g_read_slots[addr - 1];
        g_motion_sequence[addr - 1]++;
        s->pos = value;
        s->pos_valid = 1;
        g_position_tick_ms[addr - 1] = HAL_GetTick();
        g_motion_sequence[addr - 1]++;
    }
    g_pos_len = 0;   // 复位状态机，等待下一次拼装
}

/* 统一按高字节在前读取 32 位字段，限位的有符号含义在调用处转换。 */
static uint32_t StepMotor_ReadU32BE(const uint8_t *bytes)
{
    return ((uint32_t)bytes[0] << 24) | ((uint32_t)bytes[1] << 16) |
           ((uint32_t)bytes[2] << 8) | (uint32_t)bytes[3];
}

static void StepMotor_HomeParamsReply_Store(void)
{
    if (g_home_params_buf[22] != 0x5C || g_home_params_buf[4] > 1 ||
        g_home_params_buf[5] > STEP_MOTOR_HOMING_FAILED || g_home_params_buf[20] > 1)
        return;

    uint8_t checksum = 0;
    for (uint8_t i = 0; i < 21; i++)
        checksum += g_home_params_buf[i];
    if (checksum != g_home_params_buf[21])
        return;

    uint8_t index = (uint8_t)(g_home_params_buf[1] - 1);
    volatile StepMotorHomeParams *params = &g_home_params[index];
    params->left_limit = (int32_t)StepMotor_ReadU32BE(&g_home_params_buf[8]);
    params->right_limit = (int32_t)StepMotor_ReadU32BE(&g_home_params_buf[16]);
    params->timeout_ms = StepMotor_ReadU32BE(&g_home_params_buf[12]);
    params->current_ma = (uint16_t)(((uint16_t)g_home_params_buf[6] << 8) | g_home_params_buf[7]);
    params->auto_home = g_home_params_buf[4];
    params->homing_status = g_home_params_buf[5];
    params->limits_enabled = g_home_params_buf[20];
    params->valid = 1;
    params->last_update_ms = HAL_GetTick();
    params->reply_count++;

    g_homing_feedback[index].status = params->homing_status;
    g_homing_feedback[index].valid = 1;
    g_homing_feedback[index].reply_count++;
}


/* ===================== 阻塞读取（尽量别用） ===================== */

/**
 * @brief  阻塞版读转速：发请求 + 原地等应答，最多等 10ms
 * @param  addr      电机地址 1~4
 * @param  speed_rpm 输出：转速（rpm）
 * @retval HAL_OK 成功；HAL_TIMEOUT 10ms 内没等到应答；HAL_ERROR 地址非法或发送失败
 *
 * @用法
 *   int16_t rpm = 0;
 *   if (StepMotor_ReadSpeed(0x01, &rpm) == HAL_OK)
 *       printf("rpm = %d\n", rpm);
 *
 * @注意 等待期间会临时关闭 CAN 接收中断，其它 CAN 帧会收不到；
 *       任务里想读多台电机，请用非阻塞的 Request + Get 组合
 */
HAL_StatusTypeDef StepMotor_ReadSpeed(u8 addr, int16_t *speed_rpm)
{
    if (speed_rpm == NULL)
        return HAL_ERROR;

    /* 构造命令帧 */
    StepMotor_ReadRequest req;
    req.header   = 0xC5;
    req.addr     = addr;
    req.cmd      = 0x29;
    req.end      = 0x5C;
    req.checksum = (uint8_t)(req.header + req.addr + req.cmd);

    /* 发送 */
    HAL_StatusTypeDef ret = CAN_Driver_SendExtendedData(0x00001009,
                                (uint8_t *)&req, sizeof(req), 10);
    if (ret != HAL_OK)
        return ret;

    /* 临时关 RX0 中断，防止 ISR 把应答抢走 */
    HAL_CAN_DeactivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

    /* 轮询等待应答（最多 10ms），直接调 HAL 读 FIFO */
    CAN_RxHeaderTypeDef rxHdr;
    uint8_t rxData[8];
    ret = HAL_TIMEOUT;
    uint32_t tick = HAL_GetTick();
    while ((HAL_GetTick() - tick) < 10)
    {
        if (HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) > 0)
        {
            if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &rxHdr, rxData) == HAL_OK)
            {
                /* 校验：帧头+地址+功能码+结果+速度，共 6 字节累加应等于校验字节 */
                uint8_t sum = 0;
                for (int i = 0; i < 6; i++) sum += rxData[i];
                if (rxHdr.DLC >= 7
                    && rxData[0] == 0xC5
                    && rxData[1] == addr
                    && rxData[2] == 0x29
                    && rxData[3] == 0x01
                    && rxData[6] == sum)
                {
                    *speed_rpm = (int16_t)((rxData[4] << 8) | rxData[5]);
                    ret = HAL_OK;
                    break;
                }
            }
        }
    }

    /* 恢复中断 */
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
    return ret;
}


/* ===================== 调试辅助 ===================== */

/**
 * @brief  调试辅助：HAL 状态枚举转字符串
 * @用法
 *   printf("ret = %s\n", HAL_Status2Str(StepMotor_SpeedMode_Run(0x01, 0, 100, 60.f)));
 *   // 打印：ret = HAL_OK / HAL_BUSY / HAL_ERROR / HAL_TIMEOUT
 */
const char* HAL_Status2Str(HAL_StatusTypeDef status)
{
    switch(status)
    {
        case HAL_OK:
            return "HAL_OK";
        case HAL_ERROR:
            return "HAL_ERROR";
        case HAL_BUSY:
            return "HAL_BUSY";
        case HAL_TIMEOUT:
            return "HAL_TIMEOUT";
        default:
            return "UNKNOWN";
    }
}








HAL_StatusTypeDef Homing(uint8_t add,uint8_t Smode, uint8_t Dir ,uint32_t speed ,uint16_t Scur)
{
    if (add < 1 || add > STEP_MOTOR_MAX_ADDR)
        return HAL_ERROR;

    /* 新一轮回零不能沿用上一轮的完成状态；应答计数保留，便于调试。 */
    g_homing_feedback[add - 1].valid = 0;

    Converter_U32 speed_value;
    Converter_U16 current_value;
    speed_value.u32_val = speed;
    current_value.u16_val = Scur;

    /* 按原协议组帧，速度和电流采用高字节在前的顺序。 */
    StepMotor_sethoming frame;
    frame.header = 0xC5;
    frame.addr = add;
    frame.cmd = 0x91;
    frame.XW = Smode;
    frame.dir = Dir;
    frame.speed[0] = speed_value.bytes[3];
    frame.speed[1] = speed_value.bytes[2];
    frame.speed[2] = speed_value.bytes[1];
    frame.speed[3] = speed_value.bytes[0];
    frame.current[0] = current_value.bytes[1];
    frame.current[1] = current_value.bytes[0];
    frame.end = 0x5C;

    frame.checksum = 0;
    uint8_t *frame_bytes = (uint8_t *)&frame;
    for (uint8_t i = 0; i < 11; i++)
        frame.checksum += frame_bytes[i];

    HAL_StatusTypeDef send_result =
        CAN_Driver_SendExtendedData(0x00001000, (uint8_t *)&frame, sizeof(frame), 10);
    HAL_Delay(2);
    return send_result;

}


/* 与官方例程smd_stop_now一致，使用立即停止指令，不发送新的运行目标。
 * HAL_OK只代表发送成功；调用方还必须读取新速度反馈，核对确实停稳。 */
HAL_StatusTypeDef StepMotor_StopNow(uint8_t addr)
{
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR) return HAL_ERROR;
    uint8_t cmd[5] = {0xC5, addr, 0xFC, 0, 0x5C};
    cmd[3] = (uint8_t)(cmd[0] + cmd[1] + cmd[2]);
    HAL_StatusTypeDef result = CAN_Driver_SendExtendedData(0x00001000, cmd, sizeof(cmd), 10);
    HAL_Delay(2);
    return result;
}
/* 失能只解除输出，不保存参数、不清零、不启动新运动。 */
HAL_StatusTypeDef StepMotor_Disable(uint8_t addr)
{
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR) return HAL_ERROR;
    uint8_t cmd[6] = {0xC5, addr, 0xFA, 1, 0, 0x5C};
    cmd[4] = (uint8_t)(cmd[0] + cmd[1] + cmd[2] + cmd[3]);
    HAL_StatusTypeDef result = CAN_Driver_SendExtendedData(0x00001000, cmd, sizeof(cmd), 10);
    HAL_Delay(2);
    return result;
}

/* 等待失败或超时后，明确要求驱动器退出回零，不能仅在主控里结束等待。 */
HAL_StatusTypeDef StepMotor_AbortHoming(uint8_t addr)
{
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR)
        return HAL_ERROR;

    uint8_t cmd[5];
    cmd[0] = 0xC5;
    cmd[1] = addr;
    cmd[2] = 0x93;
    cmd[3] = (uint8_t)(cmd[0] + cmd[1] + cmd[2]);
    cmd[4] = 0x5C;

    HAL_StatusTypeDef send_result =
        CAN_Driver_SendExtendedData(0x00001006, cmd, sizeof(cmd), 10);
    HAL_Delay(2);
    return send_result;
}

HAL_StatusTypeDef Set_Zero_Homing(uint8_t addr)
{
 uint8_t cmd[]={0xc5,0x01,0xf8,0xbe,0x5c};
 cmd[1]=addr;
 cmd[3]=(uint8_t)(0xC5+addr+0xf8);

 HAL_StatusTypeDef ret= CAN_Driver_SendExtendedData(0x00001006,(uint8_t *)&cmd, sizeof(cmd), 10);
 HAL_Delay(2);
 return ret;

}


HAL_StatusTypeDef Open_Or_Off_Limit(uint8_t addr,uint8_t state)
{
	
 uint8_t cmd[]={0xc5,0x01,0x99,0x00,0x00,0x5c};
 cmd[1]=addr;
 cmd[3]=state;
 cmd[4]=(uint8_t)(0xC5+addr+0x99+state);

 HAL_StatusTypeDef ret= CAN_Driver_SendExtendedData(0x00001006,(uint8_t *)&cmd, sizeof(cmd), 10);
 HAL_Delay(10);
 return ret;

}



/* 查询请求只负责发送，接收仍走原来的 CAN 中断与解析入口。 */
HAL_StatusTypeDef StepMotor_ReadHoming_Request(uint8_t addr)
{
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR)
        return HAL_ERROR;

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0)
        return HAL_BUSY;

    uint8_t cmd[5];
    cmd[0] = 0xC5;
    cmd[1] = addr;
    cmd[2] = 0x96;
    cmd[3] = (uint8_t)(cmd[0] + cmd[1] + cmd[2]);
    cmd[4] = 0x5C;

    return CAN_Driver_SendExtendedData(0x00001006, cmd, sizeof(cmd), 10);
}

HAL_StatusTypeDef StepMotor_GetSetupReply(uint8_t addr, uint8_t command, StepMotorSetupReply *reply)
{
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR || reply == NULL)
        return HAL_ERROR;

    volatile StepMotorLimitAck *cache = &g_limit_ack[addr - 1];
    volatile uint32_t *count;
    volatile uint8_t *result;
    volatile int32_t *value = NULL;
    switch (command)
    {
        case 0x64: count = &cache->torque_count; result = &cache->torque_result; value = &cache->torque_value; break;
        case 0x95: count = &cache->timeout_count; result = &cache->timeout_result; value = &cache->timeout_value; break;
        case 0x93: count = &cache->abort_count; result = &cache->abort_result; break;
        case 0xF8: count = &cache->zero_count; result = &cache->zero_result; break;
        case 0x90: count = &cache->left_count; result = &cache->left_result; value = &cache->left_value; break;
        case 0x98: count = &cache->right_count; result = &cache->right_result; value = &cache->right_value; break;
        case 0x99: count = &cache->enable_count; result = &cache->enable_result; break;
        default: return HAL_ERROR;
    }
    uint32_t before = *count;
    if (before == 0)
        return HAL_BUSY;
    StepMotorSetupReply snapshot;
    snapshot.reply_count = before;
    snapshot.result = *result;
    snapshot.value = 0;
    if (value != NULL)
        snapshot.value = *value;
    if (command == 0x99)
        snapshot.value = cache->enabled;
    if (before != *count)
        return HAL_BUSY;
    *reply = snapshot;
    return HAL_OK;
}

uint32_t StepMotor_GetHomingReplyCount(uint8_t addr)
{
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR) return 0;
    return g_homing_feedback[addr - 1].reply_count;
}

HAL_StatusTypeDef StepMotor_GetHomingStatus(uint8_t addr, uint8_t *status)
{
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR || status == NULL)
        return HAL_ERROR;

    StepMotorHomingFeedback *feedback = &g_homing_feedback[addr - 1];
    if (!feedback->valid)
        return HAL_BUSY;

    *status = feedback->status;
    return HAL_OK;
}

HAL_StatusTypeDef StepMotor_ReadHomeParams_Request(uint8_t addr)
{
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR)
        return HAL_ERROR;
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0)
        return HAL_BUSY;

    uint8_t cmd[5] = {0xC5, addr, 0x94, 0, 0x5C};
    cmd[3] = (uint8_t)(cmd[0] + cmd[1] + cmd[2]);
    return CAN_Driver_SendExtendedData(0x00001006, cmd, sizeof(cmd), 10);
}

HAL_StatusTypeDef StepMotor_GetHomeParams(uint8_t addr, StepMotorHomeParams *params)
{
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR || params == NULL)
        return HAL_ERROR;

    volatile StepMotorHomeParams *cached = &g_home_params[addr - 1];
    uint32_t before = cached->reply_count;
    if (!cached->valid)
        return HAL_BUSY;

    /* 中断可能更新多个字段，前后计数不一致就等下次再读，不阻塞中断。 */
    StepMotorHomeParams snapshot = *cached;
    if (before != cached->reply_count)
        return HAL_BUSY;
    *params = snapshot;
    return HAL_OK;
}

/* 只在调度器启动前使用：周期查询状态，等待期间保留接收中断。 */
HAL_StatusTypeDef StepMotor_HomingWait(uint8_t addr, uint32_t timeout_ms)
{
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR)
        return HAL_ERROR;

    StepMotorHomingFeedback *feedback = &g_homing_feedback[addr - 1];
    uint32_t initial_reply_count = feedback->reply_count;
    uint32_t start_tick = HAL_GetTick();
    uint32_t last_query_tick = start_tick - STEP_MOTOR_HOMING_QUERY_INTERVAL_MS;
    uint8_t status;

    while ((HAL_GetTick() - start_tick) < timeout_ms)
    {
        uint32_t now = HAL_GetTick();

        if ((now - last_query_tick) >= STEP_MOTOR_HOMING_QUERY_INTERVAL_MS)
        {
            HAL_StatusTypeDef query_result = StepMotor_ReadHoming_Request(addr);
            last_query_tick = now;

            /* 邮箱忙只跳过本次查询；不会重发 0x91，也不会重新启动回零。 */
            if (query_result != HAL_OK && query_result != HAL_BUSY)
                return query_result;
        }

        /* 只接受本次等待开始后的新应答，不把旧缓存或无反馈当作成功。 */
        if (feedback->reply_count != initial_reply_count &&
            StepMotor_GetHomingStatus(addr, &status) == HAL_OK)
        {
            if (status == STEP_MOTOR_HOMING_COMPLETED)
                return HAL_OK;

            if (status == STEP_MOTOR_HOMING_FAILED)
                return HAL_ERROR;
        }

        HAL_Delay(1);
    }

    return HAL_TIMEOUT;
}


/**
 * @brief  设置左限位原点位置（功能码 0x90）
 * @param  addr    电机地址 1~4
 * @param  origin  回零零点位置（int32_t，步数，51200 = 1 圈），大端发送
 * @retval HAL_OK 发送成功；HAL_BUSY CAN 邮箱忙；HAL_ERROR 发送失败
 *
 * @协议
 *   下行: C5 addr 90 origin[4] chk 5C        （chk = 前 7 字节累加低 8 位）
 *   上行: C5 addr 90 result origin[4] chk 5C （result: 0x01 = 成功）
 *
 * @用法
 *   StepMotor_SetLeftLimitOrigin(0x01, 51200);  // 1 号电机左限位原点设为 51200
 *
 * @注意 发完有 2ms 延时，不要在中断里调用
 */
HAL_StatusTypeDef StepMotor_SetLeftLimitOrigin(uint8_t addr, int32_t origin)
{
    uint8_t cmd[9];
    cmd[0] = 0xC5;                                  // 帧头
    cmd[1] = addr;                                  // 从机地址
    cmd[2] = 0x90;                                  // 功能码：设置左限位原点
    cmd[3] = (uint8_t)((origin >> 24) & 0xFF);      // Byte1 原点位置高字节
    cmd[4] = (uint8_t)((origin >> 16) & 0xFF);      // Byte2
    cmd[5] = (uint8_t)((origin >> 8)  & 0xFF);      // Byte3
    cmd[6] = (uint8_t)( origin        & 0xFF);      // Byte4 原点位置低字节

    uint8_t sum = 0;
    for (int i = 0; i < 7; i++)
        sum += cmd[i];                              // C5+addr+90+origin[4]
    cmd[7] = sum;                                   // 校验码
    cmd[8] = 0x5C;                                  // 帧尾

    HAL_StatusTypeDef ret = CAN_Driver_SendExtendedData(0x00001002, cmd, sizeof(cmd), 10);
    HAL_Delay(10);
    return ret;
}


/**
 * @brief  设置右限位原点位置（功能码 0x98）
 * @param  addr    电机地址 1~4
 * @param  origin  回零零点位置（int32_t，步数，51200 = 1 圈），大端发送
 * @retval HAL_OK 发送成功；HAL_BUSY CAN 邮箱忙；HAL_ERROR 发送失败
 *
 * @协议
 *   下行: C5 addr 98 origin[4] chk 5C        （chk = 前 7 字节累加低 8 位）
 *   上行: C5 addr 98 result origin[4] chk 5C （result: 0x01 = 成功）
 *
 * @用法
 *   StepMotor_SetRightLimitOrigin(0x01, 51200);  // 1 号电机右限位原点设为 51200
 *
 * @注意 发完有 2ms 延时，不要在中断里调用
 */
HAL_StatusTypeDef StepMotor_SetRightLimitOrigin(uint8_t addr, int32_t origin)
{
    uint8_t cmd[9];
    cmd[0] = 0xC5;                                  // 帧头
    cmd[1] = addr;                                  // 从机地址
    cmd[2] = 0x98;                                  // 功能码：设置右限位原点
    cmd[3] = (uint8_t)((origin >> 24) & 0xFF);      // Byte1 原点位置高字节
    cmd[4] = (uint8_t)((origin >> 16) & 0xFF);      // Byte2
    cmd[5] = (uint8_t)((origin >> 8)  & 0xFF);      // Byte3
    cmd[6] = (uint8_t)( origin        & 0xFF);      // Byte4 原点位置低字节

    uint8_t sum = 0;
    for (int i = 0; i < 7; i++)
        sum += cmd[i];                              // C5+addr+98+origin[4]
    cmd[7] = sum;                                   // 校验码
    cmd[8] = 0x5C;                                  // 帧尾

    HAL_StatusTypeDef ret = CAN_Driver_SendExtendedData(0x00001002, cmd, sizeof(cmd), 10);
    HAL_Delay(10);
    return ret;
}







HAL_StatusTypeDef StepMotor_ReadDiagnostics_Request(uint8_t addr, uint8_t command)
{
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR ||
        (command != 0x20 && command != 0x23 && command != 0x24 && command != 0x31 && command != 0x32)) return HAL_ERROR;
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0) return HAL_BUSY;
    uint8_t frame[5] = {0xC5, addr, command, 0, 0x5C};
    frame[3] = (uint8_t)(frame[0] + frame[1] + frame[2]);
    /* 与官方读取例程保持一致；寻零期间是否持续应答仍需实测。 */
    return CAN_Driver_SendExtendedData(0x00001000, frame, sizeof(frame), 10);
}

HAL_StatusTypeDef StepMotor_GetDiagnostics(uint8_t addr, StepMotorDiagnostics *value)
{
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR || value == NULL) return HAL_ERROR;
    uint8_t index = addr - 1;
    uint32_t before = g_diagnostics_sequence[index];
    if (before & 1U) return HAL_BUSY;
    StepMotorDiagnostics snapshot = g_diagnostics[index];
    if (before != g_diagnostics_sequence[index]) return HAL_BUSY;
    *value = snapshot;
    return HAL_OK;
}

HAL_StatusTypeDef StepMotor_GetSystemSnapshot(uint8_t addr, StepMotorSystemSnapshot *value)
{
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR || value == NULL) return HAL_ERROR;
    uint8_t index = (uint8_t)(addr - 1);
    uint32_t before = g_system_sequence[index];
    if (before & 1U) return HAL_BUSY;
    StepMotorSystemSnapshot snapshot = g_system_snapshot[index];
    if (before != g_system_sequence[index]) return HAL_BUSY;
    if (snapshot.frame_count == 0 && snapshot.mode_count == 0) return HAL_BUSY;
    *value = snapshot;
    return HAL_OK;
}

HAL_StatusTypeDef StepMotor_ZeroAndConfirm(uint8_t addr, uint32_t timeout_ms)
{
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR || timeout_ms == 0) return HAL_ERROR;
    uint32_t stopped_since = 0;
    uint32_t started = HAL_GetTick();
    uint32_t last_query = started - 20U;
    uint32_t zero_tick = 0;
    uint32_t previous_ack = 0;
    uint8_t zero_sent = 0;
    uint8_t zero_accepted = 0;
    uint8_t query_position = 0;
    StepMotorSetupReply reply;
    StepMotorMotionFeedback feedback;

    while ((HAL_GetTick() - started) < timeout_ms)
    {
        uint32_t now = HAL_GetTick();
        if (zero_sent && StepMotor_GetSetupReply(addr, 0xF8, &reply) == HAL_OK &&
            reply.reply_count != previous_ack)
        {
            if (reply.result != 1) return HAL_ERROR;
            zero_accepted = 1;
        }
        if (StepMotor_GetMotionFeedback(addr, &feedback) == HAL_OK)
        {
            uint32_t reference_tick = started;
            if (zero_sent) reference_tick = zero_tick;
            if ((int32_t)(feedback.speed_tick_ms - reference_tick) > 0 &&
                (int32_t)(feedback.position_tick_ms - reference_tick) > 0)
            {
                /* 短暂非零速度只清除停稳计时，不马上结束整个清零流程。
                 * 持续运动会等到本次超时，期间不发送清零，更不重发回零或保持。 */
                if (feedback.speed_rpm != 0)
                {
                    stopped_since = 0;
                }
                else if (!zero_sent)
                {
                    if (stopped_since == 0) stopped_since = now;
                    /* 发送前再观察100毫秒；位置和速度都必须保持新鲜，旧反馈不能凑满时间。 */
                    if (now - stopped_since >= ARM_ZERO_STOP_STABLE_MS &&
                        now - feedback.speed_tick_ms <= ARM_ZERO_FEEDBACK_FRESH_MS &&
                        now - feedback.position_tick_ms <= ARM_ZERO_FEEDBACK_FRESH_MS)
                    {
                        if (StepMotor_GetSetupReply(addr, 0xF8, &reply) == HAL_OK)
                            previous_ack = reply.reply_count;
                        zero_tick = HAL_GetTick();
                        HAL_StatusTypeDef result = Set_Zero_Homing(addr);
                        if (result != HAL_OK) return result;
                        zero_sent = 1;
                    }
                }
                else if (zero_accepted && feedback.position >= -ARM_ZERO_CONFIRM_TOLERANCE_COUNTS &&
                         feedback.position <= ARM_ZERO_CONFIRM_TOLERANCE_COUNTS)
                    return HAL_OK;
            }
        }
        if ((now - last_query) >= 20U)
        {
            last_query = now;
            HAL_StatusTypeDef result;
            if (query_position) result = StepMotor_ReadPosition_Request(addr);
            else result = StepMotor_ReadSpeed_Request(addr);
            query_position = !query_position;
            if (result != HAL_OK && result != HAL_BUSY) return result;
        }
        /* 初始化阶段尚未启动调度器；用短等待让接收中断更新应答缓存。 */
        HAL_Delay(1);
    }
    return HAL_TIMEOUT;
}

HAL_StatusTypeDef StepMotor_SetTorqueLimit(uint8_t addr, uint16_t current_ma)
{
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR || current_ma == 0 || current_ma > 3000) return HAL_ERROR;
    uint8_t frame[7] = {0xC5, addr, 0x64, (uint8_t)(current_ma >> 8), (uint8_t)current_ma, 0, 0x5C};
    for (uint8_t i = 0; i < 5; i++) frame[5] += frame[i];
    return CAN_Driver_SendExtendedData(0x00001000, frame, sizeof(frame), 10);
}
HAL_StatusTypeDef StepMotor_SetHomeTimeout(uint8_t addr, uint32_t timeout_ms)
{
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR || timeout_ms == 0 || timeout_ms > 99000) return HAL_ERROR;
    uint8_t frame[9] = {0xC5, addr, 0x95, (uint8_t)(timeout_ms >> 24), (uint8_t)(timeout_ms >> 16),
                        (uint8_t)(timeout_ms >> 8), (uint8_t)timeout_ms, 0, 0x5C};
    for (uint8_t i = 0; i < 7; i++) frame[7] += frame[i];
    return CAN_Driver_SendExtendedData(0x00001000, frame, sizeof(frame), 10);
}
