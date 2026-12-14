#include "stepmotor.h"
#include "bsp.h"

extern CAN_HandleTypeDef hcan1;   // CubeMX 生成的 CAN1 句柄

/* 电机协议收发状态：一次只发一条完整指令，位置应答按8+2字节拼接。 */
static uint8_t g_pos_buf[10];
static uint8_t g_pos_len;
static uint8_t g_tx_busy, g_tx_used;
static uint32_t g_tx_finished_tick;

/* 任务内等待时让出CPU，让位置查询也能使用发送间隔；调度前沿用HAL延时。 */
static void StepMotor_TxDelay(uint32_t delay_ms)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
        vTaskDelay(pdMS_TO_TICKS(delay_ms));
    else HAL_Delay(delay_ms);
}

/**
 * @brief 电机完整指令统一发送：禁止任务间插包，发完再留足协议间隔。
 * @note  先取得发送权，再等待协议间隔。查询拿不到发送权就返回BUSY，下次轮询重试。
 *        查询一旦取得发送权，运动任务也必须等待，避免高优先级运动指令连续抢占。
 *        3个毫秒刻度用于保证至少2ms实际间隔，不是运动超时或速度限制。
 */
static HAL_StatusTypeDef StepMotor_SendPacket(uint32_t can_id, const uint8_t *data,
                                             uint32_t len, uint8_t wait_bus, uint8_t clear_pos)
{
    uint32_t begin = HAL_GetTick(), now, irq;
    uint8_t acquired;
    HAL_StatusTypeDef result;
    for (;;)
    {
        taskENTER_CRITICAL();
        now = HAL_GetTick();
        acquired = !g_tx_busy;
        if (acquired) g_tx_busy = 1U;
        taskEXIT_CRITICAL();
        if (acquired) break;
        if (!wait_bus || (uint32_t)(now - begin) >= 10U) return HAL_BUSY;
        StepMotor_TxDelay(1U);
    }
    /* 发送权覆盖协议间隔，防止低优先级查询反复错过同一发送时隙。 */
    while (g_tx_used && (uint32_t)(HAL_GetTick() - g_tx_finished_tick) < 3U)
        StepMotor_TxDelay(1U);
    if (clear_pos)
    {
        /* CAN中断优先级0不会被RTOS临界区屏蔽，因此这里只用极短的全局关中断。 */
        irq = __get_PRIMASK();
        __disable_irq();
        g_pos_len = 0U;
        __set_PRIMASK(irq);
    }
    result = CAN_Driver_SendExtendedData(can_id, data, len, 10U);
    begin = HAL_GetTick();
    /* 入邮箱不等于已发到线上；等完整指令发完后才计指令间隔。 */
    while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) != 3U)
    {
        if ((uint32_t)(HAL_GetTick() - begin) >= 10U)
        {
            result = HAL_TIMEOUT;
            break;
        }
        StepMotor_TxDelay(1U);
    }
    taskENTER_CRITICAL();
    g_tx_finished_tick = HAL_GetTick();
    g_tx_used = 1U;
    g_tx_busy = 0U;
    taskEXIT_CRITICAL();
    return result;
}


/**
 * @brief  速度模式：让 addr 号电机按给定转速一直转
 * @param  addr         电机地址 1~4
 * @param  dir          方向 0=反转 / 1=正转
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

    ret = StepMotor_SendPacket(0x00001001, (uint8_t *)&frame, sizeof(frame), 1U, 0U);
    StepMotor_TxDelay(2U); // 发完让出CPU，反馈任务可在下一条运动指令前取得发送权
    return ret;
}


/**
 * @brief  位置模式：让 addr 号电机转到指定位置，到位后自己停
 * @param  addr         电机地址 1~4
 * @param  dir          方向 0=正转 / 1=反转
 * @param  Acceleration 加速度 0~400
 * @param  Speed        运行速度（0~2000 整数）
 * @param  Position     目标位置（步数，51200 = 1 圈）
 * @retval HAL_OK 发送成功；HAL_BUSY CAN 邮箱忙；HAL_ERROR 发送失败
 *
 * @用法
 *   StepMotor_PositionMode_Run(0x01, 0, 100, 60, 51200);
 *   // 1号电机以速度 60 正转一整圈，停在位置 51200
 *   StepMotor_PositionMode_Run(0x02, 1, 100, 30, 25600);
 *   // 2号电机以速度 30 反转半圈，停在位置 25600
 *
 * @注意 本函数发F3相对位置：Position是新增转动量，重复发送会继续运动；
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
    frame.mode         = 0xf3;   // 相对位置模式，不是F2绝对位置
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

    ret = StepMotor_SendPacket(0x00001002, (uint8_t *)&frame, sizeof(frame), 1U, 0U);
    StepMotor_TxDelay(2U);
    return ret;
}
















/* ===================== 应答缓存区（内部使用） ===================== */

/* 每台电机一个槽位（下标 = 地址 - 1），由接收回调解析后更新 */
static StepMotorReadSlot g_read_slots[STEP_MOTOR_MAX_ADDR];

/* 读位置应答是 10 字节、拆成 8+2 两帧发的，这里做两帧拼装缓冲：
 *   g_pos_len = 0   空闲
 *   g_pos_len = 8   已收到第 1 帧(8 字节)，等第 2 帧(校验和+帧尾 2 字节)
 *   g_pos_len = 10  拼装完成，待 StepMotor_PosReply_Store() 校验入库 */
/* 拼包缓冲已与发送互斥状态一起放在文件顶部，避免查询时清除别人的半包。 */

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

    return StepMotor_SendPacket(0x00001009, (uint8_t *)&req, sizeof(req), 0U, 0U);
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
    /* 只有确实拿到发送权才清掉旧半包；BUSY重试不能破坏正在接收的应答。 */
    return StepMotor_SendPacket(0x00001009, (uint8_t *)&req, sizeof(req), 0U, 1U);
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


/* 一次读取位置和更新序号，避免CAN中断恰好在两个字段之间更新。 */
HAL_StatusTypeDef StepMotor_GetPositionSample(u8 addr, StepMotorPositionSample *sample)
{
    StepMotorReadSlot *slot;
    uint32_t irq;
    if (addr < 1U || addr > STEP_MOTOR_MAX_ADDR || sample == NULL) return HAL_ERROR;
    slot = &g_read_slots[addr - 1U];
    /* 必须屏蔽CAN优先级0，保证位置和更新序号属于同一个完整应答。 */
    irq = __get_PRIMASK();
    __disable_irq();
    if (!slot->pos_valid) { __set_PRIMASK(irq); return HAL_BUSY; }
    sample->position = slot->pos;
    sample->sequence = slot->pos_sequence;
    __set_PRIMASK(irq);
    return HAL_OK;
}

/* ===================== 应答解析（接收回调专用，不用手动调用） ===================== */

/**
 * @brief  解析电机应答帧并缓存（按帧内 addr 存到对应槽位）
 * @param  msg 一条完整的扩展帧 CAN 消息
 *
 * @用法：不用你手动调用！接收链路已接好：
 *   CAN 中断 -> StepMotor_Callback(Stepcontrol_task.c) -> Stepcontrol_RxHandle -> 本函数
 *   你只需在任务里"先 Request、后 Get"
 *
 * @注意 支持两种应答：
 *       读速度 0x29：单帧 8 字节，直接解析；
 *       读位置 0x2A：10 字节拆成 8+2 两帧，需要拼装。
 *       帧头/地址/功能码/结果/校验和任一不合法都会静默丢弃
 */
void StepMotor_ParseReply(const CAN_Message_t *msg)
{
    /* ---- 第 1 步：处理读位置应答的"第 2 帧"（2 字节：校验和 + 帧尾） ---- */
    if (g_pos_len == 8 && msg->dlc == 2U) // 第二帧由长度识别，校验字节本身也可能等于C5
    {
        g_pos_buf[8] = msg->data[0];
        g_pos_buf[9] = msg->data[1];
        g_pos_len = 10;
        StepMotor_PosReply_Store();
        return;
    }
    /* 运动指令的短ACK可能穿插在位置两帧之间，不把它误当位置尾帧或清掉半帧。 */

    /* ---- 第 2 步：新帧合法性初筛 ---- */
    if (msg->dlc < 7 || msg->data[0] != 0xC5)   // 帧头不对或太短，丢弃
        return;

    uint8_t addr = msg->data[1];
    if (addr < 1 || addr > STEP_MOTOR_MAX_ADDR) // 地址越界，丢弃
        return;

    /* ---- 第 3 步：按功能码分派 ---- */
    if (msg->data[2] == 0x29)
    {
        /* 0x29 = 读速度应答，帧格式: C5 addr 29 01 speedH speedL checksum 5C */
        if (msg->data[3] != 0x01)   // result 必须 = 成功
            return;

        /* 校验和 = 前 6 字节（帧头+地址+功能码+结果+速度）累加取低 8 位 */
        uint8_t sum = 0;
        for (uint8_t i = 0; i < 6; i++)
            sum += msg->data[i];
        if (msg->data[6] != sum)
            return;                 // 校验失败，丢弃

        /* 解析转速（int16 大端，有符号，正=正转）并标记该槽位有效 */
        StepMotorReadSlot *s = &g_read_slots[addr - 1];
        s->rpm   = (int16_t)((msg->data[4] << 8) | msg->data[5]);
        s->valid = 1;
    }
    else if (msg->data[2] == 0x2A)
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

    /* 解析位置（int32 大端）并标记该槽位有效 */
    StepMotorReadSlot *s = &g_read_slots[addr - 1];
    s->pos = (int32_t)(((uint32_t)g_pos_buf[4] << 24)
                     | ((uint32_t)g_pos_buf[5] << 16)
                     | ((uint32_t)g_pos_buf[6] << 8)
                     |  (uint32_t)g_pos_buf[7]);
    s->pos_valid = 1;
    s->pos_sequence++;
    g_pos_len = 0;   // 复位状态机，等待下一次拼装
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
    HAL_StatusTypeDef ret = StepMotor_SendPacket(0x00001009, (uint8_t *)&req, sizeof(req), 1U, 0U);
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
