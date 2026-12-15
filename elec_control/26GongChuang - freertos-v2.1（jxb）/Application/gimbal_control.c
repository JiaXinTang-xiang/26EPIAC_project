#include "gimbal_control.h"
#include "can.h"
#if GIMBAL_WAIT_ARM_HOME_ENABLE
#include "arm_motion.h"
#endif
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

volatile Gimbal_CanState_t g_gimbal_can;
volatile Gimbal_MotionRegReply_t g_gimbal_motion_regreply;

/* 单个待应答请求。仅任务写，中断只读；发布全部字段时用 PRIMASK。 */
static volatile struct {
    uint32_t number;
    uint32_t tick;
    uint8_t active;
    uint8_t feedback;
    uint8_t rid;
    uint8_t expectedcmd;
    uint8_t motion_reg;
} pending;

static const uint8_t parameter_rids[] = {
    7U, 8U, 10U, 14U, 21U, 22U, 23U,
#if GIMBAL_CAN_READ_BAUD
    35U,
#endif
};

/* 保存并恢复原中断屏蔽状态；FreeRTOS 临界区无法屏蔽优先级 0 的 CAN。 */
static uint32_t lock_interrupts(void)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    __DMB();
    return saved;
}

static void unlock_interrupts(uint32_t saved)
{
    __DMB();
    __set_PRIMASK(saved);
}

static int parameter_index(uint8_t rid)
{
    uint32_t i;
    for (i = 0; i < sizeof(parameter_rids); ++i)
        if (parameter_rids[i] == rid) return (int)i;
    return -1;
}

static uint32_t read_u32(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8)
         | ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
}

/* 按单精度位模式排除负数、零、无穷及非数，不依赖数学库。 */
static uint8_t positive_finite(uint32_t raw)
{
    return ((raw & 0x80000000UL) == 0U &&
            (raw & 0x7FFFFFFFUL) != 0U &&
            (raw & 0x7F800000UL) != 0x7F800000UL) ? 1U : 0U;
}

void Gimbal_CanReceive(const CAN_Message_t *msg)
{
#if GIMBAL_CONTROL_ENABLE
    uint32_t now, raw;
    int index;
    float value;
    uint8_t bit;
    volatile Gimbal_CanRx_t *rx = &g_gimbal_can.rx;
    if (msg == NULL || msg->is_extended != 0U || msg->is_remote != 0U ||
        msg->dlc != 8U || msg->id > 0x7FFU) return;
    now = HAL_GetTick();
    if (!pending.active || (uint32_t)(now - pending.tick) >= GIMBAL_CAN_RESPONSE_TIMEOUT_MS)
        return;
    if (!pending.feedback)
    {
        /* 高字节不能掩码后再匹配：完整 body CANID、命令及 RID 必须相符。 */
        if (msg->data[0] != (uint8_t)GIMBAL_CAN_ID ||
            msg->data[1] != (uint8_t)(GIMBAL_CAN_ID >> 8) ||
            msg->data[2] != pending.expectedcmd || msg->data[3] != pending.rid) return;
        if (pending.motion_reg)
        {
            volatile Gimbal_MotionRegReply_t *reply = &g_gimbal_motion_regreply;
            if (!rx->master_known || rx->mst_id != 0U || msg->id != 0U ||
                reply->request == pending.number) return;
            if (pending.expectedcmd == 0x55U)
            {
                if (pending.rid == 0x0AU)
                {
                    if (read_u32(&msg->data[4]) != 2U) return;
                }
                else if (pending.rid == 0x09U)
                {
                    if (read_u32(&msg->data[4]) != GIMBAL_COMMAND_TIMEOUT_COUNTS) return;
                }
                else return;
            }
            else if (pending.expectedcmd != 0x33U ||
                (pending.rid != 0x50U && pending.rid != 0x1FU && pending.rid != 0x0AU && pending.rid != 0x09U)) return;
            ++reply->sequence;
            __DMB();
            reply->raw = read_u32(&msg->data[4]);
            reply->tick = now;
            reply->command = pending.expectedcmd;
            reply->rid = pending.rid;
            reply->request = pending.number;
            __DMB();
            ++reply->sequence;
            return;
        }
        index = parameter_index(msg->data[3]);
        if (index < 0 || rx->parameter_request == pending.number) return;
        raw = read_u32(&msg->data[4]);
        if (!rx->master_known)
        {
            /* 初始只读 RID7，body、MST 读取内容及帧头三者交叉确认。 */
            if (pending.rid != 7U || raw > 0x7FFU || msg->id != raw) return;
        }
        else if (msg->id != rx->mst_id || (pending.rid == 7U && raw != msg->id)) return;
        if (pending.rid == 8U && raw != GIMBAL_CAN_ID) return;
        ++rx->sequence;
        __DMB();
        switch (pending.rid)
        {
            case 7U: rx->mst_id = raw; rx->master_known = 1U; break;
            case 8U: rx->esc_id = raw; break;
            case 10U: rx->mode = raw; break;
            case 14U: rx->software_version = raw; break;
            case 35U: rx->baud_code = raw; break;
            default:
                memcpy(&value, &raw, sizeof(value));
                bit = (uint8_t)(1U << (pending.rid - 21U));
                if (positive_finite(raw)) rx->range_mask |= bit;
                else rx->range_mask &= (uint8_t)~bit;
                if (pending.rid == 21U) rx->pmax = value;
                if (pending.rid == 22U) rx->vmax = value;
                if (pending.rid == 23U) rx->tmax = value;
                break;
        }
        rx->parameter_mask |= (uint8_t)(1U << index);
        rx->last_rid = pending.rid;
        rx->last_parameter_tick = now;
        rx->last_rx_tick = now;
        rx->parameter_request = pending.number;
        ++rx->parameter_count;
    }
    else
    {
        if (!rx->master_known || msg->id != rx->mst_id ||
            (msg->data[0] & 0x0FU) != GIMBAL_CAN_ID ||
            rx->feedback_request == pending.number) return;
        /* 反馈没有命令字节，位置数据恰好为0x33也是合法值，不能据此丢帧。
         * 按当前串行反馈请求、Master ID及电机ID匹配；协议不含反馈事务号。 */
        ++rx->sequence;
        __DMB();
        rx->status = msg->data[0] >> 4;
        rx->position_raw = ((uint16_t)msg->data[1] << 8) | msg->data[2];
        rx->velocity_raw = ((uint16_t)msg->data[3] << 4) | (msg->data[4] >> 4);
        rx->torque_raw = ((uint16_t)(msg->data[4] & 0x0FU) << 8) | msg->data[5];
        rx->mos_temperature = msg->data[6];
        rx->rotor_temperature = msg->data[7];
        rx->last_feedback_tick = now;
        rx->last_rx_tick = now;
        rx->feedback_request = pending.number;
        ++rx->feedback_count;
    }
    __DMB();
    ++rx->sequence;
#else
    (void)msg;
#endif
}

static void send_request(uint8_t feedback, uint8_t rid)
{
    uint8_t data[4];
    uint32_t saved;
    HAL_StatusTypeDef result;
    volatile Gimbal_CanTaskState_t *state = &g_gimbal_can.task;
    data[0] = (uint8_t)GIMBAL_CAN_ID;
    data[1] = (uint8_t)((GIMBAL_CAN_ID >> 8) & 7U);
    data[2] = feedback ? 0xCCU : 0x33U;
    data[3] = feedback ? 0U : rid;
    saved = lock_interrupts();
    ++pending.number;
    if (pending.number == 0U) ++pending.number;
    pending.feedback = feedback;
    pending.rid = rid;
    pending.expectedcmd = 0x33U;
    pending.motion_reg = 0U;
    pending.tick = HAL_GetTick();
    pending.active = 1U;
    state->pending_rid = feedback ? GIMBAL_CAN_NO_RID : rid;
    state->feedback_pending = feedback;
    if (feedback) state->pending_feedback_tick = pending.tick;
    else state->pending_parameter_tick = pending.tick;
    unlock_interrupts(saved);
    ++state->tx_attempt;
    state->last_tx_tick = pending.tick;
    /* 只在任务中发送；关中断区间和接收回调绝不等待发送。 */
    result = CAN_Driver_SendStandardData(0x7FFU, data, 4U, 10U);
    state->last_hal_status = (uint32_t)result;
    state->last_can_error = HAL_CAN_GetError(&hcan1);
    state->last_can_esr = hcan1.Instance->ESR;
    if (result == HAL_OK) ++state->tx_success;
    else
    {
        ++state->tx_failure;
        saved = lock_interrupts();
        pending.active = 0U;
        state->pending_rid = GIMBAL_CAN_NO_RID;
        state->feedback_pending = 0U;
        unlock_interrupts(saved);
    }
}

#include "gimbal_motion.inc"
#include "gimbal_zero_calibration.inc"

void Gimbal_ControlTask(void *argument)
{
    TickType_t wake = xTaskGetTickCount();
    Gimbal_CanRx_t rx;
    uint32_t now, saved, last_query = HAL_GetTick() - GIMBAL_CAN_QUERY_SLOT_MS;
    uint8_t parameter_next = 0U, feedback_next = 0U;
    volatile Gimbal_CanTaskState_t *state = &g_gimbal_can.task;
    (void)argument;
    state->pending_rid = GIMBAL_CAN_NO_RID;
    for (;;)
    {
#if GIMBAL_CONTROL_ENABLE
#if GIMBAL_WAIT_ARM_HOME_ENABLE
        /* 升降、伸缩回零阶段由Arm独占主动CAN请求。
         * 先确认两轴真实回零成功，再开始云台的10秒通信等待计时。
         * 前两轴失败则锁定云台待机，不继续旋转。
         */
        if (Arm_GetHomeStatus() != ARM_HOME_DONE)
        {
            if (Arm_GetHomeStatus() == ARM_HOME_FAILED)
            {
                g_gimbal_home.phase = 3U;
                g_gimbal_home.error = GIMBAL_MOTION_CONFIG;
            }
            vTaskDelayUntil(&wake, pdMS_TO_TICKS(20U));
            continue;
        }
#endif
        /* 快照与超时结算一起用 PRIMASK 保护，避免 CAN 到帧与超时的竞态。
         * 接收字段始终只由 ISR 写；任务判断只使用这份一致快照。 */
        saved = lock_interrupts();
        now = HAL_GetTick();
        rx = g_gimbal_can.rx;
        if (pending.active)
        {
            uint32_t received;
            if (pending.feedback) received = rx.feedback_request;
            else if (pending.motion_reg) received = g_gimbal_motion_regreply.request;
            else received = rx.parameter_request;
            if (received == pending.number) pending.active = 0U;
            else if ((uint32_t)(now - pending.tick) >= GIMBAL_CAN_RESPONSE_TIMEOUT_MS)
            {
                ++state->timeout_count;
                if (pending.feedback) ++state->feedback_timeout_count;
                else ++state->parameter_timeout_count;
                pending.active = 0U;
            }
            if (!pending.active)
            {
                state->pending_rid = GIMBAL_CAN_NO_RID;
                state->feedback_pending = 0U;
            }
        }
        unlock_interrupts(saved);
        state->has_response = (rx.parameter_count != 0U || rx.feedback_count != 0U);
        state->has_feedback = (rx.feedback_count != 0U);
        state->response_stale = state->has_response &&
            (uint32_t)(now - rx.last_rx_tick) >= GIMBAL_CAN_STALE_MS;
        state->feedback_stale = state->has_feedback &&
            (uint32_t)(now - rx.last_feedback_tick) >= GIMBAL_CAN_STALE_MS;
        state->link_state = !state->has_response ? GIMBAL_CAN_NO_RESPONSE :
            (state->response_stale ? GIMBAL_CAN_EXPIRED : GIMBAL_CAN_RESPONDING);
        state->physical_valid = state->has_feedback && !state->feedback_stale && rx.range_mask == 7U;
        if (state->physical_valid)
        {
            /* 先归一化到 [-1,1]，避免有限的大范围先乘二溢出。 */
            state->position = ((float)rx.position_raw / 65535.0f * 2.0f - 1.0f) * rx.pmax;
            state->velocity = ((float)rx.velocity_raw / 4095.0f * 2.0f - 1.0f) * rx.vmax;
            state->torque = ((float)rx.torque_raw / 4095.0f * 2.0f - 1.0f) * rx.tmax;
        }
        /* 只记录错误，不改变 AutoBusOff，不重启 CAN，不发恢复或配置指令。 */
        state->last_can_error = HAL_CAN_GetError(&hcan1);
        state->last_can_esr = hcan1.Instance->ESR;
        /* 每 100ms 一个时隙，参数和反馈交替，各约 200ms；只允许一个待应答。
         * 初始只重试 MST；成功读回后才查询其余参数和反馈。
         * 协议无事务号，同 RID 的极晚回复无法与新回复在总线上区分。 */
        home_startup(&rx, now);
        if (!zero_task(&rx, now) && !motion_task(&rx, now) && !pending.active &&
            (uint32_t)(now - last_query) >= GIMBAL_CAN_QUERY_SLOT_MS)
        {
            last_query = now;
            if (!rx.master_known) send_request(0U, 7U);
            else if (feedback_next)
            {
                send_request(1U, GIMBAL_CAN_NO_RID);
                feedback_next = 0U;
            }
            else
            {
                send_request(0U, parameter_rids[parameter_next]);
                parameter_next = (uint8_t)((parameter_next + 1U) % sizeof(parameter_rids));
                feedback_next = 1U;
            }
        }
#endif
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(20U));
    }
}
