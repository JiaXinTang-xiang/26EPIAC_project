/* CAN1 发送封装：长指令逐包等待发送完成，不把入队成功当作发送完成。 */

#include "can_driver.h"
#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "semphr.h"

static SemaphoreHandle_t can_tx_mutex;

HAL_StatusTypeDef CAN_Driver_InitTxMutex(void)
{
    if (can_tx_mutex == NULL) can_tx_mutex = xSemaphoreCreateMutex();
    if (can_tx_mutex == NULL) return HAL_ERROR;
    return HAL_OK;
}

// 使用外部定义的 CAN1 实例
extern CAN_HandleTypeDef hcan1;

/* 先等旧帧发完，再发送本包。当前任务中的限位、运动指令共用此入口。 */
static HAL_StatusTypeDef can_send_chunk(CAN_HandleTypeDef *hcan, CAN_TxHeaderTypeDef *hdr, const uint8_t *chunk, uint8_t chunk_len, uint32_t timeout_ms)
{
    uint32_t txMailbox = 0;
    uint32_t tickstart = HAL_GetTick();

    hdr->DLC = chunk_len;

    /* 多包指令不能同时占用不同邮箱，否则按邮箱优先级发送时可能改变分包顺序。 */
    while (HAL_CAN_GetTxMailboxesFreeLevel(hcan) != 3)
    {
        if ((HAL_GetTick() - tickstart) > timeout_ms)
            return HAL_TIMEOUT;
    }

    if (HAL_CAN_AddTxMessage(hcan, hdr, (uint8_t *)chunk, &txMailbox) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* 自动重发时，断线可能使邮箱一直挂起；超时只撤销本次发送，不发送后续分包。 */
    while (HAL_CAN_IsTxMessagePending(hcan, txMailbox))
    {
        if ((HAL_GetTick() - tickstart) > timeout_ms)
        {
            HAL_CAN_AbortTxRequest(hcan, txMailbox);
            return HAL_TIMEOUT;
        }
    }

    uint32_t success_flag = CAN_TSR_TXOK0;
    if (txMailbox == CAN_TX_MAILBOX1)
        success_flag = CAN_TSR_TXOK1;
    else if (txMailbox == CAN_TX_MAILBOX2)
        success_flag = CAN_TSR_TXOK2;

    /* 邮箱释放也可能是发送失败，必须核对本次邮箱的成功标志。 */
    if ((hcan->Instance->TSR & success_flag) == 0)
        return HAL_ERROR;

    return HAL_OK;
}

// 公共实现：分包发送
static HAL_StatusTypeDef can_send_unlocked(CAN_HandleTypeDef *hcan, uint32_t id, uint8_t is_ext, uint8_t is_remote, const uint8_t *data, uint32_t len, uint32_t timeout_ms)
{
    CAN_TxHeaderTypeDef txHeader = {0};
    uint8_t buf[8];

    if (is_ext)
    {
        txHeader.ExtId = id & 0x1FFFFFFFU;
        txHeader.IDE = CAN_ID_EXT;
    }
    else
    {
        txHeader.StdId = id & 0x7FFU;
        txHeader.IDE = CAN_ID_STD;
    }

    txHeader.RTR = is_remote ? CAN_RTR_REMOTE : CAN_RTR_DATA;
    txHeader.TransmitGlobalTime = DISABLE;

    if (is_remote)
    {
        uint32_t remaining = len;
        while (remaining > 0)
        {
            uint8_t this_dlc = (remaining > 8) ? 8 : (uint8_t)remaining;
            for (uint8_t i = 0; i < 8; ++i) buf[i] = 0;
            HAL_StatusTypeDef result = can_send_chunk(hcan, &txHeader, buf, this_dlc, timeout_ms);
            if (result != HAL_OK)
                return result;
            remaining -= this_dlc;
        }
        return HAL_OK;
    }

    uint32_t sent = 0;
    while (sent < len)
    {
        uint8_t this_len = (len - sent) > 8 ? 8 : (uint8_t)(len - sent);
        if (data != NULL)
        {
            for (uint8_t i = 0; i < this_len; ++i)
                buf[i] = data[sent + i];
            for (uint8_t i = this_len; i < 8; ++i)
                buf[i] = 0;
        }
        else
        {
            for (uint8_t i = 0; i < 8; ++i) buf[i] = 0;
        }

        HAL_StatusTypeDef result = can_send_chunk(hcan, &txHeader, buf, this_len, timeout_ms);
        if (result != HAL_OK)
            return result;

        sent += this_len;
    }

    return HAL_OK;
}

/* 互斥覆盖整条分包指令及其发送完成确认，中断接收仍可正常运行。
 * 不能只保护入队：另一任务复用邮箱会覆盖TXOK，也可能打断多包顺序。
 * 所有发送必须来自普通任务；本工程在创建任务前初始化互斥锁。
 */
static HAL_StatusTypeDef can_send_by_id(CAN_HandleTypeDef *hcan, uint32_t id,
    uint8_t is_ext, uint8_t is_remote, const uint8_t *data, uint32_t len, uint32_t timeout_ms)
{
    HAL_StatusTypeDef result;
    TickType_t wait_ticks = pdMS_TO_TICKS(timeout_ms);
    if (can_tx_mutex == NULL) return HAL_ERROR;
    if (wait_ticks == 0U) wait_ticks = 1U;
    if (xSemaphoreTake(can_tx_mutex, wait_ticks) != pdTRUE) return HAL_TIMEOUT;
    result = can_send_unlocked(hcan, id, is_ext, is_remote, data, len, timeout_ms);
    xSemaphoreGive(can_tx_mutex);
    return result;
}

HAL_StatusTypeDef CAN_Driver_SendStandardData(uint16_t stdId, const uint8_t *data, uint32_t len, uint32_t timeout_ms)
{
    return can_send_by_id(&hcan1, (uint32_t)stdId, 0, 0, data, len, timeout_ms);
}

HAL_StatusTypeDef CAN_Driver_SendExtendedData(uint32_t extId, const uint8_t *data, uint32_t len, uint32_t timeout_ms)
{
    return can_send_by_id(&hcan1, extId, 1, 0, data, len, timeout_ms);
}

HAL_StatusTypeDef CAN_Driver_SendStandardRemote(uint16_t stdId, uint32_t len, uint32_t timeout_ms)
{
    return can_send_by_id(&hcan1, (uint32_t)stdId, 0, 1, NULL, len, timeout_ms);
}

HAL_StatusTypeDef CAN_Driver_SendExtendedRemote(uint32_t extId, uint32_t len, uint32_t timeout_ms)
{
    return can_send_by_id(&hcan1, extId, 1, 1, NULL, len, timeout_ms);
}

// 高层接口实现

static CAN_RxCallback g_rx_callback = NULL;

HAL_StatusTypeDef CAN_Driver_Init(void)
{
    // 检查 CAN 是否已经在运行（MX_CAN1_Init 已启动）
    uint32_t msr = hcan1.Instance->MSR;
    uint32_t esr = hcan1.Instance->ESR;

    // 如果处于 Bus-Off 或 Init 模式，尝试重新启动
    if ((msr & CAN_MSR_INAK) || (esr & CAN_ESR_BOFF))
    {
        // 请求离开初始化模式
        hcan1.Instance->MCR &= ~CAN_MCR_INRQ;

        // 等待离开初始化模式（NORMAL 模式需要总线为隐性电平）
        uint32_t tickstart = HAL_GetTick();
        while (hcan1.Instance->MSR & CAN_MSR_INAK)
        {
            if ((HAL_GetTick() - tickstart) > 100)
            {
                // 超时：总线没有隐性电平，检查硬件连接
                return HAL_ERROR;
            }
        }
    }

    // 配置接收过滤器，接收所有 ID
    CAN_FilterTypeDef sFilterConfig;
    sFilterConfig.FilterBank = 0;
    sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
    sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
    sFilterConfig.FilterIdHigh = 0x0000;
    sFilterConfig.FilterIdLow = 0x0000;
    sFilterConfig.FilterMaskIdHigh = 0x0000;
    sFilterConfig.FilterMaskIdLow = 0x0000;
    sFilterConfig.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    sFilterConfig.FilterActivation = ENABLE;
    sFilterConfig.SlaveStartFilterBank = 14;
    if (HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig) != HAL_OK)
    {
        return HAL_ERROR;
    }

    // 使用中断接收：回调定义在 main.c
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

    return HAL_OK;
}

HAL_StatusTypeDef CAN_Driver_GetRxMessage(CAN_Message_t *pmsg)
{
    if (pmsg == NULL)
        return HAL_ERROR;

    if (HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) == 0)
    {
        return HAL_BUSY;
    }

    CAN_RxHeaderTypeDef rxHeader;
    uint8_t rxData[8];

    if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &rxHeader, rxData) != HAL_OK)
    {
        return HAL_ERROR;
    }

    pmsg->id = (rxHeader.IDE == CAN_ID_STD) ? rxHeader.StdId : rxHeader.ExtId;
    pmsg->is_extended = (rxHeader.IDE == CAN_ID_EXT) ? 1 : 0;
    pmsg->is_remote = (rxHeader.RTR == CAN_RTR_REMOTE) ? 1 : 0;
    pmsg->dlc = rxHeader.DLC;
    for (uint8_t i = 0; i < 8; ++i)
    {
        pmsg->data[i] = rxData[i];
    }

    return HAL_OK;
}

void CAN_Driver_Process(void)
{
    // 周期发送测试帧（每 100ms）
    static uint32_t last_send_tick = 0;
    if ((HAL_GetTick() - last_send_tick) >= 100)
    {
        last_send_tick = HAL_GetTick();
        if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0)
        {
            uint8_t test_pkt[8];
            for (uint8_t i = 0; i < sizeof(test_pkt); ++i)
            {
                test_pkt[i] = (uint8_t)(HAL_GetTick() & 0xFF);
            }
            CAN_Driver_SendStandardData(0x123, test_pkt, sizeof(test_pkt), 10);
        }
    }

    // 轮询接收，调用回调
    CAN_Message_t msg;
    while (CAN_Driver_GetRxMessage(&msg) == HAL_OK)
    {
        if (g_rx_callback != NULL)
        {
            g_rx_callback(&msg);
        }
    }
}

void CAN_Driver_SetRxCallback(CAN_RxCallback callback)
{
    g_rx_callback = callback;
}
