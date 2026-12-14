/* Includes ------------------------------------------------------------------*/

#include "drv_can.h"

/* Private macros ------------------------------------------------------------*/

// 滤波器编号
#define CAN_FILTER(x) ((x) << 3)

// 接收队列
#define CAN_FIFO_0 (0 << 2)
#define CAN_FIFO_1 (1 << 2)

// 标准帧或扩展帧
#define CAN_STDID (0 << 1)
#define CAN_EXTID (1 << 1)

// 数据帧或遥控帧
#define CAN_DATA_TYPE (0 << 0)
#define CAN_REMOTE_TYPE (1 << 0)

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

Struct_CAN_Manage_Object CAN1_Manage_Object = {0};
Struct_CAN_Manage_Object CAN2_Manage_Object = {0};

// CAN通信发送缓冲区

// 电机共享区
uint8_t CAN1_0x1fe_Tx_Data[8];
uint8_t CAN1_0x1ff_Tx_Data[8];
uint8_t CAN1_0x200_Tx_Data[8];
uint8_t CAN1_0x2fe_Tx_Data[8];
uint8_t CAN1_0x2ff_Tx_Data[8];
uint8_t CAN1_0x3fe_Tx_Data[8];
uint8_t CAN1_0x4fe_Tx_Data[8];

// 电机共享区
uint8_t CAN2_0x1fe_Tx_Data[8];
uint8_t CAN2_0x1ff_Tx_Data[8];
uint8_t CAN2_0x200_Tx_Data[8];
uint8_t CAN2_0x2fe_Tx_Data[8];
uint8_t CAN2_0x2ff_Tx_Data[8];
uint8_t CAN2_0x3fe_Tx_Data[8];
uint8_t CAN2_0x4fe_Tx_Data[8];

// 超级电容专属
uint8_t CAN_Supercap_Tx_Data[8];

/* Private function declarations ---------------------------------------------*/

/* function prototypes -------------------------------------------------------*/

/**
 * @brief 配置CAN的滤波器
 *
 * @param hcan CAN编号
 * @param Object_Para 编号[3:] | FIFOx[2:2] | ID类型[1:1] | 帧类型[0:0]
 * @param ID ID
 * @param Mask_ID 屏蔽位(0x7ff, 0x1fffffff)
 */
void can_filter_mask_config(CAN_HandleTypeDef *hcan, uint8_t Object_Para, uint32_t ID, uint32_t Mask_ID)
{
    CAN_FilterTypeDef can_filter_init_structure;

    // 看第0位ID, 判断是数据帧还是遥控帧
    // 遥控帧暂不处理
    if (Object_Para & 0x01)
    {
        return;
    }

    // 看第1位ID, 判断是标准帧还是扩展帧
    if ((Object_Para & 0x02) >> 1)
    {
        /* ===================== 【AI修改】开始 ===================== */
        // 扩展帧: 29bit ID 需要拆成 高16位(FilterIdHigh) + 低13位(FilterIdLow) 两部分配置
        // 扩展帧ID的高16bit: ID[28:13]
        can_filter_init_structure.FilterIdHigh = (ID >> 13) & 0xFFFF;
        // 扩展帧ID的低13bit: ID[12:0] 左移3位放到[15:3], 同时置 IDE=扩展帧(CAN_ID_EXT)
        can_filter_init_structure.FilterIdLow = ((ID & 0x1FFF) << 3) | CAN_ID_EXT;
        // 扩展帧屏蔽位的高16bit
        can_filter_init_structure.FilterMaskIdHigh = (Mask_ID >> 13) & 0xFFFF;
        // 扩展帧屏蔽位的低13bit: IDE/RTR位保持0, 表示必须匹配"扩展帧+数据帧"
        can_filter_init_structure.FilterMaskIdLow = ((Mask_ID & 0x1FFF) << 3);
        /* ===================== 【AI修改】结束 ===================== */
    }
    else
    {
        // 标准帧

        // ID配置, 标准帧的ID是11bit, 按规定放在高16bit中的[15:5]位
        // 掩码后ID的高16bit
        can_filter_init_structure.FilterIdHigh = (ID & 0x7FF) << 5;
        // 掩码后ID的低16bit
        can_filter_init_structure.FilterIdLow = 0x0000;
        // 掩码后屏蔽位的高16bit
        can_filter_init_structure.FilterMaskIdHigh = (Mask_ID & 0x7FF) << 5;
        // 掩码后屏蔽位的低16bit
        can_filter_init_structure.FilterMaskIdLow = 0x0000;
    }

    // 滤波器配置
    // 滤波器序号, 0-27, 共28个滤波器, can1是0~13, can2是14~27
    can_filter_init_structure.FilterBank = (Object_Para >> 3) & 0x1F;
    // 滤波器模式, 设置ID掩码模式
    can_filter_init_structure.FilterMode = CAN_FILTERMODE_IDMASK;
    // 32位滤波
    can_filter_init_structure.FilterScale = CAN_FILTERSCALE_32BIT;
    // 使能滤波器
    can_filter_init_structure.FilterActivation = ENABLE;

    // 从机模式配置
    // 从机模式选择开始单元, 一般均分14个单元给CAN1和CAN2
    can_filter_init_structure.SlaveStartFilterBank = 14;

    // 滤波器绑定FIFOx, 只能绑定一个
    can_filter_init_structure.FilterFIFOAssignment = (Object_Para >> 2) & 0x01;

    HAL_CAN_ConfigFilter(hcan, &can_filter_init_structure);
}

/**
 * @brief 初始化CAN总线
 *
 * @param hcan CAN编号
 * @param Callback_Function 处理回调函数
 */
void CAN_Init(CAN_HandleTypeDef *hcan, CAN_Call_Back Callback_Function)
{
    /* 先准备回调和过滤器，再启动接收通知，避免中断抢在对象初始化之前进入。 */
    __HAL_CAN_DISABLE_IT(hcan, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO1_MSG_PENDING);

    if (hcan->Instance == CAN1)
    {
        CAN1_Manage_Object.CAN_Handler = hcan;
        CAN1_Manage_Object.Callback_Function = Callback_Function;

        can_filter_mask_config(hcan, CAN_FILTER(0) | CAN_FIFO_0 | CAN_STDID | CAN_DATA_TYPE, 0, 0);
        can_filter_mask_config(hcan, CAN_FILTER(1) | CAN_FIFO_1 | CAN_STDID | CAN_DATA_TYPE, 0, 0);
        /* ===================== 【AI修改】开始 ===================== */
        // 增加扩展帧接收滤波器: ID=0, 掩码=0x1FFFFFFF 表示"接收全部扩展帧"
        can_filter_mask_config(hcan, CAN_FILTER(2) | CAN_FIFO_0 | CAN_EXTID | CAN_DATA_TYPE, 0, 0x1FFFFFFF);
        /* ===================== 【AI修改】结束 ===================== */
    }
    else if (hcan->Instance == CAN2)
    {
        CAN2_Manage_Object.CAN_Handler = hcan;
        CAN2_Manage_Object.Callback_Function = Callback_Function;

        can_filter_mask_config(hcan, CAN_FILTER(14) | CAN_FIFO_0 | CAN_STDID | CAN_DATA_TYPE, 0, 0);
        can_filter_mask_config(hcan, CAN_FILTER(15) | CAN_FIFO_1 | CAN_STDID | CAN_DATA_TYPE, 0, 0);
        /* ===================== 【AI修改】开始 ===================== */
        // 增加扩展帧接收滤波器: ID=0, 掩码=0x1FFFFFFF 表示"接收全部扩展帧"
        can_filter_mask_config(hcan, CAN_FILTER(16) | CAN_FIFO_0 | CAN_EXTID | CAN_DATA_TYPE, 0, 0x1FFFFFFF);
        /* ===================== 【AI修改】结束 ===================== */
    }
    if (HAL_CAN_Start(hcan) != HAL_OK) return;
    __HAL_CAN_ENABLE_IT(hcan, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO1_MSG_PENDING);
}

/**
 * @brief 发送数据帧
 *
 * @param hcan CAN编号
 * @param ID ID
 * @param Data 被发送的数据指针
 * @param Length 长度
 * @return uint8_t 执行状态
 */
uint8_t CAN_Send_Data(CAN_HandleTypeDef *hcan, uint16_t ID, uint8_t *Data, uint16_t Length)
{
    CAN_TxHeaderTypeDef tx_header;
    uint32_t used_mailbox;

    //检测传参是否正确
    assert_param(hcan != NULL);

    tx_header.StdId = ID;
    tx_header.ExtId = 0;
    tx_header.IDE = 0;
    tx_header.RTR = 0;
    tx_header.DLC = Length;

    return (HAL_CAN_AddTxMessage(hcan, &tx_header, Data, &used_mailbox));
}

/**
 * @brief CAN的TIM定时器中断发送回调函数
 *
 */
void TIM_1ms_CAN_PeriodElapsedCallback(void)
{
	
    // 云台电机
    CAN_Send_Data(&hcan1, 0x1ff, CAN1_0x1ff_Tx_Data, 8);
}

/**
 * @brief HAL库CAN接收FIFO0中断
 *
 * @param hcan CAN编号
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    /* 初始化期间也必须取走消息，否则FIFO一直非空会反复进入中断。
     * 只在初始化完成后分派业务；不在此处调用RTOS或做运动控制。
     */
    if (hcan->Instance == CAN1)
    {
        if (HAL_CAN_GetRxMessage(hcan, CAN_FILTER_FIFO0, &CAN1_Manage_Object.Rx_Buffer.Header,
                                CAN1_Manage_Object.Rx_Buffer.Data) != HAL_OK) return;
        if(init_finished && CAN1_Manage_Object.Callback_Function != NULL)
        {
            CAN1_Manage_Object.Callback_Function(&CAN1_Manage_Object.Rx_Buffer);
        }
    }
    else if (hcan->Instance == CAN2)
    {
        if (HAL_CAN_GetRxMessage(hcan, CAN_FILTER_FIFO0, &CAN2_Manage_Object.Rx_Buffer.Header,
                                CAN2_Manage_Object.Rx_Buffer.Data) != HAL_OK) return;
        if(init_finished && CAN2_Manage_Object.Callback_Function != NULL)
        {
            CAN2_Manage_Object.Callback_Function(&CAN2_Manage_Object.Rx_Buffer);
        }
    }
}

/**
 * @brief HAL库CAN接收FIFO1中断
 *
 * @param hcan CAN编号
 */
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    /* 同FIFO0：先清除接收挂起条件，再根据初始化状态决定是否分派。 */
    if (hcan->Instance == CAN1)
    {
        if (HAL_CAN_GetRxMessage(hcan, CAN_FILTER_FIFO1, &CAN1_Manage_Object.Rx_Buffer.Header,
                                CAN1_Manage_Object.Rx_Buffer.Data) != HAL_OK) return;
        if(init_finished && CAN1_Manage_Object.Callback_Function != NULL)
        {
            CAN1_Manage_Object.Callback_Function(&CAN1_Manage_Object.Rx_Buffer);
        }
    }
    else if (hcan->Instance == CAN2)
    {
        if (HAL_CAN_GetRxMessage(hcan, CAN_FILTER_FIFO1, &CAN2_Manage_Object.Rx_Buffer.Header,
                                CAN2_Manage_Object.Rx_Buffer.Data) != HAL_OK) return;
        if(init_finished && CAN2_Manage_Object.Callback_Function != NULL)
        {
            CAN2_Manage_Object.Callback_Function(&CAN2_Manage_Object.Rx_Buffer);
        }
    }
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
