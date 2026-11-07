#include "IMU_task.h"

#define JY62_TASK_PERIOD 5	// 5ms

uint8_t Serial_RxPacket[9];
uint8_t Serial_RxPacket2[9];
uint8_t Serial_RxPacket3[9];//数据包
uint8_t Serial_RxFlag;

uint8_t RCRSerial_RxPacket[9];
uint8_t RCRSerial_RxPacket2[9];
uint8_t RCRSerial_RxPacket3[9];//数据包

uint8_t RxData;

angle Xreadangle;
angacc Xreadangacc;
lineacc	Xreadlineacc;
volatile uint8_t JY62_AngleValid = 0U;
volatile uint32_t JY62_LastAngleTick = 0U;
volatile uint32_t jy62_overrun_count = 0U;
static volatile uint32_t angle_rx_sequence, rate_rx_sequence, rate_rx_tick;
static JY62Feedback motion_feedback;

/* 只提供已解码的新帧快照，避免同一旧角度反复参与“连续停稳”判定。 */
void JY62_GetFeedback(JY62Feedback *feedback)
{
    if (feedback == NULL) return;
    taskENTER_CRITICAL();
    *feedback = motion_feedback;
    taskEXIT_CRITICAL();
}

uint8_t data1[6];  //数据包
extern float xf,xf_2; //数据包的角度

/**
  * @brief  判断数据帧头尾校验
  * @param  data 要校验的数据数组
  * @retval 1: 帧头帧尾正确, 0: 错误
  */
int data_test(uint8_t data[])
{
	if(data[0]!='@')return 0;	//帧头1
	if(data[1]!='$')return 0;	//帧头2
	if(data[4]!='#')return 0;	//帧尾1
	if(data[5]!='&')return 0;	//帧尾2

	return 1;
}

/**
  * @brief  解析 JY62 角度数据 (0x53 数据包)
  * @param  无
  * @retval 无
  */
void JY62_Get_Angle(void)
{
    uint8_t data[9];
    uint32_t irq, sequence, tick;
    /* 极短关中断仅复制帧与元数据；浮点解码不放在中断中。 */
    irq=__get_PRIMASK(); __disable_irq();
    sequence=angle_rx_sequence; tick=JY62_LastAngleTick;
    memcpy(data,RCRSerial_RxPacket,sizeof(data));
    __set_PRIMASK(irq);
    if (!sequence || sequence==motion_feedback.angle_sequence) return;
    Xreadangle.Pitch=(int16_t)((uint16_t)data[1]<<8|data[0])/32768.0f*180.0f;
    Xreadangle.Pitch_2=((uint16_t)data[1]<<8|data[0])/32768.0f*180.0f;
    Xreadangle.Roll=(int16_t)((uint16_t)data[3]<<8|data[2])/32768.0f*180.0f;
    Xreadangle.Roll_2=((uint16_t)data[3]<<8|data[2])/32768.0f*180.0f;
    Xreadangle.Yaw=(int16_t)((uint16_t)data[5]<<8|data[4])/32768.0f*180.0f;
    Xreadangle.Yaw_2=((uint16_t)data[5]<<8|data[4])/32768.0f*180.0f;
    taskENTER_CRITICAL();
    motion_feedback.yaw_deg=Xreadangle.Yaw;
    motion_feedback.angle_tick_ms=tick;
    motion_feedback.angle_sequence=sequence;
    taskEXIT_CRITICAL();
}

/**
  * @brief  解析 JY62 角速度数据 (0x52 数据包)
  * @param  无
  * @retval 无
  */
void JY62_Get_Angacc(void)
{
    uint8_t data[9];
    uint32_t irq, sequence, tick;
    irq=__get_PRIMASK(); __disable_irq();
    sequence=rate_rx_sequence; tick=rate_rx_tick;
    memcpy(data,RCRSerial_RxPacket2,sizeof(data));
    __set_PRIMASK(irq);
    if (!sequence || sequence==motion_feedback.rate_sequence) return;
    Xreadangacc.Wx=(int16_t)((uint16_t)data[1]<<8|data[0])/32768.0f*2000.0f;
    Xreadangacc.Wx_2=((uint16_t)data[1]<<8|data[0])/32768.0f*2000.0f;
    Xreadangacc.Wy=(int16_t)((uint16_t)data[3]<<8|data[2])/32768.0f*2000.0f;
    Xreadangacc.Wy_2=((uint16_t)data[3]<<8|data[2])/32768.0f*2000.0f;
    Xreadangacc.Wz=(int16_t)((uint16_t)data[5]<<8|data[4])/32768.0f*2000.0f;
    Xreadangacc.Wz_2=((uint16_t)data[5]<<8|data[4])/32768.0f*2000.0f;
    taskENTER_CRITICAL();
    motion_feedback.rate_deg_s=Xreadangacc.Wz;
    motion_feedback.rate_tick_ms=tick;
    motion_feedback.rate_sequence=sequence;
    taskEXIT_CRITICAL();
}

/**
  * @brief  解析 JY62 线加速度数据 (0x51 数据包)
  * @param  无
  * @retval 无
  */
void JY62_Get_Lineacc(void)
{	Xreadlineacc.Ax=((short)(RCRSerial_RxPacket3[1]<<8)|RCRSerial_RxPacket3[0])/32768.0*160;
	Xreadlineacc.Ax_2=((RCRSerial_RxPacket3[1]<<8)|RCRSerial_RxPacket3[0])/32768.0*16;
	Xreadlineacc.Ay=((short)(RCRSerial_RxPacket3[3]<<8)|RCRSerial_RxPacket3[2])/32768.0*160;
	Xreadlineacc.Ay_2=((RCRSerial_RxPacket3[3]<<8)|RCRSerial_RxPacket3[2])/32768.0*16;
	Xreadlineacc.Az=((short)(RCRSerial_RxPacket3[5]<<8)|RCRSerial_RxPacket3[4])/32768.0*160;
	Xreadlineacc.Az_2=((RCRSerial_RxPacket3[5]<<8)|RCRSerial_RxPacket3[4])/32768.0*16;
}

/**
  * @brief  一次性解析 JY62 全部数据
  * @param  无
  * @retval 无
  */
void JY62_Get_All(void)
{
    JY62_Get_Angle();
    JY62_Get_Angacc();
    JY62_Get_Lineacc();
}

/**
 * @brief  JY62 读取任务: 每5ms处理数据包；OLED由显示任务统一读取角度
  * @param  pvParameters 任务参数
  * @retval 无
  */
void JY62_Read_Task(void *pvParameters)
{
	TickType_t xLastWakeTime = xTaskGetTickCount();
	for (;;)
    {
		taskENTER_CRITICAL();
		
		if (Serial_RxFlag)
		{
			Serial_RxFlag = 0;
			JY62_Get_All();
		}
		
		taskEXIT_CRITICAL();
		/* 这里不写OLED GRAM，避免与显示任务并发修改同一帧。 */

		if ((xTaskGetTickCount() - xLastWakeTime) >= pdMS_TO_TICKS(JY62_TASK_PERIOD))
		{
			/* 高优先级CAN任务占时过长时跳过旧节拍，只处理最新IMU帧。 */
			jy62_overrun_count++;
			xLastWakeTime = xTaskGetTickCount();
		}
		vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(JY62_TASK_PERIOD));
	}
}

/**
  * @brief  JY62 串口接收解析 (UART6 回调): 解析 0x53/0x52/0x51 三种数据包
  * @param  Buffer 接收数据缓冲区
  * @param  Length 接收数据长度
  * @retval 无
  */
void JY62_Callback(uint8_t *Buffer, uint16_t Length)
{
	if (Length == 0) return;

        static uint8_t RxState = 0;
        static uint8_t pRxPacket = 0;
        static uint8_t pRxPacket2 = 0;
        static uint8_t pRxPacket3 = 0;
        static uint16_t RCR53 = 0;
        static uint16_t RCR52 = 0;
        static uint16_t RCR51 = 0;


        for (uint16_t i = 0; i < Length; i++)
        {
            RxData = Buffer[i];

        if (RxState == 0)
        {
            switch (RxData)
            {
                case 0x53:
                    RxState = 1;
                    pRxPacket = 0;
                    RCR53 = 0x53 + 0x55;
                    break;

                case 0x52:
                    RxState = 3;
                    pRxPacket2 = 0;
                    RCR52 = 0x52 + 0x55;
                    break;

                case 0x51:
                    RxState = 5;
                    pRxPacket3 = 0;
                    RCR51 = 0x51 + 0x55;
                    break;

                default:
                    break;
            }
        }
        else
        {
            switch (RxState)
            {
                case 1:
                    Serial_RxPacket[pRxPacket++] = RxData;
                    if (pRxPacket < 9)
                        RCR53 += RxData;

                    if (pRxPacket >= 9)
                    {
                        RxState = 0;
                        if ((RCR53 & 0xFF) == RxData)
                        {
                            memcpy(RCRSerial_RxPacket,
                                   Serial_RxPacket, 9);
                            /* 仅校验通过的角度帧更新有效时刻，防止断线后沿用旧航向。 */
                            JY62_LastAngleTick = HAL_GetTick();
                            JY62_AngleValid = 1U;
                            if (++angle_rx_sequence==0U) angle_rx_sequence=1U;
                        }
                        Serial_RxFlag = 1;
                        RCR53 = 0x53 + 0x55;
                    }
                    break;

                case 3:
                    Serial_RxPacket2[pRxPacket2++] = RxData;
                    if (pRxPacket2 < 9)
                        RCR52 += RxData;

                    if (pRxPacket2 >= 9)
                    {
                        RxState = 0;
                        if ((RCR52 & 0xFF) == RxData)
                        {
                            memcpy(RCRSerial_RxPacket2,
                                   Serial_RxPacket2, 9);
                            rate_rx_tick=HAL_GetTick();
                            if (++rate_rx_sequence==0U) rate_rx_sequence=1U;
                        }
                        Serial_RxFlag = 1;
                        RCR52 = 0x52 + 0x55;
                    }
                    break;

                case 5:
                    Serial_RxPacket3[pRxPacket3++] = RxData;
                    if (pRxPacket3 < 9)
                        RCR51 += RxData;

                    if (pRxPacket3 >= 9)
                    {
                        RxState = 0;
                        if ((RCR51 & 0xFF) == RxData)
                        {
                            memcpy(RCRSerial_RxPacket3,
                                   Serial_RxPacket3, 9);
                        }
                        Serial_RxFlag = 1;
                        RCR51 = 0x51 + 0x55;
                    }
                    break;

                default:
                    break;
            }
        }

        }
}
