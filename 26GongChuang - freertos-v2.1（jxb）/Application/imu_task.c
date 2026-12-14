#include "imu_task.h"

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
{	Xreadangle.Pitch=((short)(RCRSerial_RxPacket[1]<<8)|RCRSerial_RxPacket[0])/32768.0*180;
	Xreadangle.Pitch_2=((RCRSerial_RxPacket[1]<<8)|RCRSerial_RxPacket[0])/32768.0*180;
	Xreadangle.Roll=((short)(RCRSerial_RxPacket[3]<<8)|RCRSerial_RxPacket[2])/32768.0*180;
	Xreadangle.Roll_2=((RCRSerial_RxPacket[3]<<8)|RCRSerial_RxPacket[2])/32768.0*180;
	Xreadangle.Yaw=((short)(RCRSerial_RxPacket[5]<<8)|RCRSerial_RxPacket[4])/32768.0*180;
	Xreadangle.Yaw_2=((RCRSerial_RxPacket[5]<<8)|RCRSerial_RxPacket[4])/32768.0*180;
}

/**
  * @brief  解析 JY62 角速度数据 (0x52 数据包)
  * @param  无
  * @retval 无
  */
void JY62_Get_Angacc(void)
{	Xreadangacc.Wx=((short)(RCRSerial_RxPacket2[1]<<8)|RCRSerial_RxPacket2[0])/32768.0*2000;
	Xreadangacc.Wx_2=((RCRSerial_RxPacket2[1]<<8)|RCRSerial_RxPacket2[0])/32768.0*2000;
	Xreadangacc.Wy=((short)(RCRSerial_RxPacket2[3]<<8)|RCRSerial_RxPacket2[2])/32768.0*2000;
	Xreadangacc.Wy_2=((RCRSerial_RxPacket2[3]<<8)|RCRSerial_RxPacket2[2])/32768.0*2000;
	Xreadangacc.Wz=((short)(RCRSerial_RxPacket2[5]<<8)|RCRSerial_RxPacket2[4])/32768.0*2000;
	Xreadangacc.Wz_2=((RCRSerial_RxPacket2[5]<<8)|RCRSerial_RxPacket2[4])/32768.0*2000;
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
  * @brief  JY62 读取任务: 收到数据包后解算并在 OLED 显示角度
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
        /* 本测试工程由反馈任务统一显示 OLED，避免角度覆盖行程测试状态。 */

		vTaskDelayUntil(&xLastWakeTime, JY62_TASK_PERIOD);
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
