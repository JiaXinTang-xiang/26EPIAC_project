///*
// * JY62.c�����ÿ�����
// */


//#include "stm32f4xx_hal.h"              
//#include "JY62.h"
//#include <stdio.h>
//#include <stdarg.h>
//#include <OLED.h>
//#include <string.h>
//  	
//volatile uint8_t Serial_RxFlag;		// ===================== [AI Modified] 加 volatile, ISR 与任务共享 =====================���ܽǶ��õı�־λ
//uint8_t Serial_RxData;		//���崮�ڽ��յ����ݱ��� 



//void Serial62_Init(void)
//{
//	 HAL_UART_Receive_IT(&huart6, &Serial_RxData, 1);
//}
// 
///**
//  * ��    �������ڷ���һ���ֽ�
//  * ��    ����Byte Ҫ���͵�һ���ֽ�
//  * �� �� ֵ����
//  */
//void Serial_SendByte(uint8_t Byte)
//{
//	 HAL_UART_Transmit(&huart6, &Byte, 1, HAL_MAX_DELAY);
//}
// 

///**
//  * ��    �������ڷ���һ������
//  * ��    ����Array Ҫ����������׵�ַ
//  * ��    ����Length Ҫ��������ĳ���
//  * �� �� ֵ����
//  */
//void Serial_SendArray(uint8_t *Array, uint16_t Length)
//{
//	HAL_UART_Transmit(&huart6, Array, Length, HAL_MAX_DELAY);
//}
// 

///**
//  * ��    �������ڷ���һ���ַ���
//  * ��    ����String Ҫ�����ַ������׵�ַ
//  * �� �� ֵ����
//  */
//void Serial_SendString(char *String)
//{
//	 HAL_UART_Transmit(&huart6, (uint8_t*)String,
//                      strlen(String), HAL_MAX_DELAY);
//}
// 
///**
//  * ��    �����η��������ڲ�ʹ�ã�
//  * �� �� ֵ������ֵ����X��Y�η�
//  */
//uint32_t Serial_Pow(uint32_t X, uint32_t Y)
//{
//	uint32_t Result = 1;
//	while (Y --)
//	{
//		Result *= X;
//	}
//	return Result;
//}
// 
///**
//  * ��    �������ڷ�������
//  * ��    ����Number Ҫ���͵����֣���Χ��0~4294967295
//  * ��    ����Length Ҫ�������ֵĳ��ȣ���Χ��0~10
//  * �� �� ֵ����
//  */
//void Serial_SendNumber(uint32_t Number, uint8_t Length)
//{
//	uint8_t i;
//	for (i = 0; i < Length; i ++)
//	{
//		Serial_SendByte(Number / Serial_Pow(10, Length - i - 1) % 10 + '0');
//	}
//}
// 
///**
//  * ��    ����ʹ��printf��Ҫ�ض���ĵײ㺯��
//  * ��    ��������ԭʼ��ʽ���ɣ�����䶯
//  * �� �� ֵ������ԭʼ��ʽ���ɣ�����䶯
//  */
////int fputc(int ch, FILE *f)
////{
////	 HAL_UART_Transmit(&huart6, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
////    return ch;
////}
// 
///**
//  * ��    �����Լ���װ��prinf����
//  * ��    ����format ��ʽ���ַ���
//  * ��    ����... �ɱ�Ĳ����б�
//  * �� �� ֵ����
//  */
//void Serial_Printf(char *format, ...)
//{
//	char String[100];
//	va_list arg;
//	va_start(arg, format);
//	vsprintf(String, format, arg);
//	va_end(arg);
//	Serial_SendString(String);
//}
// 
// 
// 
///**
//  * ��    ������ȡ���ڽ��ձ�־λ
//  * ��    ������
//  * �� �� ֵ�����ڽ��ձ�־λ����Χ��0~1�����յ����ݺ󣬱�־λ��1����ȡ���־λ�Զ�����
//  */
//uint8_t Serial_GetRxFlag(void)
//{
//	if (Serial_RxFlag == 1)
//	{
//		Serial_RxFlag = 0;
//		return 1;
//	}
//	return 0;
//}

///**
//  * ��    ������ȡ���ڽ��յ�����
//  * ��    ������
//  * �� �� ֵ�����յ����ݣ���Χ��0~255
//  */
//uint8_t Serial_GetRxData(void)
//{
//	return Serial_RxData;			//���ؽ��յ����ݱ���
//}


