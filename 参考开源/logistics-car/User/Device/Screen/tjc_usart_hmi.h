#ifndef __TJC_USART_HMI_H
#define __TJC_USART_HMI_H

#include "usart.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* 启动 UART10 串口屏接收。 */
void TJC_HMI_Start(void);

/* UART10 接收一个字节后的处理接口。 */
void TJC_HMI_RxCpltCallback(void);

/* 读取一次按键事件并清除标志，供起点选择流程在主循环中消费。 */
bool TJC_HMI_Take_Button1_Event(void);
bool TJC_HMI_Take_Button2_Event(void);

/* 校验并显示 12 位数字数据。 */
bool TJC_HMI_Handle_Debug_Command(const char *command);
bool TJC_HMI_Show_Qr_Text(const char *text);

#endif
